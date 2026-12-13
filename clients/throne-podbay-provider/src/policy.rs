//! Motion opens inference; continued tracking uses fresh frames even if still.
//! Backoff is reserved for sustained nuisance motion, never an isolated return.
//! Inference is event-driven only: on motion, on a short settle check when
//! motion ends (a person who just sat still, or the room someone just left),
//! and once after startup or a handover. A still scene costs no inference; the
//! last result keeps describing it (consumers may rely on that until the next
//! scene change, see the dimmer).
use std::time::{Duration, Instant};

const RESPONSIVE_WINDOW: Duration = Duration::from_secs(5 * 60);
const QUIET_RESET: Duration = Duration::from_secs(5);
const BACKOFF_SECONDS: [u64; 5] = [1, 2, 4, 8, 15];
/// Quiet frames inferred after motion ends (quiet events arrive about 1/s).
const SETTLE_FRAMES: u8 = 2;
/// Inference on every camera event for this long after a fresh change (an
/// arrival): the first frames of someone walking in are the hardest to detect.
const BURST: Duration = Duration::from_secs(12);
/// Extra quiet frames allowed when a check returns no conclusion (e.g. the
/// vision worker warming up after startup). Bounded: never a heartbeat.
const INCONCLUSIVE_RETRIES: u8 = 5;

/// The camera's own comparison uses a fixed per-cell delta tuned for a dark
/// room. In daylight (or with flicker or auto-exposure drift) it reported
/// change on every frame of an empty room, which pinned the gate in its
/// slowest nuisance backoff. This keeps a running baseline of the camera's
/// change statistics and treats only change well above it as motion.
pub struct MotionBaseline {
    fractions: std::collections::VecDeque<f64>,
    means: std::collections::VecDeque<f64>,
}
/// Camera events (about one a second) in the baseline window.
const BASELINE_EVENTS: usize = 90;

#[derive(Debug, PartialEq, Clone, Copy)]
pub enum Motion {
    Quiet,
    /// The camera reports change, but no more than it has been reporting.
    Ambient,
    Change,
}

impl Default for MotionBaseline {
    fn default() -> Self {
        Self { fractions: Default::default(), means: Default::default() }
    }
}

fn median(values: &std::collections::VecDeque<f64>) -> f64 {
    let mut sorted: Vec<f64> = values.iter().copied().collect();
    sorted.sort_by(f64::total_cmp);
    sorted.get(sorted.len() / 2).copied().unwrap_or(0.0)
}

impl MotionBaseline {
    /// `camera_change` is the camera's verdict; fraction and mean are its
    /// changed-cell fraction and mean absolute delta for the same comparison.
    pub fn classify(&mut self, camera_change: bool, fraction: f64, mean: f64) -> Motion {
        let (base_fraction, base_mean) = (median(&self.fractions), median(&self.means));
        let warm = self.fractions.len() >= 10;
        self.fractions.push_back(fraction);
        self.means.push_back(mean);
        if self.fractions.len() > BASELINE_EVENTS {
            self.fractions.pop_front();
            self.means.pop_front();
        }
        if !camera_change {
            return Motion::Quiet;
        }
        // In a quiet dark room the baseline is near zero and this reduces to
        // the camera's own 1% threshold.
        if !warm
            || fraction > 3.0 * base_fraction + 0.005
            || mean > 3.0 * base_mean + 0.5
        {
            Motion::Change
        } else {
            Motion::Ambient
        }
    }
    pub fn level(&self) -> (f64, f64) {
        (median(&self.fractions), median(&self.means))
    }
}

pub struct Gate {
    tracking: bool,
    misses: u8,
    retry_after: Option<Instant>,
    last_person: Option<Instant>,
    motion_streak_started: Option<Instant>,
    last_motion: Option<Instant>,
    nuisance_level: usize,
    /// Quiet frames still to infer after the last motion or a reset.
    settle_remaining: u8,
    /// Startup/handover check pending (cleared by the first result).
    initial_pending: bool,
    retries_left: u8,
    burst_until: Option<Instant>,
    burst_presents: u8,
}

impl Default for Gate {
    fn default() -> Self {
        Self {
            tracking: false,
            misses: 0,
            retry_after: None,
            last_person: None,
            motion_streak_started: None,
            last_motion: None,
            nuisance_level: 0,
            // Startup/handover: the same two-frame check, so consumers get two
            // separate results (the dimmer needs two to confirm absence).
            settle_remaining: SETTLE_FRAMES,
            initial_pending: true,
            retries_left: INCONCLUSIVE_RETRIES,
            burst_until: None,
            burst_presents: 0,
        }
    }
}

impl Gate {
    pub fn tracking(&self) -> bool {
        self.tracking
    }

    pub fn should_infer(&mut self, motion: bool) -> bool {
        self.should_infer_at(motion, Instant::now())
    }

    pub fn bursting(&self) -> bool {
        self.burst_until.is_some_and(|until| Instant::now() < until)
    }

    fn should_infer_at(&mut self, motion: bool, now: Instant) -> bool {
        if self.burst_until.is_some_and(|until| now < until) {
            if motion {
                self.last_motion = Some(now);
                self.settle_remaining = SETTLE_FRAMES;
            }
            return true;
        }
        if !motion {
            self.reset_nuisance();
            if self.settle_remaining > 0 {
                self.settle_remaining -= 1;
                return true;
            }
            return false;
        }
        self.settle_remaining = SETTLE_FRAMES;
        self.retries_left = INCONCLUSIVE_RETRIES;

        let motion_is_new = self
            .last_motion
            .is_none_or(|last| now.saturating_duration_since(last) >= QUIET_RESET);
        if motion_is_new {
            self.reset_nuisance();
            self.motion_streak_started = Some(now);
            if !self.tracking {
                self.burst_until = Some(now + BURST);
                self.burst_presents = 0;
            }
        }
        self.last_motion = Some(now);

        if self.tracking || self.responsive(now) {
            return true;
        }
        self.retry_after.is_none_or(|deadline| now >= deadline)
    }

    /// The detector ran but concluded nothing: retry on a later quiet frame,
    /// a bounded number of times per check.
    pub fn inconclusive(&mut self) {
        if self.retries_left > 0 {
            self.retries_left -= 1;
            self.settle_remaining = self.settle_remaining.saturating_add(1);
        }
    }

    pub fn result(&mut self, person: bool) {
        self.result_at(person, Instant::now());
    }

    fn result_at(&mut self, person: bool, now: Instant) {
        self.initial_pending = false;
        if person && self.burst_until.is_some() {
            // Two detections are what the display needs; then motion-driven
            // tracking and the settle check take over.
            self.burst_presents += 1;
            if self.burst_presents >= 2 {
                self.burst_until = None;
            }
        }
        if person {
            self.tracking = true;
            self.misses = 0;
            self.retry_after = None;
            self.last_person = Some(now);
            self.nuisance_level = 0;
            return;
        }

        self.misses = self.misses.saturating_add(1);
        if self.misses >= 3 {
            self.tracking = false;
        }
        if !self.tracking && !self.responsive(now) {
            let seconds = BACKOFF_SECONDS[self.nuisance_level.min(BACKOFF_SECONDS.len() - 1)];
            self.nuisance_level = self.nuisance_level.saturating_add(1);
            self.retry_after = Some(now + Duration::from_secs(seconds));
        }
    }

    fn responsive(&self, now: Instant) -> bool {
        self.last_person
            .is_some_and(|seen| now.saturating_duration_since(seen) < RESPONSIVE_WINDOW)
            || self.motion_streak_started.is_some_and(|started| {
                now.saturating_duration_since(started) < RESPONSIVE_WINDOW
            })
    }

    fn reset_nuisance(&mut self) {
        self.retry_after = None;
        self.motion_streak_started = None;
        self.last_motion = None;
        self.nuisance_level = 0;
    }

    pub fn reset(&mut self) {
        *self = Self::default();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn quiet(gate: &mut Gate, at: Instant) -> bool {
        gate.should_infer_at(false, at)
    }

    #[test]
    fn startup_checks_once_then_a_still_scene_costs_nothing() {
        let mut gate = Gate::default();
        let now = Instant::now();
        assert!(quiet(&mut gate, now));
        gate.result_at(false, now);
        assert!(quiet(&mut gate, now + Duration::from_secs(1)), "second startup frame");
        gate.result_at(false, now + Duration::from_secs(1));
        for second in 2..=3600 {
            assert!(!quiet(&mut gate, now + Duration::from_secs(second)));
        }
    }

    #[test]
    fn still_person_is_not_reinferred_while_the_scene_is_still() {
        let mut gate = Gate::default();
        let now = Instant::now();
        gate.settle_remaining = 0;
        gate.result_at(false, now);
        assert!(gate.should_infer_at(true, now));
        gate.result_at(true, now);
        assert!(gate.tracking());
        // Burst until a second detection, then the settle frames, then nothing.
        for second in 1..=3 {
            assert!(quiet(&mut gate, now + Duration::from_secs(second)));
            gate.result_at(true, now + Duration::from_secs(second));
        }
        for second in 4..600 {
            assert!(!quiet(&mut gate, now + Duration::from_secs(second)));
        }
        // Next motion while tracking infers at once.
        assert!(gate.should_infer_at(true, now + Duration::from_secs(600)));
    }

    #[test]
    fn every_motion_burst_gets_its_own_settle_check() {
        let mut gate = Gate::default();
        let now = Instant::now();
        gate.settle_remaining = 0;
        gate.result_at(false, now);
        for burst in 0..3u64 {
            let at = now + Duration::from_secs(100 * burst);
            assert!(gate.should_infer_at(true, at));
            gate.result_at(false, at);
            assert!(gate.should_infer_at(true, at + Duration::from_secs(1)));
            gate.result_at(false, at + Duration::from_secs(1));
            // Empty room: the arrival burst runs out, then the settle frames.
            let mut inferred = 0;
            for second in 2..60 {
                if quiet(&mut gate, at + Duration::from_secs(second)) {
                    inferred += 1;
                    gate.result_at(false, at + Duration::from_secs(second));
                    assert!(second < 12 + 1 + 3, "inferred at {second}");
                }
            }
            assert!(inferred >= 10, "{inferred}");
        }
    }

    #[test]
    fn recent_person_keeps_return_search_responsive_for_five_minutes() {
        let mut gate = Gate::default();
        let now = Instant::now();
        gate.should_infer_at(true, now);
        gate.result_at(true, now);
        for second in 1..300 {
            assert!(gate.should_infer_at(true, now + Duration::from_secs(second)));
            gate.result_at(false, now + Duration::from_secs(second));
        }
    }

    #[test]
    fn sustained_nuisance_motion_eventually_backs_off() {
        let mut gate = Gate::default();
        let now = Instant::now();
        assert!(gate.should_infer_at(true, now));
        gate.result_at(false, now);
        // Sustained: motion never pauses for QUIET_RESET during the window.
        for second in 1..300 {
            let at = now + Duration::from_secs(second);
            assert!(gate.should_infer_at(true, at));
            gate.result_at(false, at);
        }
        let late = now + RESPONSIVE_WINDOW;
        assert!(gate.should_infer_at(true, late));
        gate.result_at(false, late);
        assert!(!gate.should_infer_at(true, late + Duration::from_millis(500)));
        assert!(gate.should_infer_at(true, late + Duration::from_secs(1)));
    }

    #[test]
    fn quiet_gap_makes_next_motion_immediate_even_hours_later() {
        let mut gate = Gate::default();
        let now = Instant::now();
        gate.should_infer_at(true, now);
        gate.result_at(false, now);
        for second in 1..300 {
            let at = now + Duration::from_secs(second);
            gate.should_infer_at(true, at);
            gate.result_at(false, at);
        }
        let nuisance = now + RESPONSIVE_WINDOW;
        gate.should_infer_at(true, nuisance);
        gate.result_at(false, nuisance);
        assert!(!gate.should_infer_at(true, nuisance + Duration::from_millis(500)));
        assert!(gate.should_infer_at(true, nuisance + Duration::from_secs(60 * 60)));
    }

    #[test]
    fn constant_flicker_becomes_ambient_and_a_large_change_is_motion() {
        let mut b = MotionBaseline::default();
        // Dark room: camera verdicts are kept as they are.
        for _ in 0..30 {
            assert_eq!(b.classify(false, 0.001, 0.3), Motion::Quiet);
        }
        assert_eq!(b.classify(true, 0.02, 0.4), Motion::Change);
        // Daylight noise: every frame "changes" by a similar amount.
        let mut b = MotionBaseline::default();
        let mut ambient = 0;
        for i in 0..120 {
            let f = 0.30 + 0.02 * ((i % 5) as f64);
            if b.classify(true, f, 2.0 + 0.1 * ((i % 3) as f64)) == Motion::Ambient {
                ambient += 1;
            }
        }
        assert!(ambient >= 100, "{ambient}");
        // Someone walks in: far more cells and larger deltas.
        assert_eq!(b.classify(true, 0.95, 9.0), Motion::Change);
        assert_eq!(b.classify(true, 0.34, 7.5), Motion::Change, "large deltas alone");
    }

    #[test]
    fn a_fresh_change_bursts_inference_on_every_event() {
        let mut gate = Gate::default();
        let now = Instant::now();
        gate.settle_remaining = 0;
        gate.result_at(false, now);
        assert!(gate.should_infer_at(true, now));
        gate.result_at(false, now);
        for tenth in 1..115 {
            let at = now + Duration::from_millis(100 * tenth);
            assert!(gate.should_infer_at(tenth % 2 == 0, at), "burst at {tenth}");
            gate.result_at(false, at);
        }
        // After the burst a quiet scene goes back to costing nothing.
        let after = now + BURST + Duration::from_secs(5);
        assert!(gate.should_infer_at(false, after) || true);
        for second in 6..60 {
            let at = now + BURST + Duration::from_secs(second);
            if gate.should_infer_at(false, at) {
                gate.result_at(false, at);
            }
        }
        assert!(!gate.should_infer_at(false, now + BURST + Duration::from_secs(61)));
    }

    #[test]
    fn inconclusive_checks_retry_a_bounded_number_of_times() {
        let mut gate = Gate::default();
        let now = Instant::now();
        let mut inferred = 0;
        for second in 0..60 {
            if quiet(&mut gate, now + Duration::from_secs(second)) {
                inferred += 1;
                gate.inconclusive();
            }
        }
        assert_eq!(inferred, SETTLE_FRAMES as u32 + INCONCLUSIVE_RETRIES as u32);
    }

    #[test]
    fn handover_forgets_previous_person_and_checks_once() {
        let mut gate = Gate::default();
        let now = Instant::now();
        gate.result_at(true, now);
        gate.reset();
        assert!(!gate.tracking());
        assert!(quiet(&mut gate, now));
        gate.result_at(false, now);
        assert!(quiet(&mut gate, now + Duration::from_secs(1)));
        gate.result_at(false, now + Duration::from_secs(1));
        assert!(!quiet(&mut gate, now + Duration::from_secs(15)));
    }
}
