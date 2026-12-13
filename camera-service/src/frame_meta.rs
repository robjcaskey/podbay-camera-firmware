//! Opt-in version-2 frame header (`FRAME_META 1`) and the exposure ladder.
//!
//! Version 1 packets are 64 bytes and stay byte-identical. A connection that
//! sends `FRAME_META 1` receives version-2 packets: the same first 64 bytes
//! (with version 2 and header size 128) followed by the per-frame camera state
//! encoded here. See docs/PROTOCOL.md for the field table and sources.

// The full flag table is part of the wire format, used or not.
#![allow(dead_code)]

use std::collections::VecDeque;
use std::time::{Duration, Instant};

pub const V1_HEADER_BYTES: usize = 64;
pub const V2_HEADER_BYTES: usize = 128;
pub const V2_PACKET_VERSION: u16 = 2;
pub const FRAME_META_CAPS: &str = "OK FRAME_META_CAPS 1 EXPOSURE_LADDER 1\n";

// Flag bits: a set bit means the value was read from the sensor, the VCM or
// the capture hardware for this frame or mode; a clear bit means the service
// worked it out (latch rule, measured constant or estimate).
pub const FLAG_EXPOSURE_FROM_SENSOR: u32 = 1 << 0;
pub const FLAG_FRAME_LENGTH_FROM_SENSOR: u32 = 1 << 1;
pub const FLAG_ANALOGUE_GAIN_FROM_SENSOR: u32 = 1 << 2;
pub const FLAG_DIGITAL_GAIN_FROM_SENSOR: u32 = 1 << 3;
pub const FLAG_LINE_TIME_FROM_SENSOR: u32 = 1 << 4;
pub const FLAG_FRAME_COUNTER_FROM_HARDWARE: u32 = 1 << 5;
pub const FLAG_EXPOSURE_START_FROM_SENSOR: u32 = 1 << 6;
pub const FLAG_FOCUS_FROM_VCM: u32 = 1 << 7;
pub const FLAG_BLACK_LEVEL_FROM_SENSOR: u32 = 1 << 8;
pub const FLAG_CORRECTION_FROM_SENSOR: u32 = 1 << 9;
// Status bits.
pub const FLAG_LADDER: u32 = 1 << 16;
pub const FLAG_EXPOSURE_PENDING: u32 = 1 << 17;

pub const FOCUS_SETTLED_BIT: u32 = 1 << 31;

/// Frames between the group-hold release and the first frame whose pixels
/// carry the new exposure, counted on the sensor frame counter (SMIA 0x0005)
/// read right after the release and mapped onto each delivered buffer.
/// Measured on Rob's PW203 on 2026-12-13 (docs/PROTOCOL.md, "Exposure latch").
pub const EXPOSURE_LATCH_FRAMES: u8 = 3;
/// A released exposure older than this is in effect whatever the counters say
/// (covers counter wrap while no frames were delivered).
const LATCH_STALE_AFTER: Duration = Duration::from_secs(2);

/// Frames from `earlier` to `later` on the IMX582 frame counter (SMIA
/// 0x0005). Measured on the camera: it counts 0x01..0xFE and wraps from 0xFE
/// to 0x01, so 0x00 and 0xFF never occur while streaming.
pub fn counter_delta(later: u8, earlier: u8) -> u8 {
    if (1..=254).contains(&later) && (1..=254).contains(&earlier) {
        (i16::from(later) - i16::from(earlier)).rem_euclid(254) as u8
    } else {
        later.wrapping_sub(earlier)
    }
}

/// The counter value one frame earlier.
pub fn counter_previous(counter: u8) -> u8 {
    if counter == 1 { 254 } else { counter.wrapping_sub(1) }
}

/// IMX582 analogue gain law as the sensor itself reports it through the SMIA
/// gain-formula registers 0x0084..0x0092 (min 0, max 1008, step 1, M0 0,
/// C0 1024, M1 -1, C1 1024): gain = 1024 / (1024 - code).
pub const ANALOGUE_GAIN_CODE_MIN: u16 = 0;
pub const ANALOGUE_GAIN_CODE_MAX: u16 = 1008;

pub fn analogue_gain(code: u16) -> f64 {
    1024.0 / (1024.0 - f64::from(code.min(ANALOGUE_GAIN_CODE_MAX)))
}

pub fn clamp_gain_code(code: u16) -> u16 {
    code.clamp(ANALOGUE_GAIN_CODE_MIN, ANALOGUE_GAIN_CODE_MAX)
}

// Exposure ladder (opt-in with `EXPOSURE_MODE LADDER`). Requested lines are
// equivalent lines at the reference gain code; the service picks real lines L
// and gain code G with L x gain(G) = requested x gain(reference).
pub const LADDER_REFERENCE_GAIN_CODE: u16 = 994;
/// Blur budget in lines. UNSOURCED: suggested job constant until Rob decides.
pub const LADDER_BLUR_BUDGET_LINES: u16 = 1400;
/// Lowest gain code the ladder uses. UNSOURCED: job constant until Rob decides.
pub const LADDER_MIN_GAIN_CODE: u16 = 0;
/// Highest gain code the ladder uses: read noise in electrons stops falling
/// above 994 (1.45 e at 994, 1.50 e at 1008; docs/PROTOCOL.md GAIN).
pub const LADDER_MAX_GAIN_CODE: u16 = 994;

/// Split equivalent lines into (real lines, gain code).
pub fn ladder_split(equivalent: u16) -> (u16, u16) {
    let product = f64::from(equivalent.max(1)) * analogue_gain(LADDER_REFERENCE_GAIN_CODE);
    let budget = f64::from(LADDER_BLUR_BUDGET_LINES);
    let lines = (product / analogue_gain(LADDER_MIN_GAIN_CODE)).min(budget).max(1.0);
    // Lowest gain reaching the product with these lines.
    let wanted_gain = product / lines;
    let mut code = if wanted_gain <= 1.0 {
        0.0
    } else {
        (1024.0 - 1024.0 / wanted_gain).ceil()
    };
    code = code.clamp(f64::from(LADDER_MIN_GAIN_CODE), f64::from(LADDER_MAX_GAIN_CODE));
    let code = code as u16;
    // Quantised gain: settle the lines so the product matches as closely as
    // possible. Beyond the maximum gain this exceeds the blur budget.
    let real = (product / analogue_gain(code)).round().clamp(1.0, f64::from(u16::MAX - 1));
    (real as u16, code)
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct FrameMeta {
    pub flags: u32,
    pub exposure_counter: u32,
    pub exposure_lines: u16,
    pub frame_length: u16,
    pub analogue_gain: u16,
    pub digital_gain: u16,
    pub line_time_ns: u32,
    pub sensor_frame: u32,
    pub exposure_start_ns: u64,
    pub focus_readback: u16,
    pub focus_target: u16,
    pub focus_counter: u32,
    pub black_level: u16,
    pub cfa_phase: u16,
    pub region_generation: u32,
    pub readout_mode: u32,
    pub correction_state: u16,
    pub ladder_equivalent: u16,
}

impl FrameMeta {
    /// Upgrade a version-1 header to version 2 carrying this metadata.
    pub fn encode(&self, v1: &[u8]) -> [u8; V2_HEADER_BYTES] {
        let mut h = [0u8; V2_HEADER_BYTES];
        h[..V1_HEADER_BYTES].copy_from_slice(&v1[..V1_HEADER_BYTES]);
        h[4..6].copy_from_slice(&V2_PACKET_VERSION.to_le_bytes());
        h[6..8].copy_from_slice(&(V2_HEADER_BYTES as u16).to_le_bytes());
        let mut put = |offset: usize, bytes: &[u8]| h[offset..offset + bytes.len()].copy_from_slice(bytes);
        put(0x40, &self.flags.to_le_bytes());
        put(0x44, &self.exposure_counter.to_le_bytes());
        put(0x48, &self.exposure_lines.to_le_bytes());
        put(0x4a, &self.frame_length.to_le_bytes());
        put(0x4c, &self.analogue_gain.to_le_bytes());
        put(0x4e, &self.digital_gain.to_le_bytes());
        put(0x50, &self.line_time_ns.to_le_bytes());
        put(0x54, &self.sensor_frame.to_le_bytes());
        put(0x58, &self.exposure_start_ns.to_le_bytes());
        put(0x60, &self.focus_readback.to_le_bytes());
        put(0x62, &self.focus_target.to_le_bytes());
        put(0x64, &self.focus_counter.to_le_bytes());
        put(0x68, &self.black_level.to_le_bytes());
        put(0x6a, &self.cfa_phase.to_le_bytes());
        put(0x6c, &self.region_generation.to_le_bytes());
        put(0x70, &self.readout_mode.to_le_bytes());
        put(0x74, &self.correction_state.to_le_bytes());
        put(0x76, &self.ladder_equivalent.to_le_bytes());
        h
    }

    #[cfg(test)]
    pub fn decode(h: &[u8; V2_HEADER_BYTES]) -> Self {
        let u16_at = |o: usize| u16::from_le_bytes([h[o], h[o + 1]]);
        let u32_at = |o: usize| u32::from_le_bytes(h[o..o + 4].try_into().unwrap());
        Self {
            flags: u32_at(0x40),
            exposure_counter: u32_at(0x44),
            exposure_lines: u16_at(0x48),
            frame_length: u16_at(0x4a),
            analogue_gain: u16_at(0x4c),
            digital_gain: u16_at(0x4e),
            line_time_ns: u32_at(0x50),
            sensor_frame: u32_at(0x54),
            exposure_start_ns: u64::from_le_bytes(h[0x58..0x60].try_into().unwrap()),
            focus_readback: u16_at(0x60),
            focus_target: u16_at(0x62),
            focus_counter: u32_at(0x64),
            black_level: u16_at(0x68),
            cfa_phase: u16_at(0x6a),
            region_generation: u32_at(0x6c),
            readout_mode: u32_at(0x70),
            correction_state: u16_at(0x74),
            ladder_equivalent: u16_at(0x76),
        }
    }
}

/// Header bytes for a packet: the unchanged v1 header, or its v2 upgrade.
pub fn header_bytes(v1: &[u8], meta: Option<&FrameMeta>) -> Vec<u8> {
    match meta {
        Some(meta) => meta.encode(v1).to_vec(),
        None => v1[..V1_HEADER_BYTES].to_vec(),
    }
}

/// CFA phase of a packet's first pixel: the mosaic restarts at the read-out
/// window origin, so the phase is the offset from that origin modulo the 4x4
/// quad-Bayer period (low byte x, high byte y). Measured: a band read from
/// y = 3250 starts on red rows, as does one read from y = 2880.
pub fn cfa_phase(sensor_x: u32, sensor_y: u32, window_x: u32, window_y: u32) -> u16 {
    ((sensor_x.wrapping_sub(window_x) % 4) | ((sensor_y.wrapping_sub(window_y) % 4) << 8)) as u16
}

pub fn readout_mode(binning: u32, scale: u32, resolution: u8) -> u32 {
    (binning & 0xff) | ((scale & 0xff) << 8) | (u32::from(resolution) << 16)
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ExposureState {
    pub counter: u32,
    pub lines: u16,
    pub frame_length: u16,
    pub gain: u16,
    /// Equivalent lines when the ladder chose this state, else 0.
    pub ladder_equivalent: u16,
}

#[derive(Clone, Copy, Debug)]
struct ExposureEvent {
    state: ExposureState,
    /// Sensor frame counter read right after the group-hold release; None
    /// when programmed while the stream was stopped (in effect immediately).
    release_frame: Option<u8>,
    released: Instant,
}

/// Exposure commands with their release points, newest last.
#[derive(Debug, Default)]
pub struct ExposureHistory {
    // Kept private: only the methods below may change it.
    events: VecDeque<ExposureEvent>,
}

impl ExposureHistory {
    pub fn programmed(&mut self, state: ExposureState) {
        self.events.clear();
        self.events.push_back(ExposureEvent { state, release_frame: None, released: Instant::now() });
    }

    pub fn released(&mut self, state: ExposureState, release_frame: Option<u8>, released: Instant) {
        self.events.push_back(ExposureEvent { state, release_frame, released });
        while self.events.len() > 8 {
            self.events.pop_front();
        }
    }

    pub fn latest(&self) -> Option<ExposureState> {
        self.events.back().map(|e| e.state)
    }

    /// State in effect for the buffer with this sensor frame number, and
    /// whether a newer released state is still pending.
    pub fn in_effect(&mut self, sensor_frame: u8, now: Instant) -> Option<(ExposureState, bool)> {
        let effective = |e: &ExposureEvent| match e.release_frame {
            None => true,
            Some(release) => {
                now.saturating_duration_since(e.released) >= LATCH_STALE_AFTER || {
                    let delta = counter_delta(sensor_frame, release);
                    delta < 128 && delta >= EXPOSURE_LATCH_FRAMES
                }
            }
        };
        // A buffer older than every remaining release keeps the oldest state:
        // superseded states never come back into effect.
        let found = self.events.iter().rposition(effective);
        let index = found.unwrap_or(0);
        self.events.drain(..index);
        if found.is_some() {
            // Once in effect, a state stays in effect until superseded.
            self.events[0].release_frame = None;
        }
        let first = self.events.front()?;
        let pending = self.events.len() > 1 || !effective(first);
        Some((first.state, pending))
    }
}

/// Camera state shared by the control thread (exposure and focus commands)
/// and the streaming thread (per-frame stamping).
#[derive(Debug)]
pub struct CameraState {
    pub exposure: ExposureHistory,
    /// +1 per EXPOSURE SET/STEP (including gain-only changes).
    pub exposure_counter: u32,
    /// Exposure ladder; lease-scoped, reset at every lease grant.
    pub ladder: bool,
    pub focus_target: Option<u16>,
    pub focus_counter: u32,
    pub focus_deadline: Option<Instant>,
    /// Latest promptly dequeued buffer: when, its sensor frame counter, and
    /// how long after it an exposure release becomes late.
    pub last_fresh_dequeue: Option<(Instant, u8, Duration)>,
}

impl CameraState {
    pub const fn new() -> Self {
        Self {
            exposure: ExposureHistory { events: VecDeque::new() },
            exposure_counter: 0,
            ladder: false,
            focus_target: None,
            focus_counter: 0,
            focus_deadline: None,
            last_fresh_dequeue: None,
        }
    }
}

/// Registers read once per sensor mode.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ModeRegisters {
    pub black_level: Option<u16>,
    pub digital_gain: Option<u16>,
    pub correction_state: Option<u16>,
}

/// What the capture path learned about one dequeued buffer.
#[derive(Clone, Copy, Debug, Default)]
pub struct BufferSample {
    pub vif_sequence: u32,
    /// Sensor frame number (SMIA 0x0005, 8 bits) of this buffer.
    pub sensor_frame: Option<u8>,
    /// The same, extended to 32 bits across the stream.
    pub sensor_frame_count: Option<u32>,
    /// The buffer arrived while the stream was waiting for it.
    pub fresh: bool,
    pub dequeue_wall_ns: u64,
}

/// Extends the sensor frame counter to 32 bits across dequeues (valid while
/// fewer than 254 frames pass between dequeues).
#[derive(Debug, Default)]
pub struct FrameCounter {
    last: Option<(u8, u32)>,
}

impl FrameCounter {
    pub fn extend(&mut self, frame: u8) -> u32 {
        let extended = match self.last {
            Some((last8, last32)) => last32.wrapping_add(u32::from(counter_delta(frame, last8))),
            None => u32::from(frame),
        };
        self.last = Some((frame, extended));
        extended
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn v2_round_trip_keeps_v1_prefix() {
        let mut v1 = [0u8; 64];
        v1[..4].copy_from_slice(b"ORE1");
        v1[4] = 1;
        v1[6] = 64;
        for (i, b) in v1.iter_mut().enumerate().skip(8) {
            *b = i as u8;
        }
        let meta = FrameMeta {
            flags: FLAG_DIGITAL_GAIN_FROM_SENSOR | FLAG_BLACK_LEVEL_FROM_SENSOR | FLAG_LADDER,
            exposure_counter: 7,
            exposure_lines: 650,
            frame_length: 700,
            analogue_gain: 994,
            digital_gain: 0x100,
            line_time_ns: 34_000,
            sensor_frame: 123_456,
            exposure_start_ns: 1_700_000_000_123_456_789,
            focus_readback: 512,
            focus_target: 515,
            focus_counter: 3 | FOCUS_SETTLED_BIT,
            black_level: 64,
            cfa_phase: cfa_phase(2001, 2715, 0, 2712),
            region_generation: 9,
            readout_mode: readout_mode(1, 1, 0),
            correction_state: 0x7,
            ladder_equivalent: 650,
        };
        let h = meta.encode(&v1);
        assert_eq!(&h[..4], b"ORE1");
        assert_eq!(u16::from_le_bytes([h[4], h[5]]), 2);
        assert_eq!(u16::from_le_bytes([h[6], h[7]]), 128);
        assert_eq!(&h[8..64], &v1[8..64]);
        assert!(h[0x78..].iter().all(|b| *b == 0));
        assert_eq!(FrameMeta::decode(&h), meta);
        assert_eq!(meta.cfa_phase, 1 | (3 << 8));
        // The phase follows the read-out window, not the absolute row.
        assert_eq!(cfa_phase(1000, 3252, 0, 3250), 2 << 8);
        assert_eq!(cfa_phase(1000, 3252, 0, 2880), 0);
    }

    #[test]
    fn no_opt_in_is_the_v1_header() {
        let v1: Vec<u8> = (0..64).collect();
        assert_eq!(header_bytes(&v1, None), v1);
        assert_eq!(header_bytes(&v1, Some(&FrameMeta::default())).len(), 128);
    }

    #[test]
    fn latch_applies_after_measured_frames() {
        let now = Instant::now();
        let mut history = ExposureHistory::default();
        let old = ExposureState { counter: 0, lines: 650, frame_length: 700, gain: 994, ladder_equivalent: 0 };
        let new = ExposureState { counter: 1, lines: 300, ..old };
        history.programmed(old);
        // Released at 253; the counter wraps 254 -> 1.
        history.released(new, Some(253), now);
        for frame in [253u8, 254, 1] {
            assert_eq!(history.in_effect(frame, now), Some((old, true)));
        }
        assert_eq!(EXPOSURE_LATCH_FRAMES, 3);
        assert_eq!(history.in_effect(2, now), Some((new, false)));
        // A later buffer cannot bring the old state back.
        assert_eq!(history.in_effect(252, now), Some((new, false)));
    }

    #[test]
    fn stale_release_is_in_effect() {
        let then = Instant::now();
        let mut history = ExposureHistory::default();
        let s = ExposureState { counter: 4, lines: 10, frame_length: 700, gain: 0, ladder_equivalent: 0 };
        history.released(s, Some(10), then);
        assert_eq!(history.in_effect(10, then + Duration::from_secs(3)), Some((s, false)));
    }

    #[test]
    fn frame_counter_extends_across_wrap() {
        let mut counter = FrameCounter::default();
        assert_eq!(counter.extend(250), 250);
        assert_eq!(counter.extend(254), 254);
        assert_eq!(counter.extend(1), 255);
        assert_eq!(counter.extend(3), 257);
        assert_eq!(counter_previous(1), 254);
        assert_eq!(counter_delta(2, 253), 3);
    }

    #[test]
    fn ladder_keeps_the_product() {
        for equivalent in [1u16, 20, 100, 650, 700, 2000, 5000] {
            let (lines, code) = ladder_split(equivalent);
            let product = f64::from(lines) * analogue_gain(code);
            let wanted = f64::from(equivalent) * analogue_gain(LADDER_REFERENCE_GAIN_CODE);
            assert!(code <= LADDER_MAX_GAIN_CODE);
            assert!((product / wanted - 1.0).abs() < 0.03, "{equivalent}: {lines} x {code}");
            if code < LADDER_MAX_GAIN_CODE {
                assert!(lines <= LADDER_BLUR_BUDGET_LINES);
            }
        }
        // Dark scene: budget reached, gain at the top.
        assert_eq!(ladder_split(5000).1, LADDER_MAX_GAIN_CODE);
        // Bright scene: lowest gain that reaches the product within budget.
        let (lines, code) = ladder_split(20);
        assert_eq!(lines.min(LADDER_BLUR_BUDGET_LINES), lines);
        assert!(code < LADDER_REFERENCE_GAIN_CODE);
    }

    #[test]
    fn gain_law_matches_sensor_formula() {
        assert_eq!(analogue_gain(0), 1.0);
        assert!((analogue_gain(512) - 2.0).abs() < 1e-12);
        assert!((analogue_gain(994) - 1024.0 / 30.0).abs() < 1e-12);
        assert_eq!(clamp_gain_code(2000), ANALOGUE_GAIN_CODE_MAX);
    }
}
