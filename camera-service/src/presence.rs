//! Tiny local scene-change detection; never person or seat occupancy.
const WIDTH: usize = 64;
const HEIGHT: usize = 48;
const PIXELS: usize = WIDTH * HEIGHT;
// Bayer-cell-averaged RAW10 noise is around one code in the measured dark scene.
// Detect spatially supported changes, rather than averaging motion away over
// the entire image. These are engineering thresholds, not probabilities.
const PIXEL_DELTA: u16 = 4;
const MIN_CHANGED: usize = 31; // at least 1% of the image
#[derive(Default)]
pub struct Comparison {
    previous: Option<(u64, Vec<u16>)>,
    sequence: u64,
}
impl Comparison {
    pub fn reset_baseline(&mut self) {self.previous=None;}
    pub fn observe(&mut self, timestamp: u64, bytes: &[u8]) -> String {
        self.sequence += 1;
        let samples: Vec<_> = bytes.chunks_exact(2).map(|v| u16::from_le_bytes([v[0], v[1]])).collect();
        let valid = timestamp > 0 && bytes.len() == PIXELS * 2 && samples.iter().all(|v| *v <= 1023);
        let advancing = self.previous.as_ref().is_none_or(|(old,_)| timestamp > *old);
        let mut changed = 0usize;
        let mut cluster = false;
        let mut mean = 0.0;
        let mut peak = 0u16;
        let mut state = "unknown";
        if valid && advancing {
            if let Some((_, previous)) = &self.previous {
                let mut mask = [false; PIXELS];
                let mut total = 0u64;
                for (index, (a,b)) in previous.iter().zip(&samples).enumerate() {
                    let delta = a.abs_diff(*b);
                    total += delta as u64;
                    peak = peak.max(delta);
                    mask[index] = delta >= PIXEL_DELTA;
                    changed += usize::from(mask[index]);
                }
                mean = total as f64 / PIXELS as f64;
                // Reject isolated sensor outliers: at least one changed 2x2 block.
                cluster = (0..HEIGHT-1).any(|y| (0..WIDTH-1).any(|x| {
                    let i=y*WIDTH+x; mask[i] && mask[i+1] && mask[i+WIDTH] && mask[i+WIDTH+1]
                }));
                state = if changed >= MIN_CHANGED && cluster { "present" } else { "absent" };
            }
        }
        // A repeated/backward timestamp invalidates the baseline as well as the result.
        self.previous = (valid && advancing).then_some((timestamp, samples));
        format!("{{\"schema\":\"podbay.event.v1\",\"event\":\"presence\",\"sequence\":{},\"sensor_timestamp_ns\":{timestamp},\"scene_change\":\"{state}\",\"mean_abs_raw10\":{mean:.3},\"peak_abs_raw10\":{peak},\"changed_fraction\":{:.5},\"clustered_change\":{cluster},\"pixel_delta_threshold\":{PIXEL_DELTA},\"valid_for_ms\":2000}}\n", self.sequence, changed as f64 / PIXELS as f64)
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    fn frame(value:u16)->Vec<u8>{(0..PIXELS).flat_map(|_|value.to_le_bytes()).collect()}
    fn set(bytes:&mut [u8],x:usize,y:usize,value:u16){let i=2*(y*WIDTH+x);bytes[i..i+2].copy_from_slice(&value.to_le_bytes());}
    #[test]
    fn baseline_and_stale_frames_are_unknown() {
        let mut c=Comparison::default();
        assert!(c.observe(1,&frame(64)).contains("\"scene_change\":\"unknown\""));
        assert!(c.observe(2,&frame(64)).contains("\"scene_change\":\"absent\""));
        assert!(c.observe(2,&frame(80)).contains("\"scene_change\":\"unknown\""));
        assert!(c.observe(3,&frame(80)).contains("\"scene_change\":\"unknown\""));
        assert!(c.observe(4,&[]).contains("\"scene_change\":\"unknown\""));
    }
    #[test]
    fn local_dark_scene_movement_is_not_diluted_by_static_background() {
        let mut c=Comparison::default();c.observe(1,&frame(64));
        let mut moved=frame(64);
        for y in 10..18 {for x in 20..28 {set(&mut moved,x,y,72);}}
        let event=c.observe(2,&moved);
        assert!(event.contains("\"scene_change\":\"present\""));
        assert!(event.contains("\"mean_abs_raw10\":0.167"));
        assert!(!event.contains("seat_occupied"));
        assert!(c.observe(3,&moved).contains("\"scene_change\":\"absent\""));
    }
    #[test]
    fn one_code_noise_and_isolated_outliers_are_not_motion() {
        let mut c=Comparison::default();c.observe(1,&frame(64));
        assert!(c.observe(2,&frame(65)).contains("\"scene_change\":\"absent\""));
        let mut outliers=frame(65);
        for y in (0..HEIGHT).step_by(4) {for x in (0..WIDTH).step_by(4) {set(&mut outliers,x,y,100);}}
        assert!(c.observe(3,&outliers).contains("\"scene_change\":\"absent\""));
    }
    #[test]
    fn global_scene_change_is_detected() {
        let mut c=Comparison::default();c.observe(1,&frame(64));
        assert!(c.observe(2,&frame(100)).contains("\"scene_change\":\"present\""));
    }
    #[test]
    fn baseline_reset_does_not_replay_sequence_numbers() {
        let mut c=Comparison::default();c.observe(1,&frame(64));c.observe(2,&frame(80));
        c.reset_baseline();let event=c.observe(3,&frame(80));
        assert!(event.contains("\"sequence\":3"));assert!(event.contains("\"scene_change\":\"unknown\""));
    }

}
