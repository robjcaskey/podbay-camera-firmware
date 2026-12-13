//! Admission limits for the optional camera-side motion gate.
//! This is a capture-cost bound, not an application or priority classification.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Geometry {
    pub width: u32,
    pub height: u32,
    pub fps: u32,
}

pub const MAX_PIXELS: u64 = 3_000_000;
pub const MAX_PIXELS_PER_SECOND: u64 = 45_000_000;
pub const MAX_FPS: u32 = 15;

impl Geometry {
    pub fn motion_compatible(self) -> bool {
        let pixels = u64::from(self.width) * u64::from(self.height);
        self.width >= 128
            && self.height >= 96
            && self.fps > 0
            && self.fps <= MAX_FPS
            && pixels <= MAX_PIXELS
            && pixels * u64::from(self.fps) <= MAX_PIXELS_PER_SECOND
    }
}

#[derive(Default, Debug)]
pub struct Gate {
    enabled: bool,
}
impl Gate {
    pub fn enabled(&self) -> bool {
        self.enabled
    }
    pub fn set_enabled(
        &mut self,
        enabled: bool,
        geometry: Option<Geometry>,
    ) -> Result<(), &'static str> {
        if enabled && !geometry.is_some_and(Geometry::motion_compatible) {
            return Err("motion requires an applied mode within the advertised motion budget");
        }
        self.enabled = enabled;
        Ok(())
    }
    pub fn check_transition(&self, geometry: Option<Geometry>) -> Result<(), &'static str> {
        // Standby is always allowed and stops all sampling. A future activation
        // must still pass the bound if this same lease retained its gate setting.
        if self.enabled && geometry.is_some_and(|g| !g.motion_compatible()) {
            return Err("disable motion before requesting a mode above the motion budget");
        }
        Ok(())
    }
    pub fn reset_for_new_lease(&mut self) {
        self.enabled = false;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn coarse() -> Geometry {
        Geometry {
            width: 2000,
            height: 1500,
            fps: 10,
        }
    }
    fn fine() -> Geometry {
        Geometry {
            width: 8000,
            height: 576,
            fps: 10,
        }
    }
    #[test]
    fn enabling_on_large_or_unknown_mode_fails_without_mutation() {
        let mut gate = Gate::default();
        assert!(gate.set_enabled(true, Some(fine())).is_err());
        assert!(gate.set_enabled(true, None).is_err());
        assert!(!gate.enabled());
        assert!(gate.set_enabled(true, Some(coarse())).is_ok());
    }
    #[test]
    fn active_gate_rejects_high_cost_transition_but_allows_standby() {
        let mut gate = Gate::default();
        gate.set_enabled(true, Some(coarse())).unwrap();
        assert!(gate.check_transition(Some(fine())).is_err());
        assert!(gate.check_transition(None).is_ok());
        assert!(gate.enabled());
        gate.set_enabled(false, None).unwrap();
        assert!(gate.check_transition(Some(fine())).is_ok());
    }
    #[test]
    fn old_owner_gate_does_not_constrain_new_lease() {
        let mut gate = Gate::default();
        gate.set_enabled(true, Some(coarse())).unwrap();
        gate.reset_for_new_lease();
        assert!(!gate.enabled());
        assert!(gate.check_transition(Some(fine())).is_ok());
    }
    #[test]
    fn bounds_include_rate_and_thumbnail_minimum_not_only_area() {
        assert!(coarse().motion_compatible());
        assert!(!Geometry { fps: 0, ..coarse() }.motion_compatible());
        assert!(!Geometry {
            fps: 16,
            ..coarse()
        }
        .motion_compatible());
        assert!(!Geometry {
            width: 64,
            height: 48,
            fps: 1
        }
        .motion_compatible());
        assert!(!Geometry {
            width: u32::MAX,
            height: u32::MAX,
            fps: u32::MAX
        }
        .motion_compatible());
    }
}
