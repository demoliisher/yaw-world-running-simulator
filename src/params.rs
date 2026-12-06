//! Simulation parameters: the built-in default table plus per-call overrides.
//!
//! The constants live in [`crate::pacing`]; a client config overrides any
//! subset through [`SimParams`], validated at construct (fast-fail).

use crate::pacing;

/// Every macroscopic knob of one simulated run. Defaults reproduce the
/// observed sample runs.
#[derive(Debug, Clone)]
pub struct SimParams {
    pub run_speed_mps: f64,
    pub walk_speed_mps: f64,
    pub stamina_m: f64,
    pub track_bonus: f64,
    pub rest_sec: f64,
    pub stamina_decay: f64,
    /// The dwell band in seconds: each checkpoint draws uniformly from it.
    pub checkpoint_loiter: (f64, f64),
}

impl Default for SimParams {
    fn default() -> Self {
        Self {
            run_speed_mps: pacing::RUN_SPEED_DEFAULT_MPS,
            walk_speed_mps: pacing::WALK_SPEED_MPS,
            stamina_m: pacing::STAMINA_DEFAULT_M,
            track_bonus: pacing::TRACK_RUN_FACTOR,
            rest_sec: pacing::REST_DEFAULT_SEC,
            stamina_decay: pacing::STAMINA_DECAY_DEFAULT,
            checkpoint_loiter: pacing::CHECKPOINT_LOITER_RANGE,
        }
    }
}

impl SimParams {
    /// Validate the values against the hard bounds (fast-fail at the call
    /// site instead of bending the simulation).
    pub fn validate(&self) -> Result<(), String> {
        let check = |name: &str, v: f64, lo: f64, hi: f64| -> Result<(), String> {
            if !(lo <= v && v <= hi) {
                return Err(format!("{name}={v} outside [{lo}, {hi}]"));
            }
            Ok(())
        };
        check(
            "run_speed_mps",
            self.run_speed_mps,
            pacing::RUN_SPEED_MIN_MPS / 100.0,
            pacing::RUN_SPEED_MAX_MPS / 100.0,
        )?;
        check(
            "walk_speed_mps",
            self.walk_speed_mps,
            pacing::WALK_SPEED_MIN_MPS / 100.0,
            pacing::WALK_SPEED_MAX_MPS / 100.0,
        )?;
        check("stamina_m", self.stamina_m, pacing::STAMINA_MIN_M, pacing::STAMINA_MAX_M)?;
        check(
            "track_bonus",
            self.track_bonus,
            pacing::TRACK_RUN_MIN_PCT / 100.0,
            pacing::TRACK_RUN_MAX_PCT / 100.0,
        )?;
        check("rest_sec", self.rest_sec, pacing::REST_MIN_SEC, pacing::REST_MAX_SEC)?;
        check(
            "stamina_decay",
            self.stamina_decay,
            pacing::STAMINA_DECAY_MIN_PCT / 100.0,
            pacing::STAMINA_DECAY_MAX_PCT / 100.0,
        )?;
        let (lo, hi) = self.checkpoint_loiter;
        if !(pacing::CHECKPOINT_LOITER_MIN_SEC <= lo
            && lo <= hi
            && hi <= pacing::CHECKPOINT_LOITER_MAX_SEC)
        {
            return Err(format!("checkpoint_loiter={:?} band invalid", self.checkpoint_loiter));
        }
        Ok(())
    }

    /// Bridge into the scheduler's parameter bag.
    pub fn to_physio(&self) -> pacing::PhysioParams {
        pacing::PhysioParams {
            run_speed_mps: self.run_speed_mps,
            walk_speed_mps: self.walk_speed_mps,
            stamina_m: self.stamina_m,
            track_bonus: self.track_bonus,
            rest_sec: self.rest_sec,
            stamina_decay: self.stamina_decay,
            checkpoint_loiter_range: self.checkpoint_loiter,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn defaults_pass_validation() {
        assert!(SimParams::default().validate().is_ok());
    }

    #[test]
    fn bad_values_fail_fast() {
        let mut p = SimParams::default();
        p.run_speed_mps = 99.0;
        assert!(p.validate().is_err());
        p.run_speed_mps = 1.8;
        p.checkpoint_loiter = (5.0, 2.0);
        assert!(p.validate().is_err());
    }
}
