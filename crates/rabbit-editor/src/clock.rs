use serde_json::{json, Value};

pub(crate) const DT: f64 = 1. / 120.;
const MAX_FRAME_INPUT_S: f64 = 0.1;

/// Do not replay wall time accumulated while playback was paused or a
/// replacement scene was loading. The resume moment is monotonic.
pub(crate) fn active_dt(frame_dt: f64, seconds_since_resume: Option<f64>) -> f64 {
    seconds_since_resume.map_or(frame_dt, |active| frame_dt.min(active))
}

#[derive(Clone, Copy, Debug)]
pub(crate) struct StepPlan {
    pub requested_s: f64,
    pub carry_before_s: f64,
    pub scheduled: u32,
    pub remainder_s: f64,
}

#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct StepReport {
    pub requested_s: f64,
    pub carry_before_s: f64,
    pub scheduled: u32,
    pub completed: u32,
    pub carry_after_s: f64,
    pub dropped_s: f64,
    pub failed: bool,
}

impl StepPlan {
    /// Preserve the interactive policy: at most 100 ms of incoming wall time
    /// and eight external 120 Hz ticks. Count both kinds of discarded time.
    pub(crate) fn new(dt: f64, speed: f64, carry: f64, limit: u32) -> Result<Self, &'static str> {
        if !dt.is_finite()
            || dt < 0.
            || !speed.is_finite()
            || speed < 0.
            || !carry.is_finite()
            || carry < 0.
            || limit == 0
        {
            return Err("invalid editor clock input");
        }
        let requested_s = dt * speed;
        if !requested_s.is_finite() {
            return Err("editor clock input overflow");
        }
        let available = (carry + dt.min(MAX_FRAME_INPUT_S) * speed).min(f64::from(limit) * DT);
        // Stable at exact multiples of DT despite floating subtraction; the
        // small tolerance is less than 10^-12 seconds of simulated time.
        let scheduled = ((available / DT + 1e-10).floor() as u32).min(limit);
        Ok(Self {
            requested_s,
            carry_before_s: carry,
            scheduled,
            remainder_s: (available - f64::from(scheduled) * DT).max(0.),
        })
    }

    pub(crate) fn finish(self, completed: u32, keep_running: bool, failed: bool) -> StepReport {
        assert!(completed <= self.scheduled);
        let carry_after_s = if keep_running && !failed && completed == self.scheduled {
            self.remainder_s
        } else {
            0.
        };
        StepReport {
            requested_s: self.requested_s,
            carry_before_s: self.carry_before_s,
            scheduled: self.scheduled,
            completed,
            carry_after_s,
            dropped_s: (self.requested_s + self.carry_before_s
                - f64::from(completed) * DT
                - carry_after_s)
                .max(0.),
            failed,
        }
    }
}

impl StepReport {
    pub(crate) fn idle(carry: f64) -> Self {
        Self {
            carry_before_s: carry,
            carry_after_s: carry,
            ..Default::default()
        }
    }
    pub(crate) fn json(self) -> Value {
        json!({"requested_s":self.requested_s,"carry_before_s":self.carry_before_s,
          "scheduled_steps":self.scheduled,"completed_steps":self.completed,
          "carry_after_s":self.carry_after_s,"remainder_fraction":self.carry_after_s/DT,
          "dropped_sim_time_s":self.dropped_s,"failed":self.failed})
    }
}

/// Preserve a high precision effect clock, while exposing the renderer's f32
/// elapsed time. An explicit UI reset is detected as a changed displayed value.
#[derive(Default)]
pub(crate) struct EffectClock {
    exact_s: f64,
    displayed_s: f32,
}
impl EffectClock {
    pub(crate) fn tick(&mut self, current: f32, enabled: bool) -> f32 {
        if current.to_bits() != self.displayed_s.to_bits() {
            self.exact_s = f64::from(current);
        }
        if enabled {
            self.exact_s = (self.exact_s + DT).min(86400.);
        }
        self.displayed_s = self.exact_s as f32;
        self.displayed_s
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn balance(r: StepReport) {
        assert!(
            (r.requested_s + r.carry_before_s
                - f64::from(r.completed) * DT
                - r.dropped_s
                - r.carry_after_s)
                .abs()
                < 1e-9
        );
    }

    #[test]
    fn one_second_grouping_performs_120_external_ticks() {
        for groups in [30u32, 60, 120] {
            let mut carry = 0.;
            let mut count = 0;
            for _ in 0..groups {
                let p = StepPlan::new(1. / f64::from(groups), 1., carry, 8).unwrap();
                let r = p.finish(p.scheduled, true, false);
                balance(r);
                assert!(r.dropped_s < 1e-9);
                carry = r.carry_after_s;
                count += r.completed;
            }
            assert_eq!(count, 120, "grouping {groups}");
            assert!(carry < 1e-9);
        }
    }

    #[test]
    fn resume_does_not_replay_paused_interval() {
        assert_eq!(active_dt(10., Some(0.)), 0.);
        assert_eq!(active_dt(10., Some(0.01)), 0.01);
        assert_eq!(active_dt(0.01, Some(0.2)), 0.01);
        assert_eq!(active_dt(0.01, None), 0.01);
    }

    #[test]
    fn catchup_cap_and_input_cap_balance_time() {
        for (dt, speed, expected) in [
            (0., 1., 0),
            (8. * DT, 1., 8),
            (0.1, 1., 8),
            (0.25, 1., 8),
            (0.1, 2., 8),
            (0.1, 0.5, 6),
        ] {
            let p = StepPlan::new(dt, speed, 0., 8).unwrap();
            let r = p.finish(p.scheduled, true, false);
            assert_eq!(r.completed, expected);
            balance(r);
        }
        let p = StepPlan::new(0.1, 1., 0., 8).unwrap();
        let r = p.finish(8, true, false);
        assert!((r.dropped_s - (0.1 - 8. * DT)).abs() < 1e-9);
        assert!(StepPlan::new(f64::NAN, 1., 0., 8).is_err());
    }

    #[test]
    fn stop_mid_series_and_error_discard_only_unexecuted_time() {
        let p = StepPlan::new(0.1, 2., DT * 0.4, 8).unwrap();
        let r = p.finish(3, false, false);
        balance(r);
        assert_eq!(r.completed, 3);
        assert_eq!(r.carry_after_s, 0.);
        let error = p.finish(2, false, true);
        balance(error);
        assert!(error.failed);
        assert_eq!(error.completed, 2);
        let pause = StepReport::idle(0.);
        balance(pause);
        assert_eq!(pause.completed, 0);
    }

    #[test]
    fn effect_clock_uses_actual_ticks_including_manual_and_respects_pause_reset() {
        let mut c = EffectClock::default();
        let mut displayed = 0.;
        for _ in 0..120 {
            displayed = c.tick(displayed, true);
        }
        assert_eq!(displayed, 1.);
        displayed = c.tick(displayed, false);
        assert_eq!(displayed, 1.);
        // One manual step after a long pause, not the elapsed wall delay.
        displayed = c.tick(displayed, true);
        assert!((displayed - (1. + DT) as f32).abs() < 1e-6);
        displayed = c.tick(0., true);
        assert!((displayed - DT as f32).abs() < 1e-6);
        assert_eq!(c.tick(86400., true), 86400.);
    }
}
