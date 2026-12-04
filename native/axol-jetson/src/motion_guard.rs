use serde::Deserialize;

/// Timing observations captured together by the motor executor on the robot clock, in seconds.
#[derive(Deserialize)]
pub(super) struct MotionTick {
    gap: f64,
    feedback_age: f64,
    elapsed: f64,
    native_reset: bool,
}

impl MotionTick {
    pub(super) fn evaluate(&self, authority_failure: Option<&str>) -> Option<String> {
        if [self.gap, self.feedback_age, self.elapsed]
            .iter()
            .any(|v| !v.is_finite() || *v < 0.0)
        {
            return Some("Invalid motion timing; hold retained".into());
        }
        if self.native_reset && self.elapsed >= 30.0 {
            return Some("Native SDK reset exceeded its 30-second playback limit".into());
        }
        if self.gap > 0.05 {
            return Some(format!(
                "Control-loop gap {:.1} ms exceeds 50 ms",
                self.gap * 1000.0
            ));
        }
        if let Some(reason) = authority_failure {
            return Some(reason.into());
        }
        if self.feedback_age > 0.1 {
            return Some(format!(
                "Arm telemetry age {:.1} ms exceeds 100 ms",
                self.feedback_age * 1000.0
            ));
        }
        None
    }
}

#[derive(Deserialize)]
pub(super) struct TrackingSample {
    measured: [f64; 14],
    target: [f64; 14],
    limit_deg: f64,
    jaws: Option<([f64; 2], [f64; 2])>,
}

impl TrackingSample {
    pub(super) fn check(&self) -> Result<(Option<usize>, bool), &'static str> {
        if !self.limit_deg.is_finite() || self.limit_deg <= 0.0 {
            return Err("Invalid joint tracking limit");
        }
        let mut greatest = self.limit_deg.to_radians();
        let mut joint = None;
        for (i, (&actual, &target)) in self.measured.iter().zip(&self.target).enumerate() {
            let error = (actual - target).abs();
            if !error.is_finite() {
                return Err("Invalid joint tracking sample");
            }
            if error > greatest {
                greatest = error;
                joint = Some(i);
            }
        }
        let jaw_error = self.jaws.is_some_and(|(actual, target)| {
            actual.iter().zip(target).any(|(a, b)| (a - b).abs() > 0.03)
        });
        Ok((joint, jaw_error))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn tracking_preserves_the_configured_boundary_and_detects_bad_feedback() {
        let mut sample = TrackingSample {
            measured: [0.; 14],
            target: [0.; 14],
            limit_deg: 1.7,
            jaws: Some(([0.; 2], [0., 0.03])),
        };
        sample.target[3] = sample.limit_deg.to_radians();
        assert_eq!(sample.check(), Ok((None, false)));
        sample.target[4] = sample.target[3] + 0.001;
        assert_eq!(sample.check(), Ok((Some(4), false)));
        sample.measured[1] = f64::NAN;
        assert!(sample.check().is_err());
    }

    #[test]
    fn exact_boundaries_and_stop_precedence() {
        let mut tick = MotionTick {
            gap: 0.05,
            feedback_age: 0.1,
            elapsed: 30.0,
            native_reset: false,
        };
        assert_eq!(tick.evaluate(None), None);
        tick.feedback_age += 0.001;
        assert!(tick.evaluate(None).unwrap().contains("101.0 ms"));
        assert_eq!(tick.evaluate(Some("expired")).as_deref(), Some("expired"));
        tick.gap += 0.001;
        assert!(tick.evaluate(Some("expired")).unwrap().contains("51.0 ms"));
        tick.native_reset = true;
        assert!(
            tick.evaluate(Some("expired"))
                .unwrap()
                .contains("30-second")
        );
        tick.gap = f64::NAN;
        assert!(tick.evaluate(None).unwrap().contains("Invalid"));
    }
}
