use std::time::Duration;

/// Controls when each recording signal is sampled.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum RecordingSchedule {
    /// Sample on every frame.
    EveryFrame,
    /// Sample no more often than the configured interval.
    Limited {
        /// Minimum interval between samples.
        period: Duration,
        /// Next due scenario-relative timestamp.
        next_due: Duration,
    },
}

impl RecordingSchedule {
    /// Builds the existing maximum-rate policy from validated configuration.
    pub(crate) fn new(period: Option<Duration>) -> Self {
        match period {
            Some(period) => Self::Limited {
                period,
                next_due: Duration::ZERO,
            },
            None => Self::EveryFrame,
        }
    }

    /// Advances the sampling deadline only when this frame is due.
    pub(crate) fn should_sample(&mut self, elapsed: Duration) -> bool {
        match self {
            Self::EveryFrame => true,
            Self::Limited { period, next_due } => {
                if elapsed < *next_due {
                    return false;
                }
                *next_due = elapsed.saturating_add(*period);
                true
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn schedules_sample_rate_limits_are_advanced_with_frame_elapsed_time() {
        let mut schedule = RecordingSchedule::new(Some(Duration::from_secs(1)));

        assert!(schedule.should_sample(Duration::ZERO));
        assert!(!schedule.should_sample(Duration::from_millis(400)));
        assert!(schedule.should_sample(Duration::from_secs(1)));
        assert!(!schedule.should_sample(Duration::from_millis(1_600)));
        assert!(schedule.should_sample(Duration::from_secs(2)));
    }

    #[test]
    fn schedules_without_max_sampling_rate_sample_every_frame() {
        let mut schedule = RecordingSchedule::new(None);

        assert!(schedule.should_sample(Duration::ZERO));
        assert!(schedule.should_sample(Duration::from_millis(100)));
        assert!(schedule.should_sample(Duration::from_millis(200)));
    }
}
