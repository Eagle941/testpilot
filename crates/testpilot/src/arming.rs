//! Idle-only arming edge detection.
use testpilot_core::{AdapterError, Simulator};

/// Gauge-owned arming switch.
const VARIABLE: &str = "L:REPLAYER_ARMED";

/// Detect a rising edge only after observing or writing zero.
#[derive(Default)]
pub struct Arming {
    /// A failed reset invalidates any previously observed zero.
    was_zero: bool,
}

impl Arming {
    /// Only an exact zero-to-one edge requests a new run.
    pub fn triggered(&mut self, simulator: &mut dyn Simulator) -> Result<bool, AdapterError> {
        let armed = simulator.read(VARIABLE, None)?;
        let start = self.was_zero && armed == 1.0;
        self.was_zero = armed == 0.0;
        Ok(start)
    }

    /// Attempt one reset. On failure, wait for the operator to clear the switch.
    pub fn reset(&mut self, simulator: &mut dyn Simulator) -> Result<(), AdapterError> {
        let result = simulator.write(VARIABLE, 0.0, None);
        self.was_zero = result.is_ok();
        result
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::Duration;
    use testpilot_a32nx::testing::{Failure, FakeSimulator, write_operations};

    #[test]
    fn only_an_exact_zero_to_one_edge_arms() {
        let mut simulator = FakeSimulator::new(Duration::ZERO);
        let mut arming = Arming::default();
        arming.reset(&mut simulator).unwrap();
        for (value, start) in [
            (1.0, true),
            (1.0, false),
            (0.0, false),
            (0.5, false),
            (1.0, false),
            (0.0, false),
            (1.0, true),
        ] {
            simulator.queue_reads(VARIABLE, [value]);
            assert_eq!(arming.triggered(&mut simulator).unwrap(), start);
        }
    }

    #[test]
    fn failed_reset_requires_an_observed_zero_before_rearming() {
        let mut simulator = FakeSimulator::new(Duration::ZERO);
        let mut arming = Arming::default();
        arming.reset(&mut simulator).unwrap();
        simulator.clear_operations();
        simulator.failures.push(Failure::Write(VARIABLE.to_owned()));
        assert!(arming.reset(&mut simulator).is_err());
        simulator.queue_reads(VARIABLE, [1.0, 0.0, 1.0]);
        assert!(!arming.triggered(&mut simulator).unwrap());
        assert!(!arming.triggered(&mut simulator).unwrap());
        assert!(arming.triggered(&mut simulator).unwrap());
        assert_eq!(write_operations(&simulator).len(), 1);
    }
}
