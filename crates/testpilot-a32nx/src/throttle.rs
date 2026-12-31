//! Direct A32NX throttle-axis commands, independent of mapping LVARs.
//!
//! Verified against aircraft revision ce46d9dbc7a90bd9afddc75d61c64316a6f78d0d:
//! ThrottleAxisMapping divides EX1 event values by 16384, then applies each
//! engine's calibration internally. Its default idle detent spans -0.55..-0.45;
//! -8192 selects the centre (-0.5). The MVP uses that fixed idle floor without
//! querying throttle mappings or automation state.

use std::time::Duration;

use crate::InitialisationError;
use testpilot_core::Simulator;

/// Absolute throttle events accepted by the A32NX WASM event handler.
pub const THROTTLE_EVENTS: [&str; 2] = ["K:THROTTLE1_AXIS_SET_EX1", "K:THROTTLE2_AXIS_SET_EX1"];
/// Fixed idle floor for the standard A32NX axis mapping (-0.5 * 16384).
pub const IDLE_AXIS: f64 = -8192.0;
/// Time constant for damping the controller while the engines respond to lever movement.
const RESPONSE_SECONDS: f64 = 2.0;
/// Two response stages contribute to the speed change during level capture.
pub const LEVEL_RESPONSE_SECONDS: f64 = 2.0 * RESPONSE_SECONDS;

/// Common raw EX1 demand for both thrust levers.
#[derive(Debug)]
pub struct A32nxThrottles {
    /// Continuous raw axis value; quantise only when submitting events.
    axis: f64,
    /// Lagged demand used to estimate how much of the latest lever movement is still pending.
    responding_axis: f64,
    /// Second stage for the longer delay between a lever change and measured
    /// acceleration during coupled altitude and airspeed recovery.
    delayed_axis: f64,
}

impl A32nxThrottles {
    /// Starts the ramp at idle instead of commanding the reverse range.
    pub const fn new() -> Self {
        Self {
            axis: IDLE_AXIS,
            responding_axis: IDLE_AXIS,
            delayed_axis: IDLE_AXIS,
        }
    }

    /// Estimate the acceleration (kt/s) still pending under the previous
    /// command. Limit the estimate so measured drift retains authority.
    pub fn pending_acceleration(&mut self, elapsed: Duration, level_capture: bool) -> f64 {
        let dt = elapsed.as_secs_f64() / RESPONSE_SECONDS;
        let weight = -(-dt).exp_m1();
        let movement = self.axis - self.responding_axis;
        self.responding_axis += movement * weight;
        if level_capture {
            // Exact response of two cascaded equal lags to a fixed axis demand.
            // Use the previous first-stage value, even for late samples.
            self.delayed_axis +=
                (self.axis - self.delayed_axis) * weight - movement * dt * (1.0 - weight);
            ((self.axis - self.delayed_axis) * 0.00038).clamp(-2.5, 2.5)
        } else {
            ((self.axis - self.responding_axis) * 0.0004).clamp(-1.5, 1.5)
        }
    }

    /// Applies a raw increment between idle and maximum, returning whether it stayed fixed.
    pub fn adjust(&mut self, change: f64) -> bool {
        let previous = self.axis;
        self.axis = (self.axis + change).clamp(IDLE_AXIS, 16384.0);
        self.axis == previous
    }

    /// Quantise only the command, retaining continuous feedback history.
    pub fn command(&self) -> f64 {
        self.axis.round()
    }
}

/// Submit the same EX1 axis command to both engines.
pub fn submit(simulator: &mut dyn Simulator, command: f64) -> Result<(), InitialisationError> {
    for event in THROTTLE_EVENTS {
        simulator
            .write(event, command, None)
            .map_err(InitialisationError::Submit)?;
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn level_capture_response_is_independent_of_sample_spacing() {
        let mut throttles = A32nxThrottles::new();
        throttles.adjust(5000.0);
        let initial = throttles.pending_acceleration(Duration::ZERO, true);
        assert!((initial - 1.9).abs() < 1e-9);
        throttles.pending_acceleration(Duration::from_millis(1300), true);
        let pending = throttles.pending_acceleration(Duration::from_millis(700), true);
        let mut single = A32nxThrottles::new();
        single.adjust(5000.0);
        assert!((pending - single.pending_acceleration(Duration::from_secs(2), true)).abs() < 1e-9);
        assert!((pending - 2.0 * initial / std::f64::consts::E).abs() < 1e-9);
    }
}
