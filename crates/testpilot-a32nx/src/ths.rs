//! A32NX THS target preparation, command submission and actual-state readback.

use crate::InitialisationError;
use testpilot_core::Simulator;

use crate::configuration::{describe_deviation, read_native, within};

/// Inclusive THS acceptance tolerance in degrees.
const THS_TOLERANCE: f64 = 0.01;

/// Validate the shared wheel interface once before trim or flight commands.
pub fn validate_interface(simulator: &mut dyn Simulator) -> Result<(), InitialisationError> {
    read_native(simulator, TRIM_POSITION)?;
    Ok(())
}

/// Report a trim deviation even if the first frame reached the deadline.
pub fn describe(simulator: &mut dyn Simulator, target: f64, output: &mut String) {
    describe_deviation(
        output,
        "ths",
        target,
        read_trim_degrees(simulator),
        THS_TOLERANCE,
        "deg",
    );
}

/// Trim-wheel position published by A32NX in percent.
pub const TRIM_POSITION: &str = "L:A32NX_HYD_TRIM_WHEEL_PERCENT";
/// Transient manual trim demand consumed each simulator tick.
const TRIM_EVENT: &str = "K:AXIS_ELEV_TRIM_SET";

/// Validated manual trim-axis demand, prepared before any setup writes.
#[derive(Debug)]
pub struct A32nxThs {
    /// Integer event value corresponding to the requested THS degrees.
    axis: f64,
    /// Flight setup releases the seed to automatic trim. Only standalone
    /// setup continues to pursue a fixed trim target in degrees.
    standalone_target: Option<f64>,
}

impl A32nxThs {
    /// Calculate the event demand from the requested angle in degrees.
    pub fn prepare(degrees: f64, flight_setup: bool) -> Result<Self, InitialisationError> {
        Ok(Self {
            axis: Self::axis_demand(degrees)?,
            standalone_target: (!flight_setup).then_some(degrees),
        })
    }

    /// Never reseed manual trim during the measured pitch approach.
    pub fn submit(
        &self,
        simulator: &mut dyn Simulator,
        initial_ramp: bool,
    ) -> Result<(), InitialisationError> {
        if self.standalone_target.is_none() && !initial_ramp {
            return Ok(());
        }
        simulator
            .write(TRIM_EVENT, self.axis, None)
            .map_err(InitialisationError::Submit)
    }

    /// After seeding, trim stability is checked by the flight controller.
    pub fn is_ready(&self, simulator: &mut dyn Simulator) -> Result<bool, InitialisationError> {
        let Some(target) = self.standalone_target else {
            return Ok(true);
        };
        Ok(within(read_trim_degrees(simulator)?, target, THS_TOLERANCE))
    }

    /// Maps THS degrees to the SDK's integer event range without clamping.
    fn axis_demand(degrees: f64) -> Result<f64, InitialisationError> {
        if !degrees.is_finite() || !(-4.0..=13.5).contains(&degrees) {
            return Err(InitialisationError::InvalidThsTarget { degrees });
        }
        Ok((-16383.0 + (degrees + 4.0) * 32767.0 / 17.5).round())
    }
}

/// Validates the native trim wheel percentage and converts it to stabilizer degrees.
pub fn read_trim_degrees(simulator: &mut dyn Simulator) -> Result<f64, InitialisationError> {
    let percent = read_native(simulator, TRIM_POSITION)?;
    if !percent.is_finite() || !(0.0..=100.0).contains(&percent) {
        return Err(InitialisationError::InvalidReadback {
            variable: TRIM_POSITION,
            value: percent,
            reason: "trim wheel position must be finite and between 0 and 100 percent",
        });
    }
    Ok(-4.0 + percent * 17.5 / 100.0)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn axis_conversion_preserves_endpoints_and_rounds_to_integer_events() {
        for (degrees, axis) in [
            (-4.0, -16383.0),
            (0.0, -8893.0),
            (4.75, 1.0),
            (13.5, 16384.0),
        ] {
            assert_eq!(A32nxThs::axis_demand(degrees).unwrap(), axis);
        }
        for value in [
            -4.000001,
            13.500001,
            f64::NAN,
            f64::INFINITY,
            f64::NEG_INFINITY,
        ] {
            assert!(matches!(
                A32nxThs::axis_demand(value),
                Err(InitialisationError::InvalidThsTarget { .. })
            ));
        }
    }
}
