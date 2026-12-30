//! Shared validation and native numeric readback for A32NX initialisation.

use crate::InitialisationError;
use testpilot_core::Simulator;

/// Compare endpoints directly to include values rounded exactly to a tolerance boundary.
pub fn within(actual: f64, target: f64, tolerance: f64) -> bool {
    (target - tolerance..=target + tolerance).contains(&actual)
}

/// Appends a signed target-minus-current error only outside the inclusive acceptance bounds.
/// Read failures remain diagnostic text so the original timeout and cleanup are preserved.
pub fn describe_deviation(
    output: &mut String,
    field: &str,
    target: f64,
    current: Result<f64, InitialisationError>,
    tolerance: f64,
    unit: &str,
) {
    match current {
        Ok(current) if !within(current, target, tolerance) => {
            output.push_str(&format!(
                "\n  {field}: target={target:.4} {unit}, current={current:.4} {unit}, difference(target-current)={:+.4} {unit}, tolerance=+/-{tolerance:.4} {unit}",
                target - current,
            ));
        }
        Ok(_) => {}
        Err(error) => output.push_str(&format!("\n  {field}: readback unavailable: {error}")),
    }
}

/// Moves a control setpoint toward its goal by at most the allowed elapsed-time step.
pub fn ramp_towards(value: f64, target: f64, maximum_change: f64) -> f64 {
    value + (target - value).clamp(-maximum_change, maximum_change)
}

/// Reads a native numeric LVAR without applying an SDK unit conversion.
pub fn read_native(
    simulator: &mut dyn Simulator,
    variable: &'static str,
) -> Result<f64, InitialisationError> {
    simulator.read(variable, None).map_err(|error| match error {
        testpilot_core::AdapterError::MissingLocalVariable { .. } => {
            InitialisationError::MissingInterface { variable }
        }
        error => InitialisationError::Readback(error),
    })
}

/// Defends aircraft-specific flight-condition boundaries against invalid targets.
pub fn validate_flight_condition_target(
    field: &'static str,
    value: f64,
) -> Result<(), InitialisationError> {
    if !value.is_finite() || value <= 0.0 {
        return Err(InitialisationError::InvalidFlightConditionTarget { field, value });
    }
    Ok(())
}

/// The simulator adapter checks the requested unit and returns a finite observation.
pub fn read_simvar(
    simulator: &mut dyn Simulator,
    variable: &'static str,
    unit: &'static str,
) -> Result<f64, InitialisationError> {
    simulator
        .read(variable, Some(unit))
        .map_err(InitialisationError::Readback)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::altitude::AltitudeReference;
    use crate::testing::*;
    use std::time::Duration;

    #[test]
    fn readiness_tolerances_are_inclusive() {
        for (target, tolerance) in [
            (60000.0, 100.0),
            (65000.0, 100.0),
            (25.0, 0.01),
            (1.0, 0.01),
        ] {
            for actual in [target - tolerance, target, target + tolerance] {
                assert!(within(actual, target, tolerance));
            }
            for actual in [target - tolerance - 0.000001, target + tolerance + 0.000001] {
                assert!(!within(actual, target, tolerance));
            }
        }
    }

    #[test]
    fn invalid_flight_condition_targets_are_rejected_before_simulator_io() {
        for field in ["pressure_altitude", "calibrated_airspeed"] {
            for value in [0.0, -1.0, f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
                let mut simulator = FakeSimulator::new(Duration::ZERO);
                let error = if field == "pressure_altitude" {
                    crate::altitude::A32nxAltitude::prepare(
                        &mut simulator,
                        AltitudeReference::Pressure,
                        value,
                        Duration::ZERO,
                        None,
                    )
                    .unwrap_err()
                } else {
                    crate::airspeed::A32nxAirspeed::prepare(
                        &mut simulator,
                        0.0,
                        None,
                        value,
                        Duration::ZERO,
                        false,
                    )
                    .unwrap_err()
                };
                assert!(
                    matches!(error, InitialisationError::InvalidFlightConditionTarget { field: actual, .. } if actual == field)
                );
                assert!(simulator.operations.is_empty());
            }
        }
    }
}
