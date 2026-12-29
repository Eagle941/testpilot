//! Shared pitch/bank repositioning and readback, using aeronautical signs.
//!
//! A32NX ce46d9dbc7a90bd9afddc75d61c64316a6f78d0d negates simulator pitch
//! and bank in navigation/adirs.rs. a320_systems_wasm/src/lib.rs requests degrees
//! and degree per second. MSFS 2020 documents these SimVars as settable.

use crate::InitialisationError;
use testpilot_core::Simulator;

use crate::configuration::{describe_deviation, read_simvar, within};

/// Simulator pitch angle, with the opposite sign to aeronautical pitch.
pub const PITCH: &str = "A:PLANE PITCH DEGREES";
/// Simulator pitch rate, with the opposite sign to nose-up rotation.
pub const PITCH_RATE: &str = "A:ROTATION VELOCITY BODY X";
/// Simulator bank angle, with the opposite sign to right bank.
pub const BANK: &str = "A:PLANE BANK DEGREES";
/// Simulator roll rate, with the opposite sign to right roll.
pub const ROLL_RATE: &str = "A:ROTATION VELOCITY BODY Z";
/// Inclusive repositioning tolerance in degrees.
pub const ANGLE_TOLERANCE: f64 = 0.5;
/// Inclusive repositioning rate tolerance in degrees per second.
const RATE_TOLERANCE: f64 = 0.1;

/// The fixed target limits belong to the aircraft and are checked once per run.
pub fn validate(pitch: Option<f64>, roll: Option<f64>) -> Result<(), InitialisationError> {
    for (field, target, limit) in [("pitch", pitch, 90.0), ("roll", roll, 180.0)] {
        if let Some(degrees) = target
            && !(-limit..=limit).contains(&degrees)
        {
            return Err(InitialisationError::InvalidAttitudeTarget {
                field,
                degrees,
                minimum: -limit,
                maximum: limit,
            });
        }
    }
    Ok(())
}

/// Fresh attitude deviations in aeronautical signs. During natural flight the
/// roll rate is not a readiness criterion and the pitch seed no longer applies.
pub fn describe(
    simulator: &mut dyn Simulator,
    pitch: Option<f64>,
    bank: Option<f64>,
    natural_flight: bool,
    output: &mut String,
) {
    for (angle, rate, target, field, rate_field) in [
        (PITCH, PITCH_RATE, pitch, "pitch", "pitch_rate"),
        (BANK, ROLL_RATE, bank, "roll", "roll_rate"),
    ] {
        let Some(target) = target else { continue };
        describe_deviation(
            output,
            field,
            target,
            read_angle(simulator, angle, target),
            ANGLE_TOLERANCE,
            "deg",
        );
        if angle == PITCH || !natural_flight {
            describe_deviation(
                output,
                rate_field,
                0.0,
                read_rate(simulator, rate),
                RATE_TOLERANCE,
                "deg/s",
            );
        }
    }
}

/// Rotation rates use the same inverted sign convention as the angles.
fn read_rate(
    simulator: &mut dyn Simulator,
    variable: &'static str,
) -> Result<f64, InitialisationError> {
    read_simvar(simulator, variable, "degree per second").map(|value| -value)
}

/// One orientation target and its pre-write angle/rate observations.
#[derive(Debug)]
pub struct Orientation {
    /// Requested angle in degrees, positive nose up or right wing down.
    pub target: f64,
    /// Angle in degrees; bank is unwrapped around the target.
    pub observed: f64,
    /// Angular rate in degrees per second, using the same sign as the angle.
    pub rate: f64,
    /// Angle and angular-rate simulator variables, respectively.
    simvars: [&'static str; 2],
}

impl Orientation {
    /// The pitch seed is level for vertical-speed feedback.
    pub fn pitch(simulator: &mut dyn Simulator, target: f64) -> Result<Self, InitialisationError> {
        Self::new(simulator, [PITCH, PITCH_RATE], target)
    }

    /// Capture the bank angle and roll rate together before submission.
    pub fn bank(simulator: &mut dyn Simulator, target: f64) -> Result<Self, InitialisationError> {
        Self::new(simulator, [BANK, ROLL_RATE], target)
    }

    /// Captures the configured angle and rate before any setup commands.
    fn new(
        simulator: &mut dyn Simulator,
        simvars: [&'static str; 2],
        target: f64,
    ) -> Result<Self, InitialisationError> {
        Ok(Self {
            target,
            observed: read_angle(simulator, simvars[0], target)?,
            rate: read_rate(simulator, simvars[1])?,
            simvars,
        })
    }

    /// Confirms the target and a small angular rate using cached readback.
    pub fn is_ready(&self) -> bool {
        self.angle_ready() && self.rate.abs() <= RATE_TOLERANCE
    }

    /// Natural flight allows rotation while inside the commanded bank band.
    pub fn angle_ready(&self) -> bool {
        within(self.observed, self.target, ANGLE_TOLERANCE)
    }

    /// Applies the requested angle and clears rotation while systems are inhibited.
    pub fn submit(&self, simulator: &mut dyn Simulator) -> Result<(), InitialisationError> {
        for (variable, value, unit) in [
            (self.simvars[0], -self.target, "degrees"),
            (self.simvars[1], 0.0, "degree per second"),
        ] {
            simulator
                .write(variable, value, Some(unit))
                .map_err(InitialisationError::Submit)?;
        }
        Ok(())
    }
}

/// Reads an aeronautical angle; only bank wraps across the ±180-degree boundary.
fn read_angle(
    simulator: &mut dyn Simulator,
    variable: &'static str,
    target: f64,
) -> Result<f64, InitialisationError> {
    let observed = -read_simvar(simulator, variable, "degrees")?;
    Ok(if variable == BANK {
        target + (observed - target + 180.0).rem_euclid(360.0) - 180.0
    } else {
        observed
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    use crate::testing::*;
    use std::time::Duration;

    #[test]
    fn orientation_accepts_inclusive_attitude_and_rate_limits() {
        for (simvars, target) in [([PITCH, PITCH_RATE], 5.0), ([BANK, ROLL_RATE], -15.0)] {
            for (angle_error, rate, ready) in [
                (-0.5, -0.1, true),
                (0.5, 0.1, true),
                (-0.501, 0.0, false),
                (0.501, 0.0, false),
                (0.0, -0.101, false),
                (0.0, 0.101, false),
            ] {
                let mut simulator = FakeSimulator::new(Duration::ZERO);
                simulator.queue_reads(simvars[0], [-(target + angle_error)]);
                simulator.queue_reads(simvars[1], [-rate]);
                let orientation = Orientation::new(&mut simulator, simvars, target).unwrap();
                assert_eq!(orientation.is_ready(), ready);
                orientation.submit(&mut simulator).unwrap();
                assert_eq!(
                    write_operations(&simulator),
                    [
                        Operation::Write {
                            variable: simvars[0].to_owned(),
                            value: -target,
                        },
                        Operation::Write {
                            variable: simvars[1].to_owned(),
                            value: 0.0,
                        },
                    ]
                );
                assert_eq!(
                    simulator.write_units,
                    [
                        (simvars[0].to_owned(), Some("degrees".to_owned())),
                        (simvars[1].to_owned(), Some("degree per second".to_owned())),
                    ]
                );
            }
        }
    }

    #[test]
    fn configured_roll_accepts_equivalent_readback_across_the_180_degree_boundary() {
        for (target, native_readback) in [
            (180.0, 180.0),
            (-180.0, -180.0),
            (179.75, 180.0),
            (-179.75, -180.0),
        ] {
            let mut simulator = flight_simulator();
            simulator.set_reads("A:PLANE BANK DEGREES", [native_readback]);
            assert!(
                Orientation::bank(&mut simulator, target)
                    .unwrap()
                    .is_ready()
            );
        }
    }
}
