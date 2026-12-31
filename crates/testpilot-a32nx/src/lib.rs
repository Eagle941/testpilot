//! A32NX detection, initialisation submission and actual-state readback.

#![cfg_attr(
    not(test),
    deny(
        clippy::expect_used,
        clippy::missing_docs_in_private_items,
        clippy::panic,
        clippy::todo,
        clippy::unimplemented,
        clippy::unreachable,
        clippy::unwrap_used
    )
)]

mod air_data;
mod airspeed;
mod altitude;
mod configuration;
mod equipment;
mod error;
mod flaps;
mod flight;
mod flight_path;
mod landing_gear;
mod loading;
mod orientation;
mod overrides;
mod setup;
mod throttle;
mod ths;

pub use error::InitialisationError;
use overrides::AIRCRAFT_READY;
pub use setup::Setup;
use testpilot_core::{AdapterError, Simulator};

/// Matches the A20N model code and its configured ATC localisation key (see README).
/// A readable FlyByWire readiness variable identifies the aircraft even when zero.
/// Only a missing flag means an A20N is unsupported. Other read failures abort arming.
pub fn supported(simulator: &mut dyn Simulator) -> Result<bool, AdapterError> {
    let Ok(model) = simulator.read_string("A:ATC MODEL") else {
        return Ok(false);
    };
    let model = model.trim();
    if !model.eq_ignore_ascii_case("A20N")
        && !model.eq_ignore_ascii_case("TT:ATCCOM.AC_MODEL_A20N.0.text")
    {
        return Ok(false);
    }
    match simulator.read(AIRCRAFT_READY, None) {
        Ok(_) => Ok(true),
        Err(AdapterError::MissingLocalVariable { .. }) => Ok(false),
        Err(error) => Err(error),
    }
}

/// Shared fake cockpit and clock for host tests.
#[cfg(any(test, feature = "test-support"))]
pub mod testing;

#[cfg(test)]
mod tests {
    use super::AIRCRAFT_READY;
    use crate::testing::*;
    use std::time::Duration;

    #[test]
    fn detects_aircraft_model_with_readable_zero_readiness() {
        for (model, expected) in [
            ("A20N", true),
            ("TT:ATCCOM.AC_MODEL_A20N.0.text", true),
            ("  a20n  ", true),
            (" tt:atccom.ac_model_a20n.0.TEXT ", true),
            ("A320", false),
            ("A388", false),
            ("C172", false),
            ("A20NX", false),
            ("TT:ATCCOM.AC_MODEL_A388.0.text", false),
            ("Airbus A320 Neo FlyByWire", false),
            ("", false),
            (" ", false),
        ] {
            let mut simulator = FakeSimulator::new(Duration::ZERO);
            simulator.string_reads.push_back(Ok(model.to_owned()));
            simulator.queue_reads(AIRCRAFT_READY, [0.0]);
            assert_eq!(
                crate::supported(&mut simulator).unwrap(),
                expected,
                "model {model:?}"
            );
            let mut operations = vec![Operation::ReadString("A:ATC MODEL".to_owned())];
            if expected {
                operations.push(Operation::Read {
                    variable: AIRCRAFT_READY.to_owned(),
                    unit: None,
                });
            }
            assert_eq!(simulator.operations, operations);
            assert_eq!(simulator.reads[AIRCRAFT_READY].is_empty(), expected);
        }
        let mut simulator = FakeSimulator::new(Duration::ZERO);
        assert!(!crate::supported(&mut simulator).unwrap());
    }

    #[test]
    fn detects_ready_a20n() {
        let mut simulator = FakeSimulator::new(Duration::ZERO);
        simulator.string_reads.push_back(Ok("A20N".to_owned()));
        simulator.queue_reads(AIRCRAFT_READY, [1.0]);
        assert!(crate::supported(&mut simulator).unwrap());
    }

    #[test]
    fn missing_ready_variable_is_distinct_from_read_failure() {
        for fail in [false, true] {
            let mut simulator = FakeSimulator::new(Duration::ZERO);
            simulator.string_reads.push_back(Ok("A20N".to_owned()));
            if fail {
                simulator.queue_reads(AIRCRAFT_READY, [1.0]);
                simulator
                    .failures
                    .push(Failure::Read(AIRCRAFT_READY.to_owned()));
            }
            let result = crate::supported(&mut simulator);
            if fail {
                assert!(matches!(
                    result,
                    Err(super::AdapterError::ReadFailed { .. })
                ));
            } else {
                assert!(!result.unwrap());
            }
            assert_eq!(
                simulator.operations,
                [
                    Operation::ReadString("A:ATC MODEL".to_owned()),
                    Operation::Read {
                        variable: AIRCRAFT_READY.to_owned(),
                        unit: None
                    },
                ]
            );
        }
    }
}
