//! Simulator variable validation, expression formatting and result decoding.

use std::ffi::CStr;
use std::fmt::Write;
use std::time::Duration;

use crate::SimulatorError;
use testpilot_config::valid_variable_component;
use testpilot_core::AdapterError;

/// Convert the simulator clock in seconds, preserving the distinction between
/// a failed SDK read and a value outside the range of a duration.
pub fn decode_simulation_time(value: Option<f64>) -> Result<Duration, AdapterError> {
    let value = value.ok_or(AdapterError::SimulationTimeUnavailable)?;
    Duration::try_from_secs_f64(value)
        .map_err(|_| SimulatorError::InvalidSimulationTime { value }.into())
}

/// Converts an SDK string result, reporting missing or invalid UTF-8 values without panicking.
pub fn decode_string_read(value: Option<&CStr>, variable: &str) -> Result<String, AdapterError> {
    value
        .and_then(|value| value.to_str().ok())
        .map(str::to_owned)
        .ok_or_else(|| AdapterError::ReadFailed {
            variable: variable.to_owned(),
        })
}

/// Ordinary writes use f64 directly. Only wind needs a narrower representation.
fn validate_write_value(variable: &str, value: f64) -> Result<(), SimulatorError> {
    if !value.is_finite() {
        return Err(SimulatorError::NonFiniteWrite {
            variable: variable.to_owned(),
            value,
        });
    }
    Ok(())
}

/// Reads and writes obey the same name and unit rules. K: events are write-only.
fn validate_variable(variable: &str, unit: Option<&str>) -> Result<(), SimulatorError> {
    if !matches!(variable.as_bytes(), [b'A' | b'K' | b'L', b':', ..])
        || !valid_variable_component(&variable[2..])
    {
        return Err(SimulatorError::UnsupportedVariable {
            variable: variable.to_owned(),
        });
    }
    if variable.starts_with("A:") {
        let unit = unit.filter(|unit| !unit.trim().is_empty()).ok_or_else(|| {
            SimulatorError::MissingUnit {
                variable: variable.to_owned(),
            }
        })?;
        if !valid_variable_component(unit) {
            return Err(SimulatorError::InvalidUnit {
                variable: variable.to_owned(),
                unit: unit.to_owned(),
            });
        }
    } else if unit.is_some() {
        return Err(SimulatorError::UnexpectedUnit {
            variable: variable.to_owned(),
        });
    }
    Ok(())
}

/// Build the NUL-terminated argument for an MSFS write.
///
/// The MSFS calculator uses reverse Polish notation, so the value comes
/// before its destination. The `>` marks a write. For example,
/// `10000 (>A:PLANE ALTITUDE, feet)` sets an aircraft variable in feet.
/// In `0 (>K:AXIS_ELEVATOR_SET)`, the key event defines how to interpret
/// its parameter, so the expression omits the unit.
///
/// For a local variable such as `L:REPLAYER_ARMED`, the adapter passes only
/// `REPLAYER_ARMED` to `register_named_variable`. It then writes the original
/// `f64` by ID with `set_named_variable_value` to preserve precision.
pub fn prepare_write<'a>(
    output: &'a mut String,
    variable: &str,
    value: f64,
    unit: Option<&str>,
) -> Result<&'a CStr, SimulatorError> {
    validate_write_value(variable, value)?;
    validate_variable(variable, unit)?;
    output.clear();
    // Formatting primitive values into a String is infallible.
    if let Some(name) = variable.strip_prefix("L:") {
        output.push_str(name);
    } else if let Some(unit) = unit {
        let _ = write!(output, "{value} (>{variable}, {unit})");
    } else {
        let _ = write!(output, "{value} (>{variable})");
    }
    terminate(output, variable)
}

/// Build the NUL-terminated argument for an MSFS read.
///
/// The calculator reads an aircraft variable in the requested unit, as in
/// `(A:PLANE ALTITUDE, feet)`. For text, `string` occupies the unit field,
/// as in `(A:ATC MODEL, string)`.
///
/// Key events (`K:`) are commands with no value to read. Once validation
/// succeeds, only a local variable (`L:`) can lack a unit. The adapter strips
/// the prefix so `check_named_variable` can look up the name without creating it.
pub fn prepare_read<'a>(
    output: &'a mut String,
    variable: &str,
    unit: Option<&str>,
) -> Result<&'a CStr, SimulatorError> {
    if variable.starts_with("K:") {
        return Err(SimulatorError::UnsupportedReadVariable {
            variable: variable.to_owned(),
        });
    }
    validate_variable(variable, unit)?;
    output.clear();
    if let Some(unit) = unit {
        let _ = write!(output, "({variable}, {unit})");
    } else {
        output.push_str(&variable[2..]);
    }
    terminate(output, variable)
}

/// Borrow the SDK argument directly from the reusable buffer.
fn terminate<'a>(output: &'a mut String, variable: &str) -> Result<&'a CStr, SimulatorError> {
    output.push('\0');
    CStr::from_bytes_with_nul(output.as_bytes()).map_err(|_| SimulatorError::UnsupportedVariable {
        variable: variable.to_owned(),
    })
}

#[cfg(test)]
mod tests {
    use std::time::Duration;

    use super::{decode_simulation_time, prepare_read, prepare_write};
    use crate::SimulatorError;
    use testpilot_core::AdapterError;

    #[test]
    fn simulator_time_distinguishes_missing_and_invalid_seconds() {
        assert_eq!(
            decode_simulation_time(Some(1.25)).unwrap(),
            Duration::from_millis(1250)
        );
        assert!(matches!(
            decode_simulation_time(None),
            Err(AdapterError::SimulationTimeUnavailable)
        ));
        for value in [-1.0, f64::NAN, f64::INFINITY, f64::MAX] {
            assert!(matches!(
                decode_simulation_time(Some(value)),
                Err(AdapterError::Backend(_))
            ));
        }
    }

    #[test]
    fn string_reads_use_the_sdk_string_unit_and_reject_unavailable_or_invalid_results() {
        let mut code = String::new();
        prepare_read(&mut code, "A:ATC MODEL", Some("string")).unwrap();
        assert_eq!(code, "(A:ATC MODEL, string)\0");
        assert_eq!(
            super::decode_string_read(Some(c"A20N"), "A:ATC MODEL").unwrap(),
            "A20N"
        );
        assert_eq!(
            super::decode_string_read(Some(c""), "A:ATC MODEL").unwrap(),
            ""
        );
        let invalid = c"\xff";
        for value in [None, Some(invalid)] {
            assert!(matches!(
                super::decode_string_read(value, "A:ATC MODEL"),
                Err(AdapterError::ReadFailed { variable }) if variable == "A:ATC MODEL"
            ));
        }
    }

    #[test]
    fn ordinary_writes_accept_finite_values_outside_axis_ranges() {
        for variable in ["L:TEST", "K:AXIS_ELEVATOR_SET"] {
            for value in [-f64::MAX, f64::MAX] {
                prepare_write(&mut String::new(), variable, value, None).unwrap();
            }
        }
    }

    #[test]
    fn builds_key_event_and_local_variable_writes() {
        let mut output = String::with_capacity(64);

        prepare_write(&mut output, "K:AXIS_ELEVATOR_SET", -8192.5, None).unwrap();
        assert_eq!(output, "-8192.5 (>K:AXIS_ELEVATOR_SET)\0");

        prepare_write(&mut output, "L:A32NX_EXAMPLE", 1.0, None).unwrap();
        assert_eq!(output, "A32NX_EXAMPLE\0");
    }

    #[test]
    fn rejects_malformed_names_and_units_on_both_paths() {
        let mut code = String::new();
        for invalid in ["", " ", "name\0", "name(", "name)", "name,unit", "name\n"] {
            for prefix in ["A:", "L:"] {
                let variable = format!("{prefix}{invalid}");
                let unit = (prefix == "A:").then_some("feet");
                assert!(prepare_read(&mut code, &variable, unit).is_err());
                assert!(prepare_write(&mut code, &variable, 1.0, unit).is_err());
            }
            assert!(prepare_read(&mut code, "A:PLANE ALTITUDE", Some(invalid)).is_err());
            assert!(prepare_write(&mut code, "A:PLANE ALTITUDE", 1.0, Some(invalid)).is_err());
        }
    }

    #[test]
    fn builds_aircraft_and_local_variable_reads() {
        let mut output = String::new();

        prepare_read(&mut output, "A:PLANE PITCH DEGREES", Some("radians")).unwrap();
        assert_eq!(output, "(A:PLANE PITCH DEGREES, radians)\0");

        prepare_read(&mut output, "L:EXAMPLE", None).unwrap();
        assert_eq!(output, "EXAMPLE\0");
        for invalid in ["", "L:", "L:NAME\0SUFFIX", "L:BAD)", "L:NAME,unit"] {
            assert!(prepare_read(&mut output, invalid, None).is_err());
        }

        assert_eq!(
            prepare_read(&mut output, "A:TEST", None),
            Err(SimulatorError::MissingUnit {
                variable: "A:TEST".to_owned(),
            })
        );
        assert_eq!(
            prepare_read(&mut output, "L:TEST", Some("number")),
            Err(SimulatorError::UnexpectedUnit {
                variable: "L:TEST".to_owned(),
            })
        );
        assert_eq!(
            prepare_read(&mut output, "K:EVENT", None),
            Err(SimulatorError::UnsupportedReadVariable {
                variable: "K:EVENT".to_owned(),
            })
        );
    }

    #[test]
    fn reuses_and_clears_the_output_buffer() {
        let mut buffer = String::with_capacity(64);
        let capacity = buffer.capacity();

        prepare_write(&mut buffer, "K:AXIS_AILERONS_SET", 16384.0, None).unwrap();
        let original = buffer.as_ptr();
        assert_eq!(
            prepare_write(&mut buffer, "L:X", f64::MAX, None).unwrap(),
            c"X"
        );
        assert_eq!(
            prepare_read(&mut buffer, "A:PLANE ALTITUDE", Some("feet")).unwrap(),
            c"(A:PLANE ALTITUDE, feet)"
        );
        assert_eq!(prepare_read(&mut buffer, "L:X", None).unwrap(), c"X");
        assert_eq!(buffer.as_ptr(), original);
        assert_eq!(buffer.capacity(), capacity);
    }

    #[test]
    fn rejects_invalid_destinations_and_values() {
        let mut output = String::new();

        for variable in ["AXIS_ELEVATOR_SET", "K:", "A:", "L:BAD\0NAME"] {
            assert_eq!(
                prepare_write(&mut output, variable, 0.0, None),
                Err(SimulatorError::UnsupportedVariable {
                    variable: variable.to_owned(),
                })
            );
        }
        match prepare_write(&mut output, "L:TEST", f64::NAN, None) {
            Err(SimulatorError::NonFiniteWrite { variable, value })
                if variable == "L:TEST" && value.is_nan() => {}
            unexpected => panic!("expected non-finite write error, got: {unexpected:?}"),
        }
    }

    #[test]
    fn builds_aircraft_writes_with_explicit_units_and_reuses_the_buffer() {
        let mut output = String::with_capacity(128);
        let capacity = output.capacity();
        prepare_write(&mut output, "A:PLANE ALTITUDE", 10000.0, Some("feet")).unwrap();
        assert_eq!(output, "10000 (>A:PLANE ALTITUDE, feet)\0");
        prepare_write(&mut output, "A:AIRSPEED INDICATED", 250.0, Some("knots")).unwrap();
        assert_eq!(output, "250 (>A:AIRSPEED INDICATED, knots)\0");
        prepare_write(&mut output, "L:X", 0.0, None).unwrap();
        assert_eq!(output, "X\0");
        assert_eq!(output.capacity(), capacity);
    }

    #[test]
    fn rejects_missing_inappropriate_and_malformed_write_units() {
        let mut output = String::new();
        for unit in [None, Some(""), Some(" ")] {
            assert!(matches!(
                prepare_write(&mut output, "A:PLANE ALTITUDE", 10000.0, unit),
                Err(SimulatorError::MissingUnit { .. })
            ));
        }
        for variable in ["K:FLAPS_UP", "L:TEST"] {
            for unit in ["number", ""] {
                assert!(matches!(
                    prepare_write(&mut output, variable, 0.0, Some(unit)),
                    Err(SimulatorError::UnexpectedUnit { .. })
                ));
            }
        }
        for unit in ["feet\0", "feet)", "(feet", "feet,number"] {
            assert!(matches!(
                prepare_write(&mut output, "A:PLANE ALTITUDE", 10000.0, Some(unit)),
                Err(SimulatorError::InvalidUnit { .. })
            ));
        }
        for variable in ["A: ", "A:PLANE ALTITUDE, feet)", "A:PLANE ALTITUDE\0"] {
            assert!(matches!(
                prepare_write(&mut output, variable, 10000.0, Some("feet")),
                Err(SimulatorError::UnsupportedVariable { .. })
            ));
        }
        for value in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            assert!(matches!(
                prepare_write(&mut output, "A:AIRSPEED INDICATED", value, Some("knots")),
                Err(SimulatorError::NonFiniteWrite { .. })
            ));
        }
    }
}
