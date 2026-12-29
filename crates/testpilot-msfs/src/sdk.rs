//! MSFS simulator I/O through the legacy Gauge API.

use std::ffi::CStr;
use std::time::Duration;

use crate::simulator::{decode_simulation_time, decode_string_read, prepare_read, prepare_write};
use crate::wind;
use testpilot_core::{AdapterError, Simulator};

/// MSFS implementation backed by the legacy Gauge API.
#[derive(Default)]
pub struct MsfsSimulator {
    /// Reused for NUL-terminated calculator expressions and local names.
    buffer: String,
    /// Monitor the independent atmosphere callback from the gauge thread.
    wind: wind::Diagnostics,
}

impl Simulator for MsfsSimulator {
    fn read_string(&mut self, variable: &str) -> Result<String, AdapterError> {
        let code = prepare_read(&mut self.buffer, variable, Some("string"))?;
        let mut value = std::ptr::null();
        let success = execute(code, Output::String(&mut value));
        let value = if success && !value.is_null() {
            // SAFETY: on success the SDK owns a NUL-terminated string. Copy it
            // before any subsequent SDK call can invalidate the pointer.
            Some(unsafe { CStr::from_ptr(value) })
        } else {
            None
        };
        decode_string_read(value, variable)
    }

    fn simulation_time(&self) -> Result<Duration, AdapterError> {
        let now = decode_simulation_time(number(c"(E:SIMULATION TIME, seconds)"))?;
        self.wind.report(now);
        Ok(now)
    }

    fn write(
        &mut self,
        variable: &str,
        value: f64,
        unit: Option<&str>,
    ) -> Result<(), AdapterError> {
        let code = prepare_write(&mut self.buffer, variable, value, unit)?;
        let success = if variable.starts_with("L:") {
            // Preserve FLOAT64 values such as passenger seat masks.
            write_local(code, value)
        } else {
            execute(code, Output::None)
        };
        if !success {
            return Err(AdapterError::WriteFailed {
                variable: variable.to_owned(),
                value,
            });
        }
        Ok(())
    }

    fn validate_wind(&self, wind: [f32; 3]) -> Result<(), AdapterError> {
        wind::prepare_wind(wind)?;
        Ok(())
    }

    fn write_wind(&mut self, wind: [f32; 3]) -> Result<(), AdapterError> {
        Ok(wind::write_wind(wind)?)
    }

    fn read(&mut self, variable: &str, unit: Option<&str>) -> Result<f64, AdapterError> {
        let code = prepare_read(&mut self.buffer, variable, unit)?;
        let value = if variable.starts_with("L:") {
            read_local(code).ok_or_else(|| AdapterError::MissingLocalVariable {
                variable: variable.to_owned(),
            })
        } else {
            number(code).ok_or_else(|| AdapterError::ReadFailed {
                variable: variable.to_owned(),
            })
        }?;
        if !value.is_finite() {
            return Err(AdapterError::NonFiniteRead {
                variable: variable.to_owned(),
                value,
            });
        }
        Ok(value)
    }
}

/// Exactly one calculator result slot is used, or none for a write.
enum Output<'a> {
    /// Discard the result.
    None,
    /// Numeric readback.
    Number(&'a mut f64),
    /// SDK-owned string pointer.
    String(&'a mut *const std::ffi::c_char),
}

/// The SDK accepts a borrowed C string and returns a nonzero BOOL on success.
fn execute(code: &CStr, output: Output<'_>) -> bool {
    use std::ptr::null_mut;
    let (number, string) = match output {
        Output::None => (null_mut(), null_mut()),
        Output::Number(slot) => (std::ptr::from_mut(slot), null_mut()),
        Output::String(slot) => (null_mut(), std::ptr::from_mut(slot)),
    };
    // SAFETY: code and the selected output slot live through the synchronous
    // call. All unused SDK result pointers are null.
    unsafe { msfs::sys::execute_calculator_code(code.as_ptr(), number, null_mut(), string) != 0 }
}

/// A successful expression without a numeric result must fail finite validation.
fn number(code: &CStr) -> Option<f64> {
    let mut value = f64::NAN;
    execute(code, Output::Number(&mut value)).then_some(value)
}

/// Read an existing local variable by its name without the `L:` prefix.
///
/// Aircraft detection distinguishes a missing readiness flag from one set
/// to zero. Registration would create a missing flag with value zero, and
/// `get_named_variable_value` also returns zero for an unknown ID. We use
/// `check_named_variable` first and return `None` if it reports `-1`.
fn read_local(name: &CStr) -> Option<f64> {
    // SAFETY: the name lives through the synchronous lookup.
    let id = unsafe { msfs::sys::check_named_variable(name.as_ptr()) };
    // SAFETY: only an existing ID is used, on the same gauge thread.
    (id != -1).then(|| unsafe { msfs::sys::get_named_variable_value(id) })
}

/// Write a local variable by its name without the `L:` prefix.
///
/// `register_named_variable` reuses an existing ID or creates the variable.
/// This lets the gauge initialise `L:REPLAYER_ARMED` on its first reset.
///
/// We reject `-1` defensively. The SDK setter returns no status, so `true`
/// means the gauge issued the write. Confirming the value requires a read.
fn write_local(name: &CStr, value: f64) -> bool {
    // SAFETY: the name lives through the synchronous registration.
    let id = unsafe { msfs::sys::register_named_variable(name.as_ptr()) };
    if id == -1 {
        return false;
    }
    // SAFETY: the SDK just registered this ID on the same gauge thread.
    unsafe { msfs::sys::set_named_variable_value(id, value) };
    true
}
