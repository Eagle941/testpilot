//! MSFS-specific command and simulator I/O failures.

use testpilot_core::AdapterError;
use thiserror::Error;

/// First callback fault, retained until the module unloads.
#[derive(Clone, Copy, Debug, Error, PartialEq)]
pub enum CallbackError {
    /// A negative count cannot describe a buffer.
    #[error("atmosphere callback: negative point count {0}")]
    NegativeCount(i32),
    /// Invalid lengths, addresses, alignment or overlap.
    #[error("atmosphere callback: invalid {buffer} storage ({reason})")]
    Storage {
        /// Invalid buffer or pair of buffers.
        buffer: &'static str,
        /// Failed storage requirement.
        reason: &'static str,
    },
    /// Unknown input layout.
    #[error("atmosphere callback: unsupported record stride {0}, expected 308 or 320")]
    Stride(i32),
    /// Non-finite or non-positive input density.
    #[error("atmosphere callback: point {point} has invalid density {value} slugs/ft³")]
    Density {
        /// Zero-based input record index.
        point: usize,
        /// Rejected density.
        value: f32,
    },
}

/// Simulator interface validation, command publication and I/O failures.
#[derive(Debug, PartialEq, Error)]
pub enum SimulatorError {
    /// Nonzero wind requires a working callback.
    #[error("wind injection requires a working atmosphere callback in the A32NX Replay aircraft")]
    AtmosphereUnavailable,

    /// Conversion to the callback's feet per second would overflow.
    #[error(
        "wind component {value} m/s for `{variable}` cannot be represented as finite f32 feet/second"
    )]
    WindOutOfRange {
        /// Configured scenario axis.
        variable: String,
        /// Rejected component in metres per second.
        value: f32,
    },

    /// Simulator time cannot be represented as a nonnegative duration.
    #[error("invalid simulator time {value}")]
    InvalidSimulationTime {
        /// SDK clock reading in seconds.
        value: f64,
    },

    /// Ordinary writes require a finite value.
    #[error("cannot write non-finite value {value} to `{variable}`")]
    NonFiniteWrite {
        /// Prefixed destination.
        variable: String,
        /// Rejected simulator value.
        value: f64,
    },

    /// Unknown prefix or invalid name.
    #[error(
        "unsupported simulator variable `{variable}`; expected a non-empty A:, K: or L: prefix"
    )]
    UnsupportedVariable {
        /// Original simulator identifier.
        variable: String,
    },

    /// An aircraft variable has no usable unit.
    #[error("A: variable `{variable}` requires a non-empty unit")]
    MissingUnit {
        /// Aircraft variable requiring a unit.
        variable: String,
    },

    /// A local variable or key event was supplied with a unit.
    #[error("unit is only valid for A: variables, got `{variable}`")]
    UnexpectedUnit {
        /// Identifier requiring a unitless operation.
        variable: String,
    },

    /// The unit cannot be embedded in a calculator expression.
    #[error("invalid unit `{unit}` for `{variable}`")]
    InvalidUnit {
        /// Aircraft variable being accessed.
        variable: String,
        /// Rejected unit.
        unit: String,
    },

    /// Key events cannot be queried.
    #[error(
        "unsupported readable simulator variable `{variable}`; expected a non-empty A: or L: prefix"
    )]
    UnsupportedReadVariable {
        /// Requested read source.
        variable: String,
    },
}

impl From<SimulatorError> for AdapterError {
    fn from(error: SimulatorError) -> Self {
        Self::Backend(Box::new(error))
    }
}
