//! Simulator I/O and clock contracts used by replay and aircraft integration.

use std::time::Duration;

use thiserror::Error;

/// Simulator operations used by aircraft setup, replay and telemetry.
pub trait Simulator {
    /// Reads a finite value without registering missing local variables.
    fn read(&mut self, variable: &str, unit: Option<&str>) -> Result<f64, AdapterError>;

    /// Writes a value, requiring a unit for `A:` variables and none for `K:` or `L:`.
    fn write(&mut self, variable: &str, value: f64, unit: Option<&str>)
    -> Result<(), AdapterError>;

    /// Returns the current simulator-clock time.
    fn simulation_time(&self) -> Result<Duration, AdapterError>;

    /// Reads an aircraft (`A:`) string variable using the SDK's string unit.
    fn read_string(&mut self, variable: &str) -> Result<String, AdapterError>;

    /// Check that a north/east/down command in m/s can be represented by the
    /// backend, without publishing it or performing simulator I/O.
    fn validate_wind(&self, wind: [f32; 3]) -> Result<(), AdapterError>;

    /// Hold north, east and down wind components in m/s until the next write.
    /// A zero vector must always clear the command, even if the atmosphere callback failed.
    fn write_wind(&mut self, wind: [f32; 3]) -> Result<(), AdapterError>;
}

/// Simulator-independent failures at the adapter boundary.
#[derive(Debug, Error)]
pub enum AdapterError {
    #[error(transparent)]
    Backend(Box<dyn std::error::Error + Send + Sync>),

    #[error("failed to read simulator time")]
    SimulationTimeUnavailable,

    #[error("local variable {variable} does not exist")]
    MissingLocalVariable { variable: String },

    #[error("failed to write {value} to {variable}")]
    WriteFailed { variable: String, value: f64 },

    #[error("failed to read {variable}")]
    ReadFailed { variable: String },

    #[error("simulator returned non-finite value {value} for {variable}")]
    NonFiniteRead { variable: String, value: f64 },
}
