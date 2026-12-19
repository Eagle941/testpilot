//! File loading, configuration and streaming CSV failures.

use std::io;
use std::num::ParseFloatError;
use std::path::PathBuf;
use std::time::Duration;

use thiserror::Error;

/// Validation failures for replay TOML contents.
#[derive(Debug, Clone, PartialEq, Error)]
pub enum ConfigError {
    #[error(
        "initialisation.zfw, initialisation.gw and initialisation.gwcg must be supplied together or all omitted"
    )]
    IncompleteInitialisationMassBalance,
    #[error(
        "initialisation.pressure_altitude and initialisation.geometric_height are mutually exclusive"
    )]
    ConflictingInitialisationAltitudeTargets,
    #[error("initialisation.pitch and initialisation.vertical_speed are mutually exclusive")]
    ConflictingInitialisationLongitudinalTargets,
    #[error("invalid initialisation.{field}: {reason}")]
    InvalidInitialisation {
        field: &'static str,
        reason: &'static str,
    },
    #[error("invalid TOML configuration: {0}")]
    Toml(#[from] toml::de::Error),

    #[error("unsupported format_version {found}; expected {expected}")]
    UnsupportedFormatVersion { found: u32, expected: u32 },

    #[error("{section} section must contain at least one entry")]
    EmptySection { section: &'static str },

    #[error("invalid {section} index `{index}`: indexes must be canonical non-negative integers")]
    InvalidIndex {
        section: &'static str,
        index: String,
    },

    #[error("non-contiguous {section} indexes: expected {expected}, found {found}")]
    NonContiguousIndex {
        section: &'static str,
        expected: usize,
        found: usize,
    },

    #[error("invalid {field} at inject.{index}: {reason}")]
    InvalidInjectionRange {
        index: usize,
        field: &'static str,
        reason: &'static str,
    },

    #[error("name at inject.{index} must not be empty")]
    EmptyInjectionName { index: usize },

    #[error("name at {section}.{index} must not have leading or trailing whitespace")]
    PaddedSignalName { section: &'static str, index: usize },

    #[error("invalid variable `{variable}` for signal `{signal}` at {section}.{index}")]
    InvalidVariable {
        signal: String,
        section: &'static str,
        index: usize,
        variable: String,
    },

    #[error("duplicate injection signal `{name}` at inject.{index}")]
    DuplicateInjectionSignal { index: usize, name: String },

    #[error("wind destination {variable} is assigned to both {first} and {second}")]
    DuplicateWind {
        variable: String,
        first: String,
        second: String,
    },

    #[error("name at record.{index} must not be empty")]
    EmptyRecordingName { index: usize },

    #[error("unit at record.{index} is required for A: variables")]
    MissingRecordingUnit { index: usize },

    #[error("unit at record.{index} must not be empty")]
    EmptyRecordingUnit { index: usize },

    #[error("invalid unit {unit:?} at record.{index}")]
    InvalidRecordingUnit { index: usize, unit: String },

    #[error("unit at record.{index} is only valid for A: variables, got `{variable}`")]
    UnexpectedRecordingUnit { index: usize, variable: String },

    #[error("max_sampling_rate at record.{index} ({value}) is invalid: {reason}")]
    InvalidRecordingSamplingRate {
        index: usize,
        value: f64,
        reason: &'static str,
    },

    #[error("duplicate recording signal `{name}` at record.{index}")]
    DuplicateRecordingSignal { index: usize, name: String },

    #[error("signal `{name}` is used in both inject and record sections")]
    DuplicateSignalAcrossSections { name: String },
}

/// Configuration file loading adds a path without obscuring typed validation failures.
#[derive(Debug, Error)]
pub enum InputError {
    #[error("failed to read configuration `{path}`: {source}")]
    Read {
        path: PathBuf,
        #[source]
        source: io::Error,
    },
    #[error("invalid configuration `{path}`: {source}")]
    Parse {
        path: PathBuf,
        #[source]
        source: Box<ConfigError>,
    },
    #[error("invalid scenario {path}: {source}")]
    Scenario {
        path: PathBuf,
        #[source]
        source: ScenarioError,
    },
}

/// Structural and numeric validation failures for scenario CSV input.
#[derive(Debug, Error)]
pub enum ScenarioError {
    #[error("failed to {operation} scenario for signal `{signal}`: {source}")]
    Csv {
        signal: String,
        operation: &'static str,
        #[source]
        source: csv::Error,
    },

    #[error("invalid {column} for signal `{signal}`{line_suffix}: {source}", line_suffix = format_line(*line))]
    ParseNumber {
        signal: String,
        column: &'static str,
        line: Option<u64>,
        #[source]
        source: ParseFloatError,
    },

    #[error("duplicate CSV header `{column}` at indexes {first_index} and {duplicate_index}")]
    DuplicateHeader {
        column: String,
        first_index: usize,
        duplicate_index: usize,
    },

    #[error("missing column `{column}` for signal `{signal}`")]
    MissingColumn { signal: String, column: String },

    #[error(
        "time column `{time_column}` and value column `{value_column}` for signal `{signal}` must be adjacent and ordered time then value"
    )]
    NonAdjacentColumns {
        signal: String,
        time_column: String,
        value_column: String,
    },

    #[error("half-populated time/value pair for signal `{signal}`{line_suffix}", line_suffix = format_line(*line))]
    HalfPopulatedPair { signal: String, line: Option<u64> },

    #[error("internally sparse samples for signal `{signal}`{line_suffix}", line_suffix = format_line(*line))]
    SparseSeries { signal: String, line: Option<u64> },

    #[error("non-finite timestamp for signal `{signal}`{line_suffix}", line_suffix = format_line(*line))]
    NonFiniteTime { signal: String, line: Option<u64> },

    #[error("negative timestamp {time_seconds} for signal `{signal}`{line_suffix}", line_suffix = format_line(*line))]
    NegativeTime {
        signal: String,
        time_seconds: f64,
        line: Option<u64>,
    },

    #[error("timestamp {time_seconds} for signal `{signal}` exceeds Duration's range{line_suffix}", line_suffix = format_line(*line))]
    TimeOutOfRange {
        signal: String,
        time_seconds: f64,
        line: Option<u64>,
    },

    #[error("non-finite value for signal `{signal}`{line_suffix}", line_suffix = format_line(*line))]
    NonFiniteValue { signal: String, line: Option<u64> },

    #[error("first timestamp for signal `{signal}` must be 0 seconds, got {time_seconds} seconds{line_suffix}", line_suffix = format_line(*line))]
    FirstTimestampNotZero {
        signal: String,
        time_seconds: f64,
        line: Option<u64>,
    },

    #[error("timestamp {time:?} for signal `{signal}` must be greater than {previous:?}{line_suffix}", line_suffix = format_line(*line))]
    NonIncreasingTime {
        signal: String,
        previous: Duration,
        time: Duration,
        line: Option<u64>,
    },

    #[error("value {value} for signal `{signal}` is outside source_range [{minimum}, {maximum}]{line_suffix}", line_suffix = format_line(*line))]
    ValueOutsideSourceRange {
        signal: String,
        value: f32,
        minimum: f32,
        maximum: f32,
        line: Option<u64>,
    },

    #[error("signal `{signal}` contains no samples")]
    MissingSamples { signal: String },
}

/// Formats an optional CSV line context suffix for parse failures.
fn format_line(line: Option<u64>) -> String {
    line.map_or_else(String::new, |line| format!(" at CSV line {line}"))
}
