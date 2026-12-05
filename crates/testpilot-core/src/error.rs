//! Typed domain errors produced by configuration, scenario, and playback logic.
//!
//! File-system and simulator-facing variants retain underlying failures as
//! inspectable error sources.
#![allow(missing_docs)]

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

    #[error("unexpected field `{field}` in section `{section}`")]
    UnexpectedField { section: String, field: String },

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

    #[error("simulator_range at inject.{index} must remain within [-16383, 16384]")]
    UnsafeSimulatorRange { index: usize },

    #[error("name at inject.{index} must not be empty")]
    EmptyInjectionName { index: usize },

    #[error("duplicate injection signal `{name}` at inject.{index}")]
    DuplicateInjectionSignal { index: usize, name: String },

    #[error("name at record.{index} must not be empty")]
    EmptyRecordingName { index: usize },

    #[error("variable at record.{index} must not be empty")]
    EmptyRecordingVariable { index: usize },

    #[error("unit at record.{index} is required for A: variables")]
    MissingRecordingUnit { index: usize },

    #[error("unit at record.{index} must not be empty")]
    EmptyRecordingUnit { index: usize },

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
pub enum ConfigFileError {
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
}

/// Initialisation submission, readback, readiness and deadline failures.
#[derive(Debug, Clone, PartialEq, Error)]
pub enum InitialisationError {
    #[error("aircraft contacted the ground before pitch initialisation completed")]
    GroundContactDuringPitchSetup,
    #[error(
        "cannot approach pitch playback altitude {target} ft at {rate:+.2} ft/s from the calculated starting altitude {seed} ft"
    )]
    InvalidPitchApproachAltitude { target: f64, rate: f64, seed: f64 },
    #[error("invalid flight-path setup: {reason}")]
    InvalidFlightPath { reason: &'static str },
    #[error(
        "crossed playback {field} {target} ft at {current} ft before flight conditions stabilised (vertical speed target {vertical_speed} ft/min)"
    )]
    MissedPlaybackAltitude {
        field: &'static str,
        target: f64,
        current: f64,
        vertical_speed: f64,
    },
    #[error(
        "passed playback {field} {target} ft at {current} ft before conditions stabilised at pitch {pitch} deg"
    )]
    MissedPitchPlaybackAltitude {
        field: &'static str,
        target: f64,
        current: f64,
        pitch: f64,
    },
    #[error(
        "invalid initialisation {field} {degrees} degrees; must be finite and between {minimum} and {maximum} degrees inclusive"
    )]
    InvalidAttitudeTarget {
        field: &'static str,
        degrees: f64,
        minimum: f64,
        maximum: f64,
    },
    #[error("invalid initialisation target {field}: {value}; must be finite and strictly positive")]
    InvalidFlightConditionTarget { field: &'static str, value: f64 },
    #[error(
        "pressure-altitude correction from {plane_altitude} ft geometric and {pressure_altitude} ft pressure altitude to {target} ft produced non-finite demand {value}"
    )]
    InvalidAltitudeCorrection {
        plane_altitude: f64,
        pressure_altitude: f64,
        target: f64,
        value: f64,
    },
    #[error(
        "geometric_height correction from {plane_altitude} ft plane altitude and {observed} ft above ground to {target} ft above ground produced non-finite demand {value}"
    )]
    InvalidGeometricHeightDemand {
        plane_altitude: f64,
        observed: f64,
        target: f64,
        value: f64,
    },
    #[error(
        "airspeed correction from demand {previous_demand} kt and readback {observed} kt to target {target} kt produced invalid demand {value} kt; expected a finite, non-negative value"
    )]
    InvalidAirspeedCorrection {
        previous_demand: f64,
        observed: f64,
        target: f64,
        value: f64,
    },
    #[error(
        "initialisation speed {target} kt exceeds the A32NX gear-extended limit of {maximum} kt"
    )]
    GearExtendedSpeedLimit { target: f64, maximum: f64 },
    #[error("cannot represent initialisation readiness budget {seconds} simulator seconds")]
    InvalidInitialisationDuration { seconds: f64 },
    #[error("invalid flap lever detent {detent}: must be between 0 and 4 inclusive")]
    InvalidFlapsTarget { detent: u8 },
    #[error("required initialisation readback variable {variable} does not exist")]
    MissingInterface { variable: &'static str },
    #[error("initialisation readback {field} is missing")]
    MissingReadback { field: &'static str },
    #[error("invalid initialisation readback from {variable}: {value}; {reason}")]
    InvalidReadback {
        variable: &'static str,
        value: f64,
        reason: &'static str,
    },
    #[error(
        "invalid THS target {degrees} degrees: must be finite and between -4 and 13.5 inclusive"
    )]
    InvalidThsTarget { degrees: f64 },
    #[error("invalid A32NX loading targets {targets:?}: {reason}")]
    InvalidLoadingTargets {
        targets: Box<crate::config::InitialisationConfig>,
        reason: &'static str,
    },
    #[error(
        "A32NX loading targets {targets:?} are unreachable within passenger, cargo and baggage constraints"
    )]
    UnreachableLoading {
        targets: Box<crate::config::InitialisationConfig>,
    },
    #[error(
        "aircraft initialisation timed out after {seconds} simulator seconds; pending parameters at the last check: {pending:?}{details}", seconds = .timeout.as_secs_f64()
    )]
    Timeout {
        timeout: Duration,
        targets: Box<crate::config::InitialisationConfig>,
        pending: Vec<&'static str>,
        details: String,
    },
    #[error("initialisation simulator time moved backwards from {previous:?} to {current:?}")]
    ClockMovedBackwards {
        previous: Duration,
        current: Duration,
    },
    #[error("initialisation readback {field} must be finite, got {value}")]
    NonFiniteReadback { field: &'static str, value: f64 },
    #[error("initialisation THS readback is missing")]
    MissingThsReadback,
    #[error("initialisation readback {field} is missing")]
    MissingMassBalanceReadback { field: &'static str },
    #[error("required initialisation variable L:A32NX_HYD_TRIM_WHEEL_PERCENT does not exist")]
    MissingThsInterface,
    #[error("failed to submit aircraft initialisation targets: {0}")]
    Submit(#[source] SimulatorError),
    #[error("failed to read actual aircraft initialisation state: {0}")]
    Readback(#[source] SimulatorError),
}

/// Runtime lifecycle, path resolution and simulator-clock failures.
#[derive(Debug, Clone, PartialEq, Eq, Error)]
pub enum RuntimeError {
    #[error("cannot start replay while initialisation is not active")]
    InitialisationNotActive,

    #[error("configuration path `{path}` has no parent directory")]
    ConfigPathWithoutParent { path: PathBuf },

    #[error("scenario path `{path}` has no parent directory")]
    ScenarioPathWithoutParent { path: PathBuf },

    #[error("simulation time moved backwards from {started_at:?} to {current:?}")]
    SimulationTimeMovedBackwards {
        started_at: Duration,
        current: Duration,
    },
}

/// Input interpolation failures retain their logical signal.
#[derive(Debug, Clone, PartialEq, Error)]
pub enum InterpolationError {
    #[error("failed to interpolate signal `{signal}`: {source}")]
    InterpolateSignal {
        signal: String,
        #[source]
        source: PlaybackError,
    },
}

/// Cleanup attempts aircraft release, telemetry finalisation and arming reset independently.
#[derive(Debug, Error)]
pub enum CleanupError {
    #[error(
        "aircraft cleanup failed: {source}; telemetry cleanup failure: {telemetry:?}; arming reset failure: {arming:?}"
    )]
    Aircraft {
        #[source]
        source: SimulatorError,
        telemetry: Option<Box<RecordingError>>,
        arming: Option<SimulatorError>,
    },
    #[error("telemetry cleanup failed: {0}")]
    Telemetry(#[source] RecordingError),
    #[error("arming reset failed: {0}")]
    Arming(#[source] SimulatorError),
    #[error("telemetry cleanup failed: {telemetry}; arming reset also failed: {arming}")]
    TelemetryAndArming {
        #[source]
        telemetry: RecordingError,
        arming: SimulatorError,
    },
}

/// Retains both the primary orchestration failure and any secondary cleanup failures.
#[derive(Debug, Error)]
pub enum TerminationError {
    #[error("{primary:#}; cleanup also failed: {cleanup}")]
    CleanupAfterFailure {
        #[source]
        primary: anyhow::Error,
        cleanup: CleanupError,
    },
}

/// MSFS calculator-code and simulator-variable failures.
#[derive(Debug, Clone, PartialEq, Error)]
pub enum SimulatorError {
    #[error("failed to read simulator time")]
    SimulationTimeUnavailable,

    #[error("invalid simulator time {value}")]
    InvalidSimulationTime { value: f64 },

    #[error("cannot write non-finite value {value} to `{variable}`")]
    NonFiniteWrite { variable: String, value: f64 },

    #[error(
        "unsupported simulator variable `{variable}`; expected a non-empty A:, K: or L: prefix"
    )]
    UnsupportedVariable { variable: String },

    #[error("A: variable `{variable}` requires a non-empty write unit")]
    MissingWriteUnit { variable: String },

    #[error("unit is only valid for A: writes, got `{variable}`")]
    UnexpectedWriteUnit { variable: String },

    #[error("invalid write unit `{unit}` for `{variable}`")]
    InvalidWriteUnit { variable: String, unit: String },

    #[error("failed to build calculator code for `{variable}`: {source}")]
    CalculatorCodeFormatting {
        variable: String,
        #[source]
        source: std::fmt::Error,
    },

    #[error("calculator code failed while writing {value} to `{variable}`")]
    CalculatorCodeWriteFailed { variable: String, value: f64 },

    #[error(
        "unsupported readable simulator variable `{variable}`; expected a non-empty A: or L: prefix"
    )]
    UnsupportedReadVariable { variable: String },

    #[error("A: variable `{variable}` requires a read unit")]
    MissingReadUnit { variable: String },

    #[error("unit is only valid for A: variables, got `{variable}`")]
    UnexpectedReadUnit { variable: String },

    #[error("calculator code failed while reading `{variable}`")]
    CalculatorCodeReadFailed { variable: String },

    #[error("simulator returned non-finite value {value} for `{variable}`")]
    NonFiniteRead { variable: String, value: f64 },
}

/// Structural and numeric validation failures for scenario CSV input.
#[derive(Debug, Error)]
pub enum ScenarioError {
    #[error("failed to {operation} scenario `{path}` for signal `{signal}`: {source}")]
    Csv {
        path: PathBuf,
        signal: String,
        operation: &'static str,
        #[source]
        source: csv::Error,
    },

    #[error("invalid {column} for signal `{signal}` in `{path}`{line_suffix}: {source}", line_suffix = format_line(*line))]
    ParseNumber {
        path: PathBuf,
        signal: String,
        column: &'static str,
        line: Option<u64>,
        #[source]
        source: ParseFloatError,
    },

    #[error("invalid sample for signal `{signal}` in `{path}`{line_suffix}: {source}", line_suffix = format_line(*line))]
    InvalidSample {
        path: PathBuf,
        signal: String,
        line: Option<u64>,
        #[source]
        source: PlaybackError,
    },

    #[error(transparent)]
    Playback(#[from] PlaybackError),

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

    #[error("first timestamp for signal `{signal}` must be 0 seconds, got {time:?}{line_suffix}", line_suffix = format_line(*line))]
    FirstTimestampNotZero {
        signal: String,
        time: Duration,
        line: Option<u64>,
    },

    #[error("timestamp {time:?} for signal `{signal}` must be greater than {previous:?}{line_suffix}", line_suffix = format_line(*line))]
    NonIncreasingTime {
        signal: String,
        previous: Duration,
        time: Duration,
        line: Option<u64>,
    },

    #[error("value {value} for signal `{signal}` is outside [{minimum}, {maximum}]{line_suffix}", line_suffix = format_line(*line))]
    ValueOutsideSourceRange {
        signal: String,
        value: f64,
        minimum: f64,
        maximum: f64,
        line: Option<u64>,
    },

    #[error("signal `{signal}` contains no samples")]
    MissingSamples { signal: String },
}

/// Interpolation, conversion and simulator-write failures for one input frame.
#[derive(Debug, Clone, PartialEq, Error)]
pub enum InjectionError {
    #[error(transparent)]
    Interpolate(#[from] InterpolationError),

    #[error("failed to convert signal `{signal}`: {source}")]
    ConvertSignal {
        signal: String,
        #[source]
        source: PlaybackError,
    },

    #[error("failed to inject signal `{signal}`: {source}")]
    InjectSignal {
        signal: String,
        #[source]
        source: SimulatorError,
    },
}

/// Recording source validation, sampling and frame serialization failures.
#[derive(Debug, Error)]
pub enum TelemetryError {
    #[error("recording signal `{signal}` is not readable: {source}")]
    ValidateRecordingSignal {
        signal: String,
        #[source]
        source: SimulatorError,
    },

    #[error("failed to sample signal `{signal}`: {source}")]
    SampleSignal {
        signal: String,
        #[source]
        source: SimulatorError,
    },

    #[error("failed to record telemetry frame: {0}")]
    RecordFrame(#[from] RecordingError),
}

/// Telemetry file creation, serialization, and finalization failures.
#[derive(Debug, Error)]
pub enum RecordingError {
    #[error("host time is before the Unix epoch")]
    ClockBeforeUnixEpoch,

    #[error("host UTC timestamp is outside the supported year range")]
    TimestampOutOfRange,

    #[error("failed to create telemetry file `{path}`: {source}")]
    CreateFile {
        path: PathBuf,
        #[source]
        source: io::Error,
    },

    #[error("failed to write telemetry file `{path}`: {source}")]
    WriteCsv {
        path: PathBuf,
        #[source]
        source: csv::Error,
    },

    #[error("failed to flush telemetry file `{path}`: {source}")]
    FlushFile {
        path: PathBuf,
        #[source]
        source: io::Error,
    },

    #[error("telemetry frame contains {found} values; expected {expected}")]
    ValueCount { expected: usize, found: usize },

    #[error("telemetry value for `{signal}` must be finite, got {value}")]
    NonFiniteValue { signal: String, value: f64 },
}

/// Invalid samples, interpolation requests, and range conversions.
#[derive(Debug, Clone, Copy, PartialEq, Error)]
pub enum PlaybackError {
    #[error("sample value must be finite, got {value}")]
    NonFiniteValue { value: f64 },

    #[error("segment timestamps must increase, got {start:?} then {end:?}")]
    NonIncreasingSegment { start: Duration, end: Duration },

    #[error("time {time:?} is outside interpolation segment [{start:?}, {end:?}]")]
    TimeOutsideSegment {
        time: Duration,
        start: Duration,
        end: Duration,
    },

    #[error("invalid {name} range: {reason}")]
    InvalidRange {
        name: &'static str,
        reason: &'static str,
    },

    #[error("value {value} is outside source range [{minimum}, {maximum}]")]
    ValueOutsideSourceRange {
        value: f64,
        minimum: f64,
        maximum: f64,
    },

    #[error("floating-point arithmetic overflowed")]
    ArithmeticOverflow,
}

/// Formats an optional CSV line context suffix for parse failures.
fn format_line(line: Option<u64>) -> String {
    line.map_or_else(String::new, |line| format!(" at CSV line {line}"))
}
