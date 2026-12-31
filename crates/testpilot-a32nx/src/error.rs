//! Invalid aircraft commands, observations and setup failures.
use std::time::Duration;
use testpilot_config::MassBalance;
use testpilot_core::AdapterError;
use thiserror::Error;

/// Initialisation submission, readback, readiness and deadline failures.
#[derive(Debug, Error)]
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
        "cannot convert CAS {cas} kt to finite TAS at {pressure} hPa and {temperature} degrees Celsius"
    )]
    InvalidTrueAirspeed {
        cas: f64,
        pressure: f64,
        temperature: f64,
    },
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
        "initialisation speed {target} kt exceeds the A32NX gear-extended limit of {maximum} kt"
    )]
    GearExtendedSpeedLimit { target: f64, maximum: f64 },
    #[error("cannot represent initialisation readiness budget {seconds} simulator seconds")]
    InvalidInitialisationDuration { seconds: f64 },
    #[error("invalid flap lever detent {detent}: must be between 0 and 4 inclusive")]
    InvalidFlapsTarget { detent: u8 },
    #[error("required initialisation readback variable {variable} does not exist")]
    MissingInterface { variable: &'static str },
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
        targets: MassBalance,
        reason: &'static str,
    },
    #[error(
        "A32NX loading targets {targets:?} are unreachable within passenger, cargo and baggage constraints"
    )]
    UnreachableLoading { targets: MassBalance },
    #[error(
        "aircraft initialisation timed out after {seconds} simulator seconds; pending parameters at the last check: {pending:?}{details}", seconds = .timeout.as_secs_f64()
    )]
    Timeout {
        timeout: Duration,
        targets: Box<testpilot_config::InitialisationConfig>,
        pending: Vec<&'static str>,
        details: String,
    },
    #[error("initialisation simulator time moved backwards from {previous:?} to {current:?}")]
    ClockMovedBackwards {
        previous: Duration,
        current: Duration,
    },
    #[error("failed to submit aircraft initialisation targets: {0}")]
    Submit(#[source] AdapterError),
    #[error("failed to read actual aircraft initialisation state: {0}")]
    Readback(#[source] AdapterError),
}
