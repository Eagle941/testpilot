//! Parsing and validation for version 1 of the TOML format.

use std::collections::{BTreeMap, HashSet};
use std::fs;
use std::path::{Path, PathBuf};
use std::time::Duration;

use serde::Deserialize;

use crate::{ConfigError, InputError};

/// Configuration and scenario format version supported by this crate.
const FORMAT_VERSION: u32 = 1;

/// Requested landing gear lever state.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Deserialize)]
#[serde(deny_unknown_fields)]
#[serde(rename_all = "lowercase")]
pub enum LandingGear {
    /// Retract the landing gear.
    Up,
    /// Extend the landing gear.
    Down,
}

/// Complete loading demand, in kg and percent MAC.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MassBalance {
    pub zfw: f64,
    pub gw: f64,
    pub gwcg: f64,
}

/// Height in feet relative to the selected datum.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Altitude {
    Pressure(f64),
    Geometric(f64),
}

/// Longitudinal control mode and its requested value.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Longitudinal {
    Pitch(f64),
    VerticalSpeed(f64),
}

/// Optional, mutually consistent initial conditions.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct InitialisationConfig {
    pub mass_balance: Option<MassBalance>,
    pub ths: Option<f64>,
    pub flaps: Option<u8>,
    pub landing_gear: Option<LandingGear>,
    pub altitude: Option<Altitude>,
    pub calibrated_airspeed: Option<f64>,
    pub longitudinal: Option<Longitudinal>,
    pub roll: Option<f64>,
}

/// Flat v1 file representation before grouping related fields.
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct RawInitialisation {
    /// Optional zero-fuel weight in kilograms; required with gw and gwcg.
    zfw: Option<f64>,
    /// Optional gross weight in kilograms; required with zfw and gwcg.
    gw: Option<f64>,
    /// Optional gross-weight centre of gravity in percent MAC; required with zfw and gw.
    gwcg: Option<f64>,
    /// Optional trimmable horizontal stabilizer demand in degrees.
    ths: Option<f64>,
    /// Optional flap lever detent.
    flaps: Option<u8>,
    /// Optional landing gear lever demand.
    landing_gear: Option<LandingGear>,
    /// Optional strictly positive pressure altitude in feet.
    pressure_altitude: Option<f64>,
    /// Optional strictly positive height above ground in feet, exclusive with pressure_altitude.
    geometric_height: Option<f64>,
    /// Optional strictly positive calibrated airspeed in knots.
    calibrated_airspeed: Option<f64>,
    /// Optional vertical speed in ft/min, positive climb, exclusive with pitch.
    vertical_speed: Option<f64>,
    /// Optional pitch attitude in degrees, positive nose up, exclusive with vertical_speed.
    pitch: Option<f64>,
    /// Optional roll in degrees, positive right wing down.
    roll: Option<f64>,
}

impl TryFrom<RawInitialisation> for InitialisationConfig {
    type Error = ConfigError;

    fn try_from(raw: RawInitialisation) -> Result<Self, ConfigError> {
        use ConfigError::InvalidInitialisation as Invalid;
        for (field, value) in [
            ("zfw", raw.zfw),
            ("gw", raw.gw),
            ("gwcg", raw.gwcg),
            ("pressure_altitude", raw.pressure_altitude),
            ("geometric_height", raw.geometric_height),
            ("calibrated_airspeed", raw.calibrated_airspeed),
            ("ths", raw.ths),
            ("pitch", raw.pitch),
            ("vertical_speed", raw.vertical_speed),
            ("roll", raw.roll),
        ] {
            if value.is_some_and(|v| !v.is_finite()) {
                return Err(Invalid {
                    field,
                    reason: "must be finite",
                });
            }
        }
        for (field, value) in [
            ("zfw", raw.zfw),
            ("gw", raw.gw),
            ("pressure_altitude", raw.pressure_altitude),
            ("geometric_height", raw.geometric_height),
            ("calibrated_airspeed", raw.calibrated_airspeed),
        ] {
            if value.is_some_and(|v| v <= 0.0) {
                return Err(Invalid {
                    field,
                    reason: "must be positive",
                });
            }
        }
        let mass_balance = match (raw.zfw, raw.gw, raw.gwcg) {
            (None, None, None) => None,
            (Some(zfw), Some(gw), Some(gwcg)) => {
                if gw < zfw {
                    return Err(Invalid {
                        field: "gw",
                        reason: "must be at least zfw",
                    });
                }
                Some(MassBalance { zfw, gw, gwcg })
            }
            _ => return Err(ConfigError::IncompleteInitialisationMassBalance),
        };
        let altitude = match (raw.pressure_altitude, raw.geometric_height) {
            (None, None) => None,
            (Some(h), None) => Some(Altitude::Pressure(h)),
            (None, Some(h)) => Some(Altitude::Geometric(h)),
            _ => return Err(ConfigError::ConflictingInitialisationAltitudeTargets),
        };
        let longitudinal = match (raw.pitch, raw.vertical_speed) {
            (None, None) => None,
            (Some(p), None) => Some(Longitudinal::Pitch(p)),
            (None, Some(v)) => Some(Longitudinal::VerticalSpeed(v)),
            _ => return Err(ConfigError::ConflictingInitialisationLongitudinalTargets),
        };
        Ok(Self {
            mass_balance,
            altitude,
            longitudinal,
            roll: raw.roll,
            ths: raw.ths,
            flaps: raw.flaps,
            landing_gear: raw.landing_gear,
            calibrated_airspeed: raw.calibrated_airspeed,
        })
    }
}

/// Validated replay configuration in deterministic processing order.
#[derive(Debug, Clone, PartialEq)]
pub struct Config {
    /// Optional aircraft setup targets before playback.
    pub initialisation: Option<InitialisationConfig>,
    /// Scenario CSV path exactly as specified by `input_file`.
    pub input_file: PathBuf,
    /// Injection definitions ordered by their numeric `inject.N` indexes.
    pub inject: Vec<InjectionConfig>,
    /// Recording definitions ordered by their numeric `record.N` indexes; may be empty.
    pub record: Vec<RecordingConfig>,
}

impl Config {
    /// Parse v1 settings and establish deterministic column order.
    fn parse(contents: &str) -> Result<Self, ConfigError> {
        let raw: RawReplayConfig = toml::from_str(contents)?;
        if raw.format_version != FORMAT_VERSION {
            return Err(ConfigError::UnsupportedFormatVersion {
                found: raw.format_version,
                expected: FORMAT_VERSION,
            });
        }
        let mut signals = HashSet::new();
        let inject = Self::ordered_entries("inject", raw.inject)?
            .into_iter()
            .map(|(i, input)| input.validate(i, &mut signals))
            .collect::<Result<Vec<_>, _>>()?;
        let mut wind_signals = [None; WIND_AXES.len()];
        for input in &inject {
            if let Some(axis) = input.wind_axis()
                && let Some(first) = wind_signals[axis].replace(input.name.as_str())
            {
                return Err(ConfigError::DuplicateWind {
                    variable: input.variable.clone(),
                    first: first.to_owned(),
                    second: input.name.clone(),
                });
            }
        }
        let mut outputs = HashSet::new();
        let record = Self::ordered_entries("record", raw.record)?
            .into_iter()
            .map(|(i, output)| output.validate(i, &mut outputs))
            .collect::<Result<Vec<_>, _>>()?;
        for output in &record {
            if signals.contains(&output.name) {
                return Err(ConfigError::DuplicateSignalAcrossSections {
                    name: output.name.clone(),
                });
            }
        }
        let initialisation = raw
            .initialisation
            .map(InitialisationConfig::try_from)
            .transpose()?
            .filter(|settings| settings != &InitialisationConfig::default());
        Ok(Self {
            initialisation,
            input_file: raw.input_file.into(),
            inject,
            record,
        })
    }

    /// Reads and parses a replay configuration file.
    pub(crate) fn read(path: impl AsRef<Path>) -> Result<Config, InputError> {
        let path = path.as_ref();
        let contents = fs::read_to_string(path).map_err(|source| InputError::Read {
            path: path.to_path_buf(),
            source,
        })?;
        Self::parse(&contents).map_err(|source| InputError::Parse {
            path: path.to_path_buf(),
            source: Box::new(source),
        })
    }

    /// Converts an indexed TOML section into deterministic numeric order.
    ///
    /// Section keys must be canonical non-negative integers and must form a
    /// contiguous sequence starting at zero. This keeps processing order stable
    /// and rejects missing or malformed `inject.N`/`record.N` entries.
    fn ordered_entries<T>(
        section: &'static str,
        entries: BTreeMap<String, T>,
    ) -> Result<Vec<(usize, T)>, ConfigError> {
        if section == "inject" && entries.is_empty() {
            return Err(ConfigError::EmptySection { section });
        }

        let mut indexed = Vec::with_capacity(entries.len());
        for (key, value) in entries {
            let Ok(index) = key.parse::<usize>() else {
                return Err(ConfigError::InvalidIndex {
                    section,
                    index: key,
                });
            };
            if index.to_string() != key {
                return Err(ConfigError::InvalidIndex {
                    section,
                    index: key,
                });
            }
            indexed.push((index, value));
        }
        indexed.sort_unstable_by_key(|(index, _)| *index);

        let required_length = indexed
            .last()
            .map_or(0, |(index, _)| index.saturating_add(1));
        if indexed.len() != required_length {
            return Err(ConfigError::NonContiguousIndex {
                section,
                expected: indexed.len(),
                found: required_length,
            });
        }

        Ok(indexed)
    }
}

/// Wind components in scenario north/east/down order.
pub const WIND_AXES: [&str; 3] = ["WIND:X", "WIND:Y", "WIND:Z"];

/// Identifier components and units allow spaces but exclude expression delimiters.
pub fn valid_variable_component(value: &str) -> bool {
    !value.trim().is_empty() && !value.contains(['\0', '(', ')', ',', '\r', '\n'])
}

/// Signal names must survive CSV header trimming unchanged.
fn validate_signal(
    section: &'static str,
    index: usize,
    signal: &str,
    variable: &str,
) -> Result<(), ConfigError> {
    if signal.trim() != signal {
        return Err(ConfigError::PaddedSignalName { section, index });
    }
    let valid = match (section, variable.split_once(':')) {
        ("inject", Some(("K" | "L", name))) | ("record", Some(("A" | "L", name))) => {
            valid_variable_component(name)
        }
        ("inject", Some(("WIND", _))) => WIND_AXES.contains(&variable),
        _ => false,
    };
    if !valid {
        return Err(ConfigError::InvalidVariable {
            section,
            index,
            signal: signal.to_owned(),
            variable: variable.to_owned(),
        });
    }
    Ok(())
}

/// Validated configuration for one continuous scenario input.
#[derive(Debug, Clone, PartialEq)]
pub struct InjectionConfig {
    /// Logical input signal name from the configuration.
    pub name: String,
    /// Prefixed simulator destination, such as `K:AXIS_ELEVATOR_SET`.
    pub variable: String,
    /// Omitted when CSV values are already in simulator units.
    pub ranges: Option<InjectionRanges>,
}

impl InjectionConfig {
    /// Index in the north/east/down wind vector, absent for ordinary simulator writes.
    pub fn wind_axis(&self) -> Option<usize> {
        WIND_AXES.iter().position(|&name| name == self.variable)
    }
}

/// Paired endpoints for validating and scaling an input.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct InjectionRanges {
    /// Inclusive, strictly increasing source range with a finite width.
    pub source: [f32; 2],
    /// Finite, strictly increasing endpoints in simulator units.
    pub simulator: [f32; 2],
}

/// Flat TOML fields before checking that both ranges are supplied together.
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct RawInjection {
    /// Logical input signal name.
    name: String,
    /// Simulator destination identifier.
    variable: String,
    /// Optional limits in CSV units.
    #[serde(default, deserialize_with = "deserialize_range")]
    source_range: Option<[f32; 2]>,
    /// Corresponding limits in simulator units.
    #[serde(default, deserialize_with = "deserialize_range")]
    simulator_range: Option<[f32; 2]>,
}

/// TOML can leave extra elements unread when deserializing directly into an array.
fn deserialize_range<'de, D: serde::Deserializer<'de>>(
    deserializer: D,
) -> Result<Option<[f32; 2]>, D::Error> {
    let endpoints = Vec::<f32>::deserialize(deserializer)?;
    let len = endpoints.len();
    endpoints
        .try_into()
        .map(Some)
        .map_err(|_| serde::de::Error::invalid_length(len, &"exactly two range endpoints"))
}

impl RawInjection {
    /// Validate the file fields once before building the runtime definition.
    fn validate(
        self,
        index: usize,
        signals: &mut HashSet<String>,
    ) -> Result<InjectionConfig, ConfigError> {
        if self.name.is_empty() {
            return Err(ConfigError::EmptyInjectionName { index });
        }
        validate_signal("inject", index, &self.name, &self.variable)?;
        if !signals.insert(self.name.clone()) {
            return Err(ConfigError::DuplicateInjectionSignal {
                index,
                name: self.name,
            });
        }

        let ranges = match (self.source_range, self.simulator_range) {
            (None, None) => None,
            (Some(source), Some(simulator)) => {
                Some(InjectionRanges::new(index, source, simulator)?)
            }
            (Some(_), None) => {
                return Err(ConfigError::InvalidInjectionRange {
                    index,
                    field: "simulator_range",
                    reason: "required when source_range is supplied",
                });
            }
            (None, Some(_)) => {
                return Err(ConfigError::InvalidInjectionRange {
                    index,
                    field: "source_range",
                    reason: "required when simulator_range is supplied",
                });
            }
        };
        Ok(InjectionConfig {
            name: self.name,
            variable: self.variable,
            ranges,
        })
    }
}

impl InjectionRanges {
    /// Only the source width is used as a divisor during scaling.
    fn new(index: usize, source: [f32; 2], simulator: [f32; 2]) -> Result<Self, ConfigError> {
        Self::validate_increasing_range(index, "source_range", source)?;
        let [low, high] = source;
        if !(high - low).is_finite() {
            return Err(ConfigError::InvalidInjectionRange {
                index,
                field: "source_range",
                reason: "range width must be finite",
            });
        }
        Self::validate_increasing_range(index, "simulator_range", simulator)?;

        Ok(Self { source, simulator })
    }

    /// Validates that a configured range has finite, strictly increasing endpoints.
    ///
    /// The field name and injection index are retained in any returned error so
    /// invalid source and simulator ranges can be distinguished.
    fn validate_increasing_range(
        index: usize,
        field: &'static str,
        range: [f32; 2],
    ) -> Result<(), ConfigError> {
        if !range.iter().all(|endpoint| endpoint.is_finite()) {
            return Err(ConfigError::InvalidInjectionRange {
                index,
                field,
                reason: "both endpoints must be finite",
            });
        }
        if range[0] >= range[1] {
            return Err(ConfigError::InvalidInjectionRange {
                index,
                field,
                reason: "lower endpoint must be less than upper endpoint",
            });
        }
        Ok(())
    }
}

/// Validated recording definition in configuration order.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct RecordingConfig {
    /// Logical telemetry column name from the configuration.
    pub name: String,
    /// Prefixed simulator source, such as `A:PLANE PITCH DEGREES`.
    pub variable: String,
    /// MSFS read unit required for `A:` variables and absent for other prefixes.
    pub unit: Option<String>,
    /// Minimum interval between samples, or every playback frame when absent.
    pub sampling_period: Option<Duration>,
}

/// File representation before converting the optional frequency to a period.
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct RawRecording {
    /// Logical CSV column name.
    name: String,
    /// Simulator source identifier.
    variable: String,
    /// Source unit if required.
    unit: Option<String>,
    /// Maximum sampling frequency in Hz.
    max_sampling_rate: Option<f64>,
}

impl RawRecording {
    /// Validate the file fields once before building the runtime definition.
    fn validate(
        self,
        index: usize,
        signals: &mut HashSet<String>,
    ) -> Result<RecordingConfig, ConfigError> {
        if self.name.is_empty() {
            return Err(ConfigError::EmptyRecordingName { index });
        }
        validate_signal("record", index, &self.name, &self.variable)?;
        if !signals.insert(self.name.clone()) {
            return Err(ConfigError::DuplicateRecordingSignal {
                index,
                name: self.name,
            });
        }
        if self.variable.starts_with("A:") {
            match self.unit.as_deref() {
                None => return Err(ConfigError::MissingRecordingUnit { index }),
                Some(unit) if unit.trim().is_empty() => {
                    return Err(ConfigError::EmptyRecordingUnit { index });
                }
                Some(unit) if !valid_variable_component(unit) => {
                    return Err(ConfigError::InvalidRecordingUnit {
                        index,
                        unit: unit.to_owned(),
                    });
                }
                Some(_) => {}
            }
        } else if self.unit.is_some() {
            return Err(ConfigError::UnexpectedRecordingUnit {
                index,
                variable: self.variable,
            });
        }
        let sampling_period = self
            .max_sampling_rate
            .map(|rate| Self::sampling_period(index, rate))
            .transpose()?;
        Ok(RecordingConfig {
            name: self.name,
            variable: self.variable,
            unit: self.unit,
            sampling_period,
        })
    }

    /// A rate can be positive and still underflow or overflow a Duration.
    fn sampling_period(index: usize, rate: f64) -> Result<Duration, ConfigError> {
        let invalid = |reason| ConfigError::InvalidRecordingSamplingRate {
            index,
            value: rate,
            reason,
        };
        if !rate.is_finite() || rate <= 0.0 {
            return Err(invalid("must be finite and positive"));
        }
        Duration::try_from_secs_f64(rate.recip())
            .ok()
            .filter(|period| !period.is_zero())
            .ok_or_else(|| invalid("must yield a representable positive sampling interval"))
    }
}

/// Internal raw configuration as deserialized from TOML.
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct RawReplayConfig {
    /// Optional aircraft initialisation targets.
    initialisation: Option<RawInitialisation>,
    /// Declared format version.
    format_version: u32,
    /// Raw input filename provided in config.
    input_file: String,
    #[serde(default)]
    /// Raw injection map section.
    inject: BTreeMap<String, RawInjection>,
    #[serde(default)]
    /// Raw recording map section.
    record: BTreeMap<String, RawRecording>,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn vertical_speed_accepts_level_climb_and_descent_and_rejects_nonfinite_values() {
        let parse = |value: &str| {
            Config::parse(&format!(
                "{VALID_CONFIG}\n[initialisation]\nvertical_speed = {value}\n"
            ))
        };
        for value in [-1500.0, 0.0, 1200.0] {
            let targets = parse(&value.to_string()).unwrap().initialisation.unwrap();
            assert_eq!(
                targets.longitudinal,
                Some(Longitudinal::VerticalSpeed(value))
            );
        }
        for value in ["nan", "inf", "-inf"] {
            assert!(matches!(
                parse(value),
                Err(ConfigError::InvalidInitialisation {
                    field: "vertical_speed",
                    ..
                })
            ));
        }
        for value in ["'1000'", "true", "[]"] {
            assert!(parse(value).is_err());
        }
        let targets = Config::parse(&format!(
            "{VALID_CONFIG}\n[initialisation]\ncalibrated_airspeed = 250\n"
        ))
        .unwrap()
        .initialisation
        .unwrap();
        assert!(!matches!(
            targets.longitudinal,
            Some(Longitudinal::VerticalSpeed(_))
        ));
    }

    #[test]
    fn roll_is_an_optional_signed_degree_target() {
        let parse =
            |body: &str| Config::parse(&format!("{VALID_CONFIG}\n[initialisation]\n{body}\n"));
        for value in [-180.0, -3.5, 0.0, 3.5, 180.0] {
            let targets = parse(&format!("roll = {value}"))
                .unwrap()
                .initialisation
                .unwrap();
            assert_eq!(targets.roll, Some(value));
        }
        for value in ["nan", "inf", "-inf"] {
            assert!(matches!(
                parse(&format!("roll = {value}")),
                Err(ConfigError::InvalidInitialisation { field: "roll", .. })
            ));
        }
        for value in ["'3'", "true", "[]"] {
            assert!(parse(&format!("roll = {value}")).is_err());
        }
        let targets = parse("pressure_altitude = 10000\nroll = -15")
            .unwrap()
            .initialisation
            .unwrap();
        assert_eq!(targets.roll, Some(-15.0));
        assert_eq!(
            parse("pressure_altitude = 10000")
                .unwrap()
                .initialisation
                .unwrap()
                .roll,
            None
        );
    }

    #[test]
    fn pitch_is_a_signed_alternative_to_vertical_speed() {
        let parse =
            |body: &str| Config::parse(&format!("{VALID_CONFIG}\n[initialisation]\n{body}\n"));
        for pitch in [-90.0, -2.0, 0.0, 2.1, 90.0] {
            let targets = parse(&format!("pitch = {pitch}"))
                .unwrap()
                .initialisation
                .unwrap();
            assert_eq!(targets.longitudinal, Some(Longitudinal::Pitch(pitch)));
            assert!(!matches!(
                targets.longitudinal,
                Some(Longitudinal::VerticalSpeed(_))
            ));
        }
        assert!(parse("geometric_height = 505\ncalibrated_airspeed = 133\npitch = 2.1").is_ok());
        assert!(matches!(
            parse("pitch = 2.1\nvertical_speed = -656"),
            Err(ConfigError::ConflictingInitialisationLongitudinalTargets)
        ));
        for pitch in ["nan", "inf", "-inf"] {
            assert!(matches!(
                parse(&format!("pitch = {pitch}")),
                Err(ConfigError::InvalidInitialisation { field: "pitch", .. })
            ));
        }
    }

    #[test]
    fn pitch_setup_rejects_a_manual_altitude_offset() {
        let config = format!(
            "{VALID_CONFIG}\n[initialisation]\npitch = 0.2\ngeometric_height = 505\npitch_altitude_offset = 650"
        );
        assert!(matches!(Config::parse(&config), Err(ConfigError::Toml(_))));
    }

    #[test]
    fn geometric_height_is_an_alternative_altitude_target() {
        let parse =
            |body: &str| Config::parse(&format!("{VALID_CONFIG}\n[initialisation]\n{body}\n"));
        let targets = parse("geometric_height = 10000")
            .unwrap()
            .initialisation
            .unwrap();
        assert_eq!(targets.altitude, Some(Altitude::Geometric(10000.0)));

        assert!(parse("geometric_height = 10000.0\ncalibrated_airspeed = 250").is_ok());
        assert!(matches!(
            parse("pressure_altitude = 10000\ngeometric_height = 10000"),
            Err(ConfigError::ConflictingInitialisationAltitudeTargets)
        ));
        for value in ["0", "-1", "nan", "inf", "-inf"] {
            assert!(matches!(
                parse(&format!("geometric_height = {value}")),
                Err(ConfigError::InvalidInitialisation {
                    field: "geometric_height",
                    ..
                })
            ));
        }
    }

    #[test]
    fn flight_conditions_are_independent_positive_finite_targets() {
        let parse =
            |body: &str| Config::parse(&format!("{VALID_CONFIG}\n[initialisation]\n{body}\n"));
        for (field, other) in [
            ("pressure_altitude", "calibrated_airspeed"),
            ("calibrated_airspeed", "pressure_altitude"),
        ] {
            for value in ["1", "0.001", "10000.0", "1e100"] {
                let targets = parse(&format!("{field} = {value}"))
                    .unwrap()
                    .initialisation
                    .unwrap();

                assert!(targets.mass_balance.is_none());
                assert_ne!(
                    targets.altitude.is_some(),
                    targets.calibrated_airspeed.is_some()
                );
                assert!(parse(&format!("{field} = {value}\n{other} = 250.0\nths = 1.0")).is_ok());
            }
            for value in ["0", "-0.0", "-1", "nan", "inf", "-inf"] {
                assert!(matches!(
                    parse(&format!("{field} = {value}")),
                    Err(ConfigError::InvalidInitialisation { field: actual, .. }) if actual == field
                ));
            }
            for value in ["'250'", "true", "[]"] {
                assert!(parse(&format!("{field} = {value}")).is_err());
            }
        }
        assert_eq!(parse("").unwrap().initialisation, None);
        assert!(matches!(
            parse("pressure_altitude_ft = 10000"),
            Err(ConfigError::Toml(_))
        ));
    }

    #[test]
    fn lever_targets_are_independently_optional_and_strictly_typed() {
        let parse =
            |body: &str| Config::parse(&format!("{VALID_CONFIG}\n[initialisation]\n{body}\n"));
        for detent in 0..=4 {
            let targets = parse(&format!("flaps = {detent}"))
                .unwrap()
                .initialisation
                .unwrap();
            assert_eq!(targets.flaps, Some(detent));

            assert_eq!(targets.landing_gear, None);
        }
        for (name, gear) in [("up", LandingGear::Up), ("down", LandingGear::Down)] {
            let targets = parse(&format!("landing_gear = '{name}'"))
                .unwrap()
                .initialisation
                .unwrap();
            assert_eq!(targets.landing_gear, Some(gear));
            assert_eq!(targets.flaps, None);
        }
        let targets = parse("flaps = 4\nlanding_gear = 'down'\nths = 1.0")
            .unwrap()
            .initialisation
            .unwrap();
        assert_eq!(targets.flaps, Some(4));
        assert_eq!(targets.landing_gear, Some(LandingGear::Down));
        assert_eq!(targets.ths, Some(1.0));
        assert!(targets.mass_balance.is_none());
        for value in ["-1", "256", "1.0", "1.5", "nan", "inf", "true", "'2'", "[]"] {
            assert!(
                parse(&format!("flaps = {value}")).is_err(),
                "accepted flaps={value}"
            );
        }
        for value in [
            "'UP'",
            "'Down'",
            "'extended'",
            "''",
            "0",
            "1.0",
            "true",
            "[]",
        ] {
            assert!(
                parse(&format!("landing_gear = {value}")).is_err(),
                "accepted gear={value}"
            );
        }

        assert!(matches!(
            parse("flaps_lever = 1"),
            Err(ConfigError::Toml(_))
        ));
    }

    #[test]
    fn validates_optional_ths_degrees() {
        let parse = |value: &str| {
            Config::parse(&format!(
                "{VALID_CONFIG}\n[initialisation]\nzfw = 60000\ngw = 65000\ngwcg = 25\nths = {value}\n"
            ))
        };
        for value in [-4.0, 0.0, 4.75, 13.5] {
            assert_eq!(
                parse(&value.to_string())
                    .unwrap()
                    .initialisation
                    .unwrap()
                    .ths,
                Some(value)
            );
        }
        for value in ["nan", "inf", "-inf"] {
            assert!(matches!(
                parse(value),
                Err(ConfigError::InvalidInitialisation { field: "ths", .. })
            ));
        }
        for value in ["'1'", "true", "[]", "1\nths = 2"] {
            assert!(parse(value).is_err());
        }
        assert!(matches!(parse("1\nTHS = 2"), Err(ConfigError::Toml(_))));
    }

    #[test]
    fn initialisation_is_optional_and_requires_complete_finite_targets() {
        assert_eq!(Config::parse(VALID_CONFIG).unwrap().initialisation, None);
        let parse =
            |body: &str| Config::parse(&format!("{VALID_CONFIG}\n[initialisation]\n{body}\n"));
        assert_eq!(
            parse("zfw = 60000\ngw = 65000.0\ngwcg = 25.0")
                .unwrap()
                .initialisation,
            Some(InitialisationConfig {
                mass_balance: Some(MassBalance {
                    zfw: 60000.0,
                    gw: 65000.0,
                    gwcg: 25.0
                }),
                ..Default::default()
            })
        );
        assert!(parse("zfw = 60000\ngw = 60000\ngwcg = 25").is_ok());
        assert_eq!(parse("").unwrap().initialisation, None);
        for body in [
            "zfw = 60000",
            "zfw = 60000\ngw = 65000",
            "gw = 65000\ngwcg = 25",
            "zfw = 60000\ngwcg = 25",
            "zfw = '60000'\ngw = 65000\ngwcg = 25",
            "zfw = 60000\ngw = 65000\ngwcg = 25\nextra = 1",
            "zfw = 60000\nzfw = 60000\ngw = 65000\ngwcg = 25",
        ] {
            assert!(parse(body).is_err(), "accepted {body}");
        }
        for field in ["zfw", "gw", "gwcg"] {
            for invalid in ["nan", "inf", "-inf"] {
                let body = [("zfw", "60000"), ("gw", "65000"), ("gwcg", "25")]
                    .map(|(name, value)| {
                        format!("{name} = {}", if name == field { invalid } else { value })
                    })
                    .join("\n");
                assert!(
                    matches!(parse(&body), Err(ConfigError::InvalidInitialisation { field: actual, .. }) if actual == field)
                );
            }
        }
        for body in [
            "zfw = 0\ngw = 65000\ngwcg = 25",
            "zfw = -1\ngw = 65000\ngwcg = 25",
            "zfw = 60000\ngw = 0\ngwcg = 25",
            "zfw = 60000\ngw = -1\ngwcg = 25",
            "zfw = 60000\ngw = 59999\ngwcg = 25",
        ] {
            assert!(matches!(
                parse(body),
                Err(ConfigError::InvalidInitialisation { .. })
            ));
        }
        assert!(matches!(
            parse("zfw = 60000\ngw = 65000\ngwcg = 25\ntimeout = 30"),
            Err(ConfigError::Toml(_))
        ));
        assert!(Config::parse(&format!("initialisation = 1\n{VALID_CONFIG}")).is_err());
    }

    #[test]
    fn initialisation_mass_group_is_all_or_none_independently_of_ths() {
        for include_ths in [false, true] {
            for mask in 0..8 {
                let mut body = String::new();
                for (index, (name, value)) in [("zfw", 60000), ("gw", 65000), ("gwcg", 25)]
                    .into_iter()
                    .enumerate()
                {
                    if mask & (1 << index) != 0 {
                        body.push_str(&format!("{name} = {value}\n"));
                    }
                }
                if include_ths {
                    body.push_str("ths = 1.0\n");
                }
                let parsed = Config::parse(&format!("{VALID_CONFIG}\n[initialisation]\n{body}"));
                if mask != 0 && mask != 7 {
                    assert!(
                        matches!(
                            parsed,
                            Err(ConfigError::IncompleteInitialisationMassBalance)
                        ),
                        "accepted {body}"
                    );
                } else {
                    let targets = parsed.unwrap().initialisation;
                    assert_eq!(targets.is_some(), mask == 7 || include_ths);
                    if let Some(targets) = targets {
                        assert_eq!(targets.mass_balance.is_some(), mask == 7);
                        assert_eq!(targets.ths, include_ths.then_some(1.0));
                    }
                }
            }
        }
        for invalid in ["nan", "inf"] {
            assert!(matches!(
                Config::parse(&format!(
                    "{VALID_CONFIG}\n[initialisation]\nths = {invalid}"
                )),
                Err(ConfigError::InvalidInitialisation { field: "ths", .. })
            ));
        }
    }

    const VALID_CONFIG: &str = r#"
format_version = 1
input_file = "scenario.csv"

[inject.0]
name = "sidestick_pitch_position"
variable = "K:AXIS_ELEVATOR_SET"
source_range = [-100.0, 100.0]
simulator_range = [-1.0, 1.0]

[inject.1]
name = "sidestick_roll_position"
variable = "K:AXIS_AILERONS_SET"
source_range = [-100.0, 100.0]
simulator_range = [-1.0, 1.0]

[record.0]
name = "pitch"
variable = "A:PLANE PITCH DEGREES"
unit = "radians"

[record.1]
name = "roll"
variable = "A:PLANE BANK DEGREES"
unit = "radians"

[record.2]
name = "elevator_position"
variable = "A:ELEVATOR POSITION"
unit = "position"

[record.3]
name = "aileron_position"
variable = "A:AILERON POSITION"
unit = "position"
"#;

    fn assert_error(config: &str, assertion: impl FnOnce(&ConfigError)) {
        match Config::parse(config) {
            Ok(parsed) => panic!("configuration unexpectedly parsed: {parsed:?}"),
            Err(error) => assertion(&error),
        }
    }

    #[test]
    fn parses_default_configuration_file() {
        match Config::parse(include_str!("../../../example/replayer_config.toml")) {
            Ok(config) => {
                assert_eq!(config.inject.len(), 5);
                assert!(
                    config.inject[..2]
                        .iter()
                        .all(|input| input.ranges.is_some())
                );
                for (input, axis) in config.inject[2..].iter().zip(WIND_AXES) {
                    assert_eq!(input.variable, axis);
                    assert_eq!(input.ranges, None);
                }
                assert_eq!(config.record.len(), 4);
            }
            Err(error) => panic!("default configuration should parse: {error}"),
        }
    }

    #[test]
    fn parses_readme_configuration() {
        let config = match Config::parse(VALID_CONFIG) {
            Ok(config) => config,
            Err(error) => panic!("README configuration should parse: {error}"),
        };

        assert_eq!(config.input_file, PathBuf::from("scenario.csv"));
        assert_eq!(config.inject.len(), 2);
        assert_eq!(config.inject[0].name, "sidestick_pitch_position");
        assert_eq!(config.inject[0].variable, "K:AXIS_ELEVATOR_SET");
        assert_eq!(config.inject[1].name, "sidestick_roll_position");
        assert_eq!(config.inject[1].variable, "K:AXIS_AILERONS_SET");
        assert_eq!(config.record.len(), 4);
        assert_eq!(config.record[0].name, "pitch");
        assert_eq!(config.record[0].variable, "A:PLANE PITCH DEGREES");
        assert_eq!(config.record[0].unit.as_deref(), Some("radians"));
        assert_eq!(config.record[3].name, "aileron_position");
        assert_eq!(config.record[3].variable, "A:AILERON POSITION");
        assert_eq!(config.record[3].unit.as_deref(), Some("position"));
    }

    #[test]
    fn accepts_omitted_and_empty_recordings() {
        let (injections_only, _) = VALID_CONFIG.split_once("[record.0]").unwrap();
        for suffix in ["", "[record]\n"] {
            let config = Config::parse(&format!("{injections_only}{suffix}")).unwrap();
            assert_eq!(config.inject.len(), 2);
            assert!(config.record.is_empty());
        }
    }

    #[test]
    fn rejects_omitted_and_empty_injections() {
        for suffix in ["", "[inject]\n"] {
            let contents = format!("format_version = 1\ninput_file = \"scenario.csv\"\n{suffix}");
            assert_error(&contents, |error| {
                assert!(matches!(
                    error,
                    ConfigError::EmptySection { section: "inject" }
                ));
            });
        }
    }

    #[test]
    fn reads_configuration_file() {
        let path =
            std::env::temp_dir().join(format!("replay-valid-config-{}.toml", std::process::id()));
        if let Err(error) = std::fs::write(&path, VALID_CONFIG) {
            panic!("failed to create test configuration: {error}");
        }

        let result = Config::read(&path);
        let _ = std::fs::remove_file(&path);

        match result {
            Ok(config) => assert_eq!(config.inject.len(), 2),
            Err(error) => panic!("configuration file should load: {error}"),
        }
    }

    #[test]
    fn reports_configuration_file_read_error() {
        let path =
            std::env::temp_dir().join(format!("replay-missing-config-{}.toml", std::process::id()));
        let _ = std::fs::remove_file(&path);

        match Config::read(&path) {
            Err(InputError::Read { .. }) => {}
            unexpected => panic!("expected file I/O error, got: {unexpected:?}"),
        }
    }

    #[test]
    fn rejects_unsupported_version() {
        assert_error(
            &VALID_CONFIG.replacen("format_version = 1", "format_version = 2", 1),
            |error| match error {
                ConfigError::UnsupportedFormatVersion { .. } => {}
                _ => panic!("unexpected error: {error:?}"),
            },
        );
    }

    #[test]
    fn accepts_arbitrary_injection_names_and_variables() {
        let arbitrary = VALID_CONFIG
            .replacen("sidestick_pitch_position\"", "custom_input\"", 1)
            .replacen("K:AXIS_ELEVATOR_SET", "L:CUSTOM_INPUT", 1);
        match Config::parse(&arbitrary) {
            Ok(config) => {
                assert_eq!(config.inject[0].name, "custom_input");
                assert_eq!(config.inject[0].variable, "L:CUSTOM_INPUT");
            }
            Err(error) => panic!("arbitrary injection should parse: {error}"),
        }
    }

    #[test]
    fn requires_non_empty_injection_name() {
        assert_error(
            &VALID_CONFIG.replacen("name = \"sidestick_pitch_position\"", "name = \"\"", 1),
            |error| match error {
                ConfigError::EmptyInjectionName { .. } => {}
                _ => panic!("unexpected error: {error:?}"),
            },
        );
    }

    #[test]
    fn rejects_whitespace_only_names_variables_and_units() {
        for field in [
            "sidestick_pitch_position",
            "K:AXIS_ELEVATOR_SET",
            "pitch",
            "A:PLANE PITCH DEGREES",
            "radians",
        ] {
            let config = VALID_CONFIG.replacen(&format!("\"{field}\""), "\"  \"", 1);
            assert!(Config::parse(&config).is_err(), "accepted blank {field}");
        }
    }

    #[test]
    fn signal_names_allow_internal_but_not_surrounding_whitespace() {
        for (section, original) in [("inject", "sidestick_pitch_position"), ("record", "pitch")] {
            let renamed = |name: &str| {
                VALID_CONFIG.replacen(
                    &format!("name = \"{original}\""),
                    &format!("name = \"{name}\""),
                    1,
                )
            };
            for name in [
                " pitch angle",
                "pitch angle ",
                "\tpitch angle",
                "pitch angle\u{a0}",
            ] {
                assert_eq!(
                    Config::parse(&renamed(name)),
                    Err(ConfigError::PaddedSignalName { section, index: 0 })
                );
            }
            assert!(Config::parse(&renamed("pitch angle")).is_ok());
        }
    }

    #[test]
    fn both_sections_require_a_prefix_and_a_nonblank_variable_name() {
        for (section, field) in [
            ("inject", "K:AXIS_ELEVATOR_SET"),
            ("record", "A:PLANE PITCH DEGREES"),
        ] {
            for bad in ["NO_PREFIX", ":NAME", "  :NAME", "L:", "A:   "] {
                let config = VALID_CONFIG.replacen(field, bad, 1);
                assert!(
                    matches!(Config::parse(&config), Err(ConfigError::InvalidVariable {
                    section: actual, index: 0, variable, ..
                }) if actual == section && variable == bad)
                );
            }
        }
    }

    #[test]
    fn rejects_invalid_signal_directions_names_and_units() {
        for (field, bad) in [
            ("K:AXIS_ELEVATOR_SET", "WIND:UNKNOWN"),
            ("K:AXIS_ELEVATOR_SET", "A:PLANE ALTITUDE"),
            ("K:AXIS_ELEVATOR_SET", "K:EVENT)"),
            ("A:PLANE PITCH DEGREES", "K:EVENT"),
            ("A:PLANE PITCH DEGREES", "A:BAD,NAME"),
        ] {
            let text = VALID_CONFIG.replacen(field, bad, 1);
            assert!(matches!(
                Config::parse(&text),
                Err(ConfigError::InvalidVariable { .. })
            ));
        }
        let text = VALID_CONFIG.replacen("radians", "rad)", 1);
        assert!(matches!(
            Config::parse(&text),
            Err(ConfigError::InvalidRecordingUnit { .. })
        ));
    }

    #[test]
    fn requires_injection_variable() {
        assert_error(
            &VALID_CONFIG.replacen("variable = \"K:AXIS_ELEVATOR_SET\"\n", "", 1),
            |error| match error {
                ConfigError::Toml(_) => {}
                _ => panic!("unexpected error: {error:?}"),
            },
        );
    }

    #[test]
    fn accepts_arbitrary_recording_names_and_variables() {
        let arbitrary = VALID_CONFIG
            .replacen("name = \"pitch\"", "name = \"custom_response\"", 1)
            .replacen("A:PLANE PITCH DEGREES", "L:CUSTOM_RESPONSE", 1)
            .replacen("unit = \"radians\"\n", "", 1);
        match Config::parse(&arbitrary) {
            Ok(config) => {
                assert_eq!(config.record[0].name, "custom_response");
                assert_eq!(config.record[0].variable, "L:CUSTOM_RESPONSE");
                assert_eq!(config.record[0].unit, None);
            }
            Err(error) => panic!("arbitrary recording should parse: {error}"),
        }
    }

    #[test]
    fn requires_non_empty_recording_name() {
        assert_error(
            &VALID_CONFIG.replacen("name = \"pitch\"", "name = \"\"", 1),
            |error| match error {
                ConfigError::EmptyRecordingName { .. } => {}
                _ => panic!("unexpected error: {error:?}"),
            },
        );
    }

    #[test]
    fn requires_non_empty_recording_variable() {
        assert_error(
            &VALID_CONFIG.replacen("variable = \"A:PLANE PITCH DEGREES\"\n", "", 1),
            |error| match error {
                ConfigError::Toml(_) => {}
                _ => panic!("unexpected error: {error:?}"),
            },
        );
        assert_error(
            &VALID_CONFIG.replacen("variable = \"A:PLANE PITCH DEGREES\"", "variable = \"\"", 1),
            |error| match error {
                ConfigError::InvalidVariable {
                    section: "record", ..
                } => {}
                _ => panic!("unexpected error: {error:?}"),
            },
        );
    }

    #[test]
    fn validates_recording_units() {
        assert_error(
            &VALID_CONFIG.replacen("unit = \"radians\"\n", "", 1),
            |error| match error {
                ConfigError::MissingRecordingUnit { .. } => {}
                _ => panic!("unexpected error: {error:?}"),
            },
        );
        assert_error(
            &VALID_CONFIG.replacen("unit = \"radians\"", "unit = \"\"", 1),
            |error| match error {
                ConfigError::EmptyRecordingUnit { .. } => {}
                _ => panic!("unexpected error: {error:?}"),
            },
        );
        assert_error(
            &VALID_CONFIG.replacen("A:PLANE PITCH DEGREES", "L:CUSTOM_RESPONSE", 1),
            |error| match error {
                ConfigError::UnexpectedRecordingUnit { .. } => {}
                _ => panic!("unexpected error: {error:?}"),
            },
        );
    }

    #[test]
    fn accepts_optional_recording_sampling_rate() {
        let config = Config::parse(&VALID_CONFIG.replacen(
            "unit = \"radians\"\n",
            "unit = \"radians\"\nmax_sampling_rate = 1.0\n",
            1,
        ))
        .unwrap_or_else(|error| panic!("valid sampling-rate config rejected: {error}"));
        assert_eq!(
            config.record[0].sampling_period,
            Some(Duration::from_secs(1))
        );
        assert_eq!(config.record[1].sampling_period, None);
    }

    #[test]
    fn rejects_invalid_recording_sampling_rate() {
        for value in ["0", "-1", "nan", "inf", "-inf", "1e-300", "1e300"] {
            assert_error(
                &VALID_CONFIG.replacen(
                    "unit = \"radians\"\n",
                    &format!("unit = \"radians\"\nmax_sampling_rate = {value}\n"),
                    1,
                ),
                |error| match error {
                    ConfigError::InvalidRecordingSamplingRate { .. } => {}
                    _ => panic!("unexpected error: {error:?}"),
                },
            );
        }
    }

    #[test]
    fn rejects_non_numeric_and_non_contiguous_indexes() {
        assert_error(
            &VALID_CONFIG.replacen("[inject.0]", "[inject.first]", 1),
            |error| match error {
                ConfigError::InvalidIndex {
                    section: "inject", ..
                } => {}
                _ => panic!("unexpected error: {error:?}"),
            },
        );
        assert_error(
            &VALID_CONFIG.replacen("[record.1]", "[record.4]", 1),
            |error| match error {
                ConfigError::NonContiguousIndex {
                    section: "record", ..
                } => {}
                _ => panic!("unexpected error: {error:?}"),
            },
        );
    }

    #[test]
    fn rejects_duplicate_signals() {
        assert_error(
            &VALID_CONFIG.replacen(
                "name = \"sidestick_roll_position\"",
                "name = \"sidestick_pitch_position\"",
                1,
            ),
            |error| match error {
                ConfigError::DuplicateInjectionSignal { .. } => {}
                _ => panic!("unexpected error: {error:?}"),
            },
        );
        assert_error(
            &VALID_CONFIG.replacen("name = \"roll\"", "name = \"pitch\"", 1),
            |error| match error {
                ConfigError::DuplicateRecordingSignal { .. } => {}
                _ => panic!("unexpected error: {error:?}"),
            },
        );
    }

    #[test]
    fn rejects_signals_used_in_both_inject_and_record_sections() {
        assert_error(
            &VALID_CONFIG.replacen("name = \"pitch\"", "name = \"sidestick_pitch_position\"", 1),
            |error| match error {
                ConfigError::DuplicateSignalAcrossSections { .. } => {}
                _ => panic!("unexpected error: {error:?}"),
            },
        );
    }

    #[test]
    fn injection_ranges_must_be_supplied_together() {
        for (provided, missing) in [
            ("source_range", "simulator_range"),
            ("simulator_range", "source_range"),
        ] {
            let config = format!(
                r#"format_version = 1
input_file = "scenario.csv"
[inject.0]
name = "north"
variable = "WIND:X"
[inject.1]
name = "east"
variable = "WIND:Y"
{provided} = [-5, 5]"#
            );
            assert!(matches!(
                Config::parse(&config),
                Err(ConfigError::InvalidInjectionRange { index: 1, field, .. }) if field == missing
            ));
        }
    }

    #[test]
    fn injection_ranges_require_exactly_two_numbers() {
        for valid in ["[-100.0, 100.0]", "[-1.0, 1.0]"] {
            for invalid in [
                "[]",
                "[0]",
                "[0, 'one']",
                "[0, 1, 2]",
                "[0, 1, nan]",
                "[0, 1, 'extra']",
            ] {
                let config = VALID_CONFIG.replacen(valid, invalid, 1);
                assert!(
                    matches!(Config::parse(&config), Err(ConfigError::Toml(_))),
                    "accepted {invalid}"
                );
            }
        }
    }

    #[test]
    fn rejects_invalid_injection_ranges() {
        for (field, valid) in [
            ("source_range", "[-100.0, 100.0]"),
            ("simulator_range", "[-1.0, 1.0]"),
        ] {
            for invalid in [
                "[nan, 100.0]",
                "[-100.0, inf]",
                "[100.0, -100.0]",
                "[1.0, 1.0]",
                "[1.0, 1.00000001]", // collapses to one endpoint in f32
                "[0.0, 1e39]",       // overflows f32
                "[-1e39, 0.0]",
            ] {
                assert_error(
                    &VALID_CONFIG.replacen(
                        &format!("{field} = {valid}"),
                        &format!("{field} = {invalid}"),
                        1,
                    ),
                    |error| match error {
                        ConfigError::InvalidInjectionRange { .. } => {}
                        _ => panic!("unexpected error: {error:?}"),
                    },
                );
            }
        }
    }

    #[test]
    fn only_source_ranges_require_a_finite_width() {
        let wide = "[-2e38, 2e38]";
        let source = VALID_CONFIG.replacen("[-100.0, 100.0]", wide, 1);
        assert!(matches!(
            Config::parse(&source),
            Err(ConfigError::InvalidInjectionRange {
                index: 0,
                field: "source_range",
                ..
            })
        ));

        let target = VALID_CONFIG.replacen("[-1.0, 1.0]", wide, 1);
        let config = Config::parse(&target).unwrap();
        assert_eq!(config.inject[0].ranges.unwrap().simulator, [-2e38, 2e38]);
    }

    #[test]
    fn preserves_the_configured_range_for_every_destination() {
        for variable in ["WIND:X", "L:CUSTOM_INPUT", "K:AXIS_ELEVATOR_SET"] {
            let text = VALID_CONFIG
                .replacen("K:AXIS_ELEVATOR_SET", variable, 1)
                .replacen(
                    "simulator_range = [-1.0, 1.0]",
                    "simulator_range = [-20000.0, 20000.0]",
                    1,
                );
            let config = Config::parse(&text).unwrap();
            assert_eq!(
                config.inject[0].ranges,
                Some(InjectionRanges {
                    source: [-100.0, 100.0],
                    simulator: [-20000.0, 20000.0],
                })
            );
        }
    }

    #[test]
    fn rejects_unknown_fields() {
        assert_error(
            &VALID_CONFIG.replacen(
                "input_file = \"scenario.csv\"",
                "input_file = \"scenario.csv\"\nunexpected = true",
                1,
            ),
            |error| match error {
                ConfigError::Toml(_) => {}
                _ => panic!("unexpected error: {error:?}"),
            },
        );
        for (_unknown_field, source_text) in [
            ("time_column", "time_column = \"custom.time\""),
            ("value_column", "value_column = \"custom.value\""),
            ("interpolation", "interpolation = \"linear\""),
        ] {
            assert_error(
                &VALID_CONFIG.replacen(
                    "source_range = [-100.0, 100.0]",
                    &format!("source_range = [-100.0, 100.0]\n{source_text}"),
                    1,
                ),
                |error| match error {
                    ConfigError::Toml(_) => {}
                    _ => panic!("unexpected error: {error:?}"),
                },
            );
        }
        let removed_field = "range = [-180.0, 180.0]";
        assert_error(
            &VALID_CONFIG.replacen(
                "variable = \"A:PLANE PITCH DEGREES\"",
                &format!("variable = \"A:PLANE PITCH DEGREES\"\n{removed_field}"),
                1,
            ),
            |error| match error {
                ConfigError::Toml(_) => {}
                _ => panic!("unexpected error: {error:?}"),
            },
        );
    }

    #[test]
    fn preserves_numeric_section_order() {
        let reordered = VALID_CONFIG
            .replace("[inject.0]", "[inject.9]")
            .replace("[inject.1]", "[inject.0]")
            .replace("[inject.9]", "[inject.1]")
            .replace("[record.0]", "[record.9]")
            .replace("[record.1]", "[record.0]")
            .replace("[record.9]", "[record.1]");

        let config = match Config::parse(&reordered) {
            Ok(config) => config,
            Err(error) => panic!("reordered configuration should parse: {error}"),
        };
        assert_eq!(
            config
                .inject
                .iter()
                .map(|item| item.name.as_str())
                .collect::<Vec<_>>(),
            vec!["sidestick_roll_position", "sidestick_pitch_position"]
        );
        assert_eq!(config.record[0].name, "roll");
        assert_eq!(config.record[1].name, "pitch");
    }
}
