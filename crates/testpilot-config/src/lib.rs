//! The versioned replay file format. No simulator or playback dependencies.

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

use std::path::Path;

mod config;
mod error;
mod scenario;

pub use config::{
    Altitude, Config, InitialisationConfig, InjectionConfig, LandingGear, Longitudinal,
    MassBalance, RecordingConfig, WIND_AXES, valid_variable_component,
};
pub use error::{ConfigError, InputError, ScenarioError};
pub use scenario::{Sample, ScenarioCsv, SignalReader};

/// A validated configuration and its independently sampled input streams.
#[derive(Debug)]
pub struct ReplayFiles {
    /// Ordered settings from the TOML file.
    pub config: Config,
    /// CSV streams in the same order as the injection settings.
    pub scenario: ScenarioCsv,
}

/// Load a configuration and open its scenario. Samples are validated as they are read.
pub fn open(path: impl AsRef<Path>) -> Result<ReplayFiles, InputError> {
    let path = path.as_ref();
    let config = Config::read(path)?;
    let scenario_path = path.with_file_name(&config.input_file);
    let scenario = ScenarioCsv::open(&scenario_path, &config.inject).map_err(|source| {
        InputError::Scenario {
            path: scenario_path,
            source,
        }
    })?;
    Ok(ReplayFiles { config, scenario })
}
