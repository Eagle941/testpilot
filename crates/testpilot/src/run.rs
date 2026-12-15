use std::path::{Path, PathBuf};
use std::time::{Duration, SystemTime};

use crate::aircraft::{self, SelectedAircraft};
use testpilot_config::RecordingConfig;
use testpilot_core::{
    InputBindings, Playback, PlaybackError, PlaybackStep, Progress as AircraftProgress,
    RecordingError, Simulator, Telemetry,
};

/// Outcome of one active update.
pub(crate) enum Progress {
    /// Await the next simulator callback.
    Continue,
    /// All inputs have passed their final sample.
    Complete,
}

/// Both active phases share the prepared input streams.
pub(crate) struct Run {
    /// Time-based input evaluation.
    playback: Playback,
    /// Validated simulator destinations.
    inputs: InputBindings,
    /// Only the current phase owns its resources.
    phase: Phase,
}

/// The writer exists only after initialisation has finished.
enum Phase {
    /// Aircraft setup and deferred telemetry settings.
    Initialising {
        /// Selected setup implementation.
        aircraft: Option<SelectedAircraft>,
        /// Output location determined by the gauge.
        directory: PathBuf,
        /// Signals in numeric configuration order.
        recordings: Vec<RecordingConfig>,
        /// Input column names in injection order.
        names: Vec<String>,
    },
    /// Playback time and the streaming output file.
    Running {
        /// Time of the first running update.
        start: Option<Duration>,
        /// Writer with its per-signal sampling state.
        telemetry: Telemetry,
    },
}

impl Run {
    /// Reload and prime everything required before the first aircraft command.
    pub fn open(
        path: &Path,
        output: Option<&Path>,
        simulator: &mut dyn Simulator,
        now: Duration,
    ) -> anyhow::Result<Self> {
        let testpilot_config::ReplayFiles { config, scenario } = testpilot_config::open(path)?;
        let directory = output
            .or_else(|| scenario.path.parent())
            .unwrap_or(Path::new("."))
            .to_owned();
        let playback = Playback::new(scenario, &config.inject)?;
        let inputs = InputBindings::new(&config.inject)?;
        let aircraft = aircraft::detect(simulator, config.initialisation, now);
        let names = config.inject.into_iter().map(|input| input.name).collect();
        Ok(Self {
            playback,
            inputs,
            phase: Phase::Initialising {
                aircraft,
                directory,
                recordings: config.record,
                names,
            },
        })
    }

    /// Only advance the phase active when this callback began.
    pub fn advance(
        &mut self,
        simulator: &mut dyn Simulator,
        now: Duration,
    ) -> anyhow::Result<Progress> {
        match &mut self.phase {
            Phase::Initialising {
                aircraft,
                directory,
                recordings,
                names,
            } => {
                if let Some(setup) = aircraft {
                    if setup.update(simulator, now)? == AircraftProgress::Waiting {
                        return Ok(Progress::Continue);
                    }
                    setup.release(simulator)?;
                    *aircraft = None;
                }
                let telemetry = Telemetry::new(
                    directory,
                    std::mem::take(recordings),
                    std::mem::take(names),
                    SystemTime::now(),
                )?;
                println!(
                    "TESTPILOT: recording telemetry to {}",
                    telemetry.path().display()
                );
                self.phase = Phase::Running {
                    start: None,
                    telemetry,
                };
            }
            Phase::Running { start, telemetry } => {
                let start = *start.get_or_insert(now);
                let elapsed = now.checked_sub(start).ok_or(PlaybackError::Backwards {
                    previous: start,
                    current: now,
                })?;
                match self.playback.advance(elapsed)? {
                    PlaybackStep::Frame(values) => {
                        self.inputs.apply(simulator, values)?;
                        telemetry.record(elapsed, values, simulator)?;
                    }
                    PlaybackStep::Unchanged => {}
                    PlaybackStep::Complete => return Ok(Progress::Complete),
                }
            }
        }
        Ok(Progress::Continue)
    }

    /// Flush a recording or return the interrupted setup for the gauge to release.
    pub fn finish(self) -> Result<Option<SelectedAircraft>, RecordingError> {
        match self.phase {
            Phase::Initialising { aircraft, .. } => Ok(aircraft),
            Phase::Running { mut telemetry, .. } => {
                telemetry.flush()?;
                Ok(None)
            }
        }
    }
}
