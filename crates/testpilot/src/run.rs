use std::path::{Path, PathBuf};
use std::time::{Duration, SystemTime};

use crate::aircraft::{self, SelectedAircraft};
use testpilot_config::RecordingConfig;
use testpilot_core::{
    InjectionError, Playback, PlaybackError, PlaybackStep, Progress as AircraftProgress,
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
        let testpilot_config::ReplayFiles {
            initialisation,
            record,
            scenario,
        } = testpilot_config::open(path)?;
        let directory = output
            .or_else(|| scenario.path.parent())
            .unwrap_or(Path::new("."))
            .to_owned();
        let playback = Playback::new(scenario)?;
        let aircraft = aircraft::detect(simulator, initialisation, now)?;
        // The atmosphere callback holds this command throughout setup. All other
        // inputs and telemetry wait for the first running update at time zero.
        if let Some(wind) = playback.wind() {
            println!("TESTPILOT: wind first sample N/E/D (m/s)={wind:.3?}");
            simulator.write_wind(wind).map_err(InjectionError::Wind)?;
        } else {
            println!(
                "TESTPILOT: wind stays calm, no WIND inputs in {}",
                path.display()
            );
        }
        Ok(Self {
            playback,
            phase: Phase::Initialising {
                aircraft,
                directory,
                recordings: record,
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
                    self.playback.input_names().map(str::to_owned).collect(),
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
                    PlaybackStep::Frame(frame) => {
                        frame.apply(simulator)?;
                        telemetry.record(elapsed, frame.values(), simulator)?;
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
