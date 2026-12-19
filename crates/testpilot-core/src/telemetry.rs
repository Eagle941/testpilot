//! Sampling schedules and incremental telemetry output.

use std::path::Path;
use std::time::{Duration, SystemTime};

use crate::recording::TelemetryRecorder;
use crate::sampling::RecordingSchedule;
use crate::{AdapterError, RecordingError, Simulator};
use testpilot_config::RecordingConfig;
use thiserror::Error;

/// Sampling and frame serialization failures.
#[derive(Debug, Error)]
pub enum TelemetryError {
    #[error("failed to sample signal `{signal}`: {source}")]
    SampleSignal {
        signal: String,
        #[source]
        source: AdapterError,
    },

    #[error("failed to record telemetry frame: {0}")]
    RecordFrame(#[from] RecordingError),
}

/// Sampling state for a single source. The CSV writer owns the ordered column names.
#[derive(Debug)]
struct Source {
    /// Simulator read identifier.
    variable: String,
    /// Unit for A: variables.
    unit: Option<String>,
    /// Next sampling deadline.
    schedule: RecordingSchedule,
}

/// Owns one run's recording definitions, bounded sampling state and CSV output.
#[derive(Debug)]
pub struct Telemetry {
    /// Each signal owns its sampling deadline, in numeric configuration order.
    recordings: Vec<Source>,
    /// Reused sample slots; absent values represent signals not due on this frame.
    values: Vec<Option<f64>>,
    /// Incremental file writer, created when the runtime enters its running phase.
    recorder: Box<TelemetryRecorder>,
}

impl Telemetry {
    /// Creates output and fixed-size buffers from validated recording definitions.
    pub fn new(
        directory: &Path,
        recordings: Vec<RecordingConfig>,
        injected_names: Vec<String>,
        started_at: SystemTime,
    ) -> Result<Self, RecordingError> {
        let values = vec![None; recordings.len()];
        let (recording_names, recordings) = recordings
            .into_iter()
            .map(|recording| {
                (
                    recording.name,
                    Source {
                        variable: recording.variable,
                        unit: recording.unit,
                        schedule: RecordingSchedule::new(recording.sampling_period),
                    },
                )
            })
            .unzip();
        let recorder =
            TelemetryRecorder::new(directory, recording_names, injected_names, started_at)?;
        Ok(Self {
            recordings,
            values,
            recorder: Box::new(recorder),
        })
    }

    /// Samples due outputs after injection, preserving the existing sparse-row policy.
    pub fn record(
        &mut self,
        elapsed: Duration,
        injected_values: &[f32],
        simulator: &mut dyn Simulator,
    ) -> Result<(), TelemetryError> {
        let mut any_due = false;
        for (index, (recording, slot)) in
            self.recordings.iter_mut().zip(&mut self.values).enumerate()
        {
            if !recording.schedule.should_sample(elapsed) {
                *slot = None;
                continue;
            }
            any_due = true;
            *slot = Some(
                simulator
                    .read(&recording.variable, recording.unit.as_deref())
                    .map_err(|source| TelemetryError::SampleSignal {
                        signal: self.recorder.recording_name(index).to_owned(),
                        source,
                    })?,
            );
        }
        if any_due || self.recordings.is_empty() {
            self.recorder
                .write_frame(elapsed, &self.values, injected_values)?;
        }
        Ok(())
    }

    /// Output path used by runtime diagnostics.
    pub fn path(&self) -> &Path {
        self.recorder.path()
    }

    /// Flushes the current file before the owning context is released.
    pub fn flush(&mut self) -> Result<(), RecordingError> {
        self.recorder.flush()
    }
}

#[cfg(test)]
mod tests {
    use std::collections::{HashMap, VecDeque};
    use std::fs;
    use std::path::PathBuf;
    use std::sync::atomic::{AtomicU64, Ordering};
    use std::time::UNIX_EPOCH;

    use super::*;

    #[derive(Debug, Clone, Default, PartialEq)]
    struct FakeSimulator {
        values: HashMap<String, VecDeque<f64>>,
        reads: Vec<(String, Option<String>)>,
        fail_read: Option<&'static str>,
    }

    impl FakeSimulator {
        fn queue(&mut self, variable: &str, values: impl IntoIterator<Item = f64>) {
            self.values
                .insert(variable.to_owned(), values.into_iter().collect());
        }
    }

    impl Simulator for FakeSimulator {
        fn read_string(&mut self, _variable: &str) -> Result<String, AdapterError> {
            unreachable!("telemetry records numeric values")
        }

        fn simulation_time(&self) -> Result<Duration, AdapterError> {
            unreachable!("telemetry receives the current scenario time")
        }

        fn write(
            &mut self,
            _variable: &str,
            _value: f64,
            _unit: Option<&str>,
        ) -> Result<(), AdapterError> {
            unreachable!("telemetry never injects simulator inputs")
        }

        fn validate_wind(&self, _: [f32; 3]) -> Result<(), AdapterError> {
            unreachable!("telemetry never validates wind")
        }

        fn write_wind(&mut self, _: [f32; 3]) -> Result<(), AdapterError> {
            unreachable!("telemetry never injects wind")
        }

        fn read(&mut self, variable: &str, unit: Option<&str>) -> Result<f64, AdapterError> {
            self.reads
                .push((variable.to_owned(), unit.map(ToOwned::to_owned)));
            if self.fail_read == Some(variable) {
                return Err(AdapterError::ReadFailed {
                    variable: variable.to_owned(),
                });
            }
            Ok(self.values.get_mut(variable).unwrap().pop_front().unwrap())
        }
    }

    static NEXT_FIXTURE_ID: AtomicU64 = AtomicU64::new(0);

    #[derive(Debug)]
    struct Fixture {
        directory: PathBuf,
    }

    impl Fixture {
        fn new() -> Self {
            let id = NEXT_FIXTURE_ID.fetch_add(1, Ordering::Relaxed);
            let directory =
                std::env::temp_dir().join(format!("replay-telemetry-{}-{id}", std::process::id()));
            fs::create_dir_all(&directory).unwrap();
            Self { directory }
        }

        fn telemetry(&self, recordings: Vec<RecordingConfig>) -> Telemetry {
            Telemetry::new(
                &self.directory,
                recordings,
                vec!["input".to_owned()],
                UNIX_EPOCH,
            )
            .unwrap()
        }
    }

    impl Drop for Fixture {
        fn drop(&mut self) {
            let _ = fs::remove_dir_all(&self.directory);
        }
    }

    fn recordings() -> Vec<RecordingConfig> {
        vec![
            RecordingConfig {
                name: "pitch".to_owned(),
                variable: "A:PLANE PITCH DEGREES".to_owned(),
                unit: Some("radians".to_owned()),
                sampling_period: None,
            },
            RecordingConfig {
                name: "elevator_position".to_owned(),
                variable: "L:ELEVATOR_POSITION".to_owned(),
                unit: None,
                sampling_period: None,
            },
        ]
    }

    const HEADER: &str = "pitch.time,pitch.value,elevator_position.time,elevator_position.value,input.time,input.value\n";

    #[test]
    fn mixed_sampling_rates_preserve_sparse_rows_units_and_bounded_buffers() {
        let fixture = Fixture::new();
        let mut definitions = recordings();
        definitions[0].sampling_period = Some(Duration::from_millis(500));
        definitions[1].sampling_period = Some(Duration::from_secs(1));
        let mut simulator = FakeSimulator::default();
        simulator.queue("A:PLANE PITCH DEGREES", [10.0, 20.0, 30.0]);
        simulator.queue("L:ELEVATOR_POSITION", [40.0, 50.0]);
        let mut telemetry = fixture.telemetry(definitions);
        let values_buffer = telemetry.values.as_ptr();
        let recordings_buffer = telemetry.recordings.as_ptr();

        for millis in [0, 250, 500, 1000] {
            let elapsed = Duration::from_millis(millis);
            telemetry
                .record(elapsed, &[elapsed.as_secs_f32()], &mut simulator)
                .unwrap();
            assert_eq!(telemetry.values.len(), 2);
            assert_eq!(telemetry.values.as_ptr(), values_buffer);
            assert_eq!(telemetry.recordings.len(), 2);
            assert_eq!(telemetry.recordings.as_ptr(), recordings_buffer);
        }
        telemetry.flush().unwrap();

        let pitch = (
            "A:PLANE PITCH DEGREES".to_owned(),
            Some("radians".to_owned()),
        );
        let elevator = ("L:ELEVATOR_POSITION".to_owned(), None);
        assert_eq!(
            simulator.reads,
            vec![
                pitch.clone(),
                elevator.clone(),
                pitch.clone(),
                pitch,
                elevator
            ]
        );
        assert_eq!(
            fs::read_to_string(telemetry.path()).unwrap(),
            format!("{HEADER}0,10,0,40,0,0\n0.5,20,,,0.5,0.5\n1,30,1,50,1,1\n")
        );
    }

    #[test]
    fn sampling_failure_preserves_previous_rows_without_serializing_a_partial_frame() {
        let fixture = Fixture::new();
        let mut telemetry = fixture.telemetry(recordings());
        let mut simulator = FakeSimulator::default();
        simulator.queue("A:PLANE PITCH DEGREES", [10.0, 20.0]);
        simulator.queue("L:ELEVATOR_POSITION", [40.0]);
        telemetry
            .record(Duration::ZERO, &[0.0], &mut simulator)
            .unwrap();
        simulator.fail_read = Some("L:ELEVATOR_POSITION");

        let error = telemetry
            .record(Duration::from_millis(500), &[0.5], &mut simulator)
            .unwrap_err();
        assert!(matches!(
            error,
            TelemetryError::SampleSignal {
                signal,
                source: AdapterError::ReadFailed { variable },
            } if signal == "elevator_position" && variable == "L:ELEVATOR_POSITION"
        ));
        telemetry.flush().unwrap();
        assert_eq!(
            fs::read_to_string(telemetry.path()).unwrap(),
            format!("{HEADER}0,10,0,40,0,0\n")
        );
    }
}
