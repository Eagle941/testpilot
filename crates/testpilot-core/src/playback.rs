//! A streaming scenario evaluated at explicit elapsed simulator timestamps.
use crate::{InjectionError, Simulator, cursor::Cursor, injection::InputBindings};
use std::time::Duration;
use testpilot_config::{InputError, ScenarioCsv};
use thiserror::Error;

/// Failures while priming or advancing input streams.
#[derive(Debug, Error)]
pub enum PlaybackError {
    #[error(transparent)]
    Input(#[from] InputError),
    #[error("input stream for {signal} is empty")]
    EmptyStream { signal: String },
    #[error("simulation time moved backwards from {previous:?} to {current:?}")]
    Backwards {
        previous: Duration,
        current: Duration,
    },
    #[error("interpolation or conversion produced a non-finite value for {signal}")]
    Conversion { signal: String },
}

/// Result of evaluating one simulator timestamp.
#[derive(Debug)]
pub enum PlaybackStep<'a> {
    /// A new frame of converted values, borrowed until the next advance.
    Frame(PlaybackFrame<'a>),
    /// Simulator time has not advanced since the last frame.
    Unchanged,
    /// All input series have passed their final samples.
    Complete,
}

/// One evaluated row, bound to the destinations of the scenario that produced it.
#[derive(Debug)]
pub struct PlaybackFrame<'a>(&'a Playback);

impl PlaybackFrame<'_> {
    /// Read the converted values in numeric configuration order.
    pub fn values(&self) -> &[f32] {
        &self.0.values
    }

    /// Publish this frame before collecting any telemetry.
    pub fn apply(&self, simulator: &mut dyn Simulator) -> Result<(), InjectionError> {
        let playback = self.0;
        playback
            .bindings
            .apply(simulator, &playback.signals, &playback.values)
    }
}

/// Input streams and one reusable output row, all in configuration order.
#[derive(Debug)]
pub struct Playback {
    /// One independently sampled time series per input.
    signals: Vec<Cursor>,
    /// Destinations resolved from the same ordered readers.
    bindings: InputBindings,
    /// None until the first sample, which can itself be at time zero.
    previous: Option<Duration>,
    /// Values in simulator units shared by injection and recording.
    values: Vec<f32>,
}

impl Playback {
    /// Prime the time-zero row without publishing it or starting the replay clock.
    /// Accessing individual readers consumes the scenario, so a partially read
    /// stream cannot be handed back to playback.
    ///
    /// ```compile_fail,E0382
    /// # use testpilot_config::ScenarioCsv;
    /// # use testpilot_core::Playback;
    /// # fn example(scenario: ScenarioCsv) {
    /// let _ = scenario.into_iter().next();
    /// let _ = Playback::new(scenario);
    /// # }
    /// ```
    pub fn new(scenario: ScenarioCsv) -> Result<Self, PlaybackError> {
        let readers = scenario.into_iter();
        let mut signals = Vec::with_capacity(readers.len());
        let mut values = Vec::with_capacity(readers.len());
        for reader in readers {
            let cursor = Cursor::new(reader)?;
            values.push(cursor.value(Duration::ZERO)?);
            signals.push(cursor);
        }
        Ok(Self {
            bindings: InputBindings::new(&signals),
            values,
            signals,
            previous: None,
        })
    }

    /// Current wind in m/s, initially the converted first sample of each configured axis.
    pub fn wind(&self) -> Option<[f32; 3]> {
        self.bindings.wind(&self.values)
    }

    /// Column names for the injection portion of telemetry.
    pub fn input_names(&self) -> impl Iterator<Item = &str> {
        self.signals
            .iter()
            .map(|signal| signal.input().name.as_str())
    }

    /// Evaluate a new timestamp once. Repeated callbacks leave every reader untouched.
    pub fn advance(&mut self, elapsed: Duration) -> Result<PlaybackStep<'_>, PlaybackError> {
        if let Some(previous) = self.previous {
            if elapsed == previous {
                return Ok(PlaybackStep::Unchanged);
            }
            if elapsed < previous {
                return Err(PlaybackError::Backwards {
                    previous,
                    current: elapsed,
                });
            }
        } else if elapsed.is_zero() {
            // Every series starts at zero. Its primed value is still due for replay.
            self.previous = Some(elapsed);
            return Ok(PlaybackStep::Frame(PlaybackFrame(self)));
        }
        // Reading a later row can fail after other streams have advanced.
        // Once consumed, their earlier timestamps cannot be evaluated again.
        self.previous = Some(elapsed);
        let mut complete = true;
        for (cursor, slot) in self.signals.iter_mut().zip(&mut self.values) {
            cursor.advance(elapsed)?;
            complete &= cursor.finished(elapsed);
            *slot = cursor.value(elapsed)?;
        }
        Ok(if complete {
            PlaybackStep::Complete
        } else {
            PlaybackStep::Frame(PlaybackFrame(self))
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::path::Path;

    fn frame_at(playback: &mut Playback, time: Duration) -> PlaybackFrame<'_> {
        let PlaybackStep::Frame(frame) = playback.advance(time).unwrap() else {
            panic!("missing frame at {time:?}")
        };
        frame
    }

    #[test]
    fn irregular_series_catch_up_hold_and_end_after_the_last_timestamp() {
        let files = testpilot_config::open(
            Path::new(env!("CARGO_MANIFEST_DIR")).join("../../example/replayer_config.toml"),
        )
        .unwrap();
        let mut playback = Playback::new(files.scenario).unwrap();
        assert_eq!(playback.wind(), Some([0.0; 3]));
        let buffer = playback.values.as_ptr();
        // Sidestick pitch and roll, then north, east and down wind in m/s.
        for (seconds, expected) in [
            (0, [0.5, 0.5, 0., 0., 0.]),
            (5, [16384., 0.5, 2., 0., 0.]),
            (10, [0.5, 0.5, 4., 0., 0.]),
            (15, [-16383., 0.5, 4., 1., -0.5]),
            (20, [0.5, 0.5, 4., 2., -1.]),
            (25, [0.5, 16384., 2., 2., 0.]),
            (30, [0.5, 0.5, 0., 2., 1.]),
            (35, [0.5, -16383., 0., 1., 0.5]),
            (40, [0.5, 0.5, 0., 0., 0.]),
        ] {
            let time = Duration::from_secs(seconds);
            let row = frame_at(&mut playback, time);
            assert_eq!(row.values(), expected);
            assert_eq!(row.values().as_ptr(), buffer);
            assert_eq!(
                playback.wind(),
                Some([expected[2], expected[3], expected[4]])
            );
            assert!(matches!(
                playback.advance(time).unwrap(),
                PlaybackStep::Unchanged
            ));
        }
        assert!(matches!(
            playback.advance(Duration::from_secs(41)).unwrap(),
            PlaybackStep::Complete
        ));
        assert!(playback.advance(Duration::from_secs(40)).is_err());
    }

    #[test]
    fn large_jump_retains_two_sample_windows_and_holds_shorter_series() {
        use std::fs::{self, File};
        use std::io::{BufWriter, Write};

        let directory = std::env::temp_dir().join(format!("testpilot-jump-{}", std::process::id()));
        fs::create_dir_all(&directory).unwrap();
        let config = directory.join("config.toml");
        fs::write(
            &config,
            r#"format_version = 1
    input_file = "scenario.csv"
    [inject.0]
    name = "fast"
    variable = "L:FAST"
    source_range = [0, 20000]
    simulator_range = [0, 20000]
    [inject.1]
    name = "short"
    variable = "L:SHORT"
    source_range = [0, 1]
    simulator_range = [0, 1]
    "#,
        )
        .unwrap();
        let mut csv = BufWriter::new(File::create(directory.join("scenario.csv")).unwrap());
        writeln!(csv, "fast.time,fast.value,short.time,short.value").unwrap();
        writeln!(csv, "0,0,0,0").unwrap();
        writeln!(csv, "1,1,5,1").unwrap();
        for n in 2..=20_000 {
            writeln!(csv, "{n},{n},,").unwrap();
        }
        csv.flush().unwrap();
        drop(csv);

        let files = testpilot_config::open(&config).unwrap();
        let mut playback = Playback::new(files.scenario).unwrap();
        assert_eq!(playback.wind(), None);
        let initial = (playback.signals.capacity(), playback.values.capacity());
        assert_eq!(frame_at(&mut playback, Duration::ZERO).values(), [0., 0.]);
        let jump = Duration::from_millis(19_999_500);
        assert_eq!(frame_at(&mut playback, jump).values(), [19_999.5, 1.]);
        assert!(matches!(
            playback.advance(jump).unwrap(),
            PlaybackStep::Unchanged
        ));
        assert_eq!(
            frame_at(&mut playback, Duration::from_secs(20_000)).values(),
            [20_000., 1.]
        );
        assert!(matches!(
            playback.advance(Duration::from_secs(20_001)).unwrap(),
            PlaybackStep::Complete
        ));
        assert_eq!(
            (playback.signals.capacity(), playback.values.capacity()),
            initial
        );
        drop(playback);
        fs::remove_dir_all(directory).unwrap();
    }
}
