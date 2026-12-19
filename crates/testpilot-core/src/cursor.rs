use std::time::Duration;

use crate::interpolation::{convert, interpolate};
use crate::playback::PlaybackError;
use testpilot_config::{InjectionConfig, InputError, Sample, SignalReader};

/// Independent two-sample window. The last value persists until all signals end.
#[derive(Debug)]
pub struct Cursor {
    /// Remaining samples in timestamp order.
    reader: SignalReader,
    /// The most recent sample at or before the current time.
    previous: Sample,
    /// The other end of the bracket, absent at EOF.
    next: Option<Sample>,
}

impl Cursor {
    /// Prime the stream before any aircraft commands are sent.
    pub fn new(mut reader: SignalReader) -> Result<Self, PlaybackError> {
        let previous = reader
            .next()
            .transpose()?
            .ok_or_else(|| PlaybackError::EmptyStream {
                signal: reader.input().name.clone(),
            })?;
        let next = reader.next().transpose()?;
        Ok(Self {
            reader,
            previous,
            next,
        })
    }

    /// The immutable definition that was used to select the CSV columns.
    pub fn input(&self) -> &InjectionConfig {
        self.reader.input()
    }

    /// Catch up to the requested time, including the final endpoint.
    pub fn advance(&mut self, elapsed: Duration) -> Result<(), InputError> {
        while let Some(next) = self.next
            && elapsed > next.time
        {
            self.previous = next;
            self.next = self.reader.next().transpose()?;
        }
        Ok(())
    }

    /// A single-sample series still supplies its value at time zero.
    pub fn finished(&self, elapsed: Duration) -> bool {
        self.next.is_none() && elapsed > self.previous.time
    }

    /// Evaluate a bracket established by advance and convert to simulator units.
    pub fn value(&self, elapsed: Duration) -> Result<f32, PlaybackError> {
        let value = match self.next {
            Some(end) => interpolate(self.previous, end, elapsed),
            None => self.previous.value,
        };
        let input = self.input();
        convert(value, input.source_range, input.simulator_range).ok_or_else(|| {
            PlaybackError::Conversion {
                signal: input.name.clone(),
            }
        })
    }
}
