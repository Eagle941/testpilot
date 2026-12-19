//! Sequential, independently sampled input columns.

use std::fs::File;
use std::path::{Path, PathBuf};
use std::time::Duration;

use crate::{InjectionConfig, InputError, ScenarioError};
use csv::{Position, Reader, ReaderBuilder, StringRecord, Trim};

/// One validated sample in source units.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Sample {
    pub time: Duration,
    pub value: f32,
}

/// Streams in injection order, each positioned at its first data row.
#[derive(Debug)]
pub struct ScenarioCsv {
    pub path: PathBuf,
    /// Only consuming the scenario exposes its readers. Playback always starts at row one.
    signals: Vec<SignalReader>,
}

impl IntoIterator for ScenarioCsv {
    type Item = SignalReader;
    type IntoIter = std::vec::IntoIter<SignalReader>;

    fn into_iter(self) -> Self::IntoIter {
        self.signals.into_iter()
    }
}

impl ScenarioCsv {
    /// Resolve all columns from the same header, with one file position per signal.
    pub(crate) fn open(path: &Path, inputs: Vec<InjectionConfig>) -> Result<Self, ScenarioError> {
        let mut signals = Vec::with_capacity(inputs.len());
        for input in inputs {
            let csv_error = |operation, source| ScenarioError::Csv {
                signal: input.name.clone(),
                operation,
                source,
            };
            // The csv crate accepts malformed quoting and multiline fields.
            // Scenario files must use well-formed, single-line CSV records.
            let mut reader = ReaderBuilder::new()
                // Trimming a StringRecord allocates a replacement on every row.
                // Trim only the header here and borrow trimmed fields during replay.
                .trim(Trim::Headers)
                .from_path(path)
                .map_err(|source| csv_error("open", source))?;
            let headers = reader
                .headers()
                .map_err(|source| csv_error("read header of", source))?;
            if signals.is_empty() {
                let mut seen = std::collections::HashMap::new();
                for (index, column) in headers.iter().enumerate() {
                    if let Some(first_index) = seen.insert(column, index) {
                        return Err(ScenarioError::DuplicateHeader {
                            column: column.to_owned(),
                            first_index,
                            duplicate_index: index,
                        });
                    }
                }
            }
            signals.push(SignalReader {
                path: path.to_owned(),
                time_column: Self::find_time_column(headers, &input)?,
                input,
                reader,
                previous: None,
                row: StringRecord::new(),
                done: false,
            });
        }
        Ok(Self {
            path: path.to_owned(),
            signals,
        })
    }

    /// Find the time column and verify the matching value follows it.
    fn find_time_column(
        headers: &StringRecord,
        injection: &InjectionConfig,
    ) -> Result<usize, ScenarioError> {
        let time_column = format!("{}.time", injection.name);
        let value_column = format!("{}.value", injection.name);
        let time_idx = headers
            .iter()
            .position(|header| header == time_column)
            .ok_or_else(|| ScenarioError::MissingColumn {
                signal: injection.name.clone(),
                column: time_column.clone(),
            })?;
        let value_idx = headers
            .iter()
            .position(|header| header == value_column)
            .ok_or_else(|| ScenarioError::MissingColumn {
                signal: injection.name.clone(),
                column: value_column.clone(),
            })?;

        if time_idx.checked_add(1) != Some(value_idx) {
            return Err(ScenarioError::NonAdjacentColumns {
                signal: injection.name.clone(),
                time_column,
                value_column,
            });
        }

        Ok(time_idx)
    }
}

/// A single streaming time/value pair. Errors terminate the stream.
#[derive(Debug)]
pub struct SignalReader {
    /// Source file for diagnostics.
    path: PathBuf,
    /// Configuration used to resolve the columns and validate every sample.
    input: InjectionConfig,
    /// Index of the time column, immediately followed by the value.
    time_column: usize,
    /// Independent file position.
    reader: Reader<File>,
    /// Last accepted timestamp.
    previous: Option<Duration>,
    /// Scratch space for the current record.
    row: StringRecord,
    /// Fused after EOF or a malformed sample.
    done: bool,
}

impl Iterator for SignalReader {
    type Item = Result<Sample, InputError>;
    fn next(&mut self) -> Option<Self::Item> {
        if self.done {
            return None;
        }
        match self.read_sample() {
            Ok(Some(sample)) => {
                self.previous = Some(sample.time);
                Some(Ok(sample))
            }
            Ok(None) => {
                self.done = true;
                None
            }
            Err(source) => {
                self.done = true;
                Some(Err(InputError::Scenario {
                    path: self.path.clone(),
                    source,
                }))
            }
        }
    }
}

impl SignalReader {
    /// The definition stays paired with the stream throughout playback.
    pub fn input(&self) -> &InjectionConfig {
        &self.input
    }

    /// Validate the start in seconds and strict ordering at playback precision.
    fn parse_time(&self, text: &str, line: Option<u64>) -> Result<Duration, ScenarioError> {
        let time_seconds = text
            .parse::<f64>()
            .map_err(|source| ScenarioError::ParseNumber {
                signal: self.input.name.clone(),
                column: "time",
                line,
                source,
            })?;
        if !time_seconds.is_finite() {
            return Err(ScenarioError::NonFiniteTime {
                signal: self.input.name.clone(),
                line,
            });
        }
        if time_seconds < 0.0 {
            return Err(ScenarioError::NegativeTime {
                signal: self.input.name.clone(),
                time_seconds,
                line,
            });
        }
        if self.previous.is_none() && time_seconds != 0.0 {
            return Err(ScenarioError::FirstTimestampNotZero {
                signal: self.input.name.clone(),
                time_seconds,
                line,
            });
        }
        let time = Duration::try_from_secs_f64(time_seconds).map_err(|_| {
            ScenarioError::TimeOutOfRange {
                signal: self.input.name.clone(),
                time_seconds,
                line,
            }
        })?;
        if let Some(previous) = self.previous
            && time <= previous
        {
            return Err(ScenarioError::NonIncreasingTime {
                signal: self.input.name.clone(),
                previous,
                time,
                line,
            });
        }
        Ok(time)
    }

    /// Compare samples and bounds at the same precision. A decimal value just
    /// outside a bound can round to that bound. Never clamp a parsed value.
    fn parse_value(&self, text: &str, line: Option<u64>) -> Result<f32, ScenarioError> {
        let value = text
            .parse::<f32>()
            .map_err(|source| ScenarioError::ParseNumber {
                signal: self.input.name.clone(),
                column: "value",
                line,
                source,
            })?;
        if !value.is_finite() {
            return Err(ScenarioError::NonFiniteValue {
                signal: self.input.name.clone(),
                line,
            });
        }
        let [minimum, maximum] = self.input.source_range;
        if !(minimum..=maximum).contains(&value) {
            return Err(ScenarioError::ValueOutsideSourceRange {
                signal: self.input.name.clone(),
                value,
                minimum,
                maximum,
                line,
            });
        }
        Ok(value)
    }

    /// After a valid sample, the first empty pair triggers a scan to EOF in
    /// this call. A later populated pair would make the series sparse.
    fn read_sample(&mut self) -> Result<Option<Sample>, ScenarioError> {
        let csv_error = |source| ScenarioError::Csv {
            signal: self.input.name.clone(),
            operation: "read row of",
            source,
        };
        let mut in_tail = false;
        while self.reader.read_record(&mut self.row).map_err(csv_error)? {
            let line = self.row.position().map(Position::line);
            let time = self.row[self.time_column].trim();
            let value = self.row[self.time_column + 1].trim();
            match (time, value) {
                ("", "") if self.previous.is_none() => break,
                ("", "") => in_tail = true,
                ("", _) | (_, "") => {
                    return Err(ScenarioError::HalfPopulatedPair {
                        signal: self.input.name.clone(),
                        line,
                    });
                }
                _ if in_tail => {
                    return Err(ScenarioError::SparseSeries {
                        signal: self.input.name.clone(),
                        line,
                    });
                }
                _ => {
                    return Ok(Some(Sample {
                        time: self.parse_time(time, line)?,
                        value: self.parse_value(value, line)?,
                    }));
                }
            }
        }
        if self.previous.is_none() {
            return Err(ScenarioError::MissingSamples {
                signal: self.input.name.clone(),
            });
        }
        Ok(None)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::{BufWriter, Write};

    #[test]
    fn each_reader_scans_its_empty_tail_once() {
        let path = std::env::temp_dir().join(format!("testpilot-tail-{}.csv", std::process::id()));
        let mut file = BufWriter::new(File::create(&path).unwrap());
        writeln!(file, "x.time,x.value,y.time,y.value,z.time,z.value").unwrap();
        for n in 0..100 {
            writeln!(file, "{n},0,{n},0,{n},0").unwrap();
        }
        for _ in 0..10_000 {
            writeln!(file, ",,,,,").unwrap();
        }
        file.flush().unwrap();
        drop(file);

        let inputs = ["x", "y", "z"].map(|name| InjectionConfig {
            name: name.into(),
            variable: format!("L:{name}"),
            source_range: [-1., 1.],
            simulator_range: [-1., 1.],
        });
        let mut streams = ScenarioCsv::open(&path, inputs.into()).unwrap().signals;
        for reader in &mut streams {
            for n in 0..100 {
                assert_eq!(reader.next().unwrap().unwrap().time, Duration::from_secs(n));
            }
        }
        for reader in &mut streams {
            let before = reader.reader.position().record();
            assert!(reader.next().is_none());
            assert_eq!(reader.reader.position().record() - before, 10_000);
            assert!(reader.next().is_none());
        }
        drop(streams);
        std::fs::remove_file(path).unwrap();
    }
}
