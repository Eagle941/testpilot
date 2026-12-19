//! Resolve configured signals once and publish complete frames through the simulator.
use crate::{AdapterError, Simulator, cursor::Cursor};
use testpilot_config::WIND_AXES;
use thiserror::Error;

/// Failure to validate or publish an input frame.
#[derive(Debug, Error)]
pub enum InjectionError {
    #[error("failed to write {signal}: {source}")]
    Write {
        signal: String,
        source: AdapterError,
    },
    #[error("failed to write wind: {0}")]
    Wind(#[source] AdapterError),
}

/// Indices into the single, ordered set of playback streams and frame values.
#[derive(Debug)]
pub struct InputBindings {
    /// Ordinary writes stay in injection order.
    variables: Vec<usize>,
    /// The signal assigned to each north/east/down component, if configured.
    wind: [Option<usize>; WIND_AXES.len()],
}

impl InputBindings {
    /// Resolve destinations once. The configuration guarantees unique wind axes.
    pub fn new(signals: &[Cursor]) -> Self {
        let mut variables = Vec::with_capacity(signals.len());
        let mut wind = [None; WIND_AXES.len()];
        for (index, signal) in signals.iter().enumerate() {
            match signal.input().wind_axis() {
                Some(axis) => wind[axis] = Some(index),
                None => variables.push(index),
            }
        }
        Self { variables, wind }
    }

    /// Check mixed frames before any writes. Wind-only frames can rely on
    /// validation at publication because no other command can precede them.
    pub fn apply(
        &self,
        simulator: &mut dyn Simulator,
        signals: &[Cursor],
        values: &[f32],
    ) -> Result<(), InjectionError> {
        let wind = (self.variables.len() < values.len())
            .then(|| self.wind.map(|index| index.map_or(0.0, |i| values[i])));
        if let Some(vector) = wind
            && !self.variables.is_empty()
        {
            simulator
                .validate_wind(vector)
                .map_err(InjectionError::Wind)?;
        }
        for &index in &self.variables {
            let input = signals[index].input();
            simulator
                .write(&input.variable, f64::from(values[index]), None)
                .map_err(|source| InjectionError::Write {
                    signal: input.name.clone(),
                    source,
                })?;
        }
        if let Some(vector) = wind {
            simulator.write_wind(vector).map_err(InjectionError::Wind)?;
        }
        Ok(())
    }
}
