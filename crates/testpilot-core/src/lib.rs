//! Simulator-independent playback, telemetry and integration contracts.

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

mod aircraft;
/// Sequential time/value bracketing.
mod cursor;
mod injection;
/// Linear interpolation and unit conversion.
mod interpolation;
mod playback;
/// Streaming CSV output.
mod recording;
/// Frame-based signal sampling.
mod sampling;
mod simulator;
mod telemetry;

pub use aircraft::{Aircraft, Progress};
pub use injection::InjectionError;
pub use playback::{Playback, PlaybackError, PlaybackFrame, PlaybackStep};
pub use recording::RecordingError;
pub use simulator::{AdapterError, Simulator};
pub use telemetry::{Telemetry, TelemetryError};
