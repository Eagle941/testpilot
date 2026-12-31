//! Aircraft setup for a single armed run.

use std::time::Duration;

use crate::{AdapterError, Simulator};

/// Readiness of all requested initial conditions on the current frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Progress {
    /// Continue setup on the next simulator update.
    Waiting,
    /// Release temporary controls before starting playback.
    Ready,
}

/// An aircraft integration owns its setup state, deadlines and readiness checks.
pub trait Aircraft {
    /// Setup failures specific to this aircraft.
    type Error;

    /// Advance one frame using the simulator timestamp sampled by the gauge.
    fn update(
        &mut self,
        simulator: &mut dyn Simulator,
        now: Duration,
    ) -> Result<Progress, Self::Error>;

    /// Release temporary controls on handoff or cancellation. Failed releases
    /// must remain retryable without repeating successful ones.
    fn release(&mut self, simulator: &mut dyn Simulator) -> Result<(), AdapterError>;
}
