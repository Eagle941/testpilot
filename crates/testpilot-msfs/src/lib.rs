//! MSFS simulator I/O backed by the WASM SDK and legacy calculator code.

#![cfg(any(target_arch = "wasm32", test))]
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

mod error;
#[cfg(target_arch = "wasm32")]
mod sdk;
mod simulator;
mod wind;

use error::SimulatorError;
#[cfg(target_arch = "wasm32")]
pub use {error::CallbackError, sdk::MsfsSimulator, wind::atmosphere_fault};
