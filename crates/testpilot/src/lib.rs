//! TestPilot gauge lifecycle and composition of the replay, aircraft and MSFS crates.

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

#[cfg(target_arch = "wasm32")]
/// MSFS gauge entrypoint and event loop.
mod gauge;

/// Runtime selection of aircraft-specific setup.
mod aircraft;
/// Idle-only arming edge detection.
mod arming;
/// One prepared replay and its active phase.
mod run;
/// Host-testable gauge orchestration.
mod runtime;
pub use runtime::Runtime;
