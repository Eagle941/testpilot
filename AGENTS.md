# Project Instructions

## Scope

Build a WASM gauge in Rust for automated flight testing in MSFS 2020. Target the
FlyByWire A32NX, but keep the interface flexible to support other planes in the
future.

This gauge reads a TOML file called `replayer_config.toml` which contains the
plane requested configuration, the variables to control during a flight test and
the variables to record. The time series of the variables to control is included
in a CSV file called `scenario.csv`. Once these files are processed, the plane
is initialised as requested and the time series is replayed. Depending on the
plane, different initialisation options are available. This allows deterministic
and automated flight testing in MSFS. An example of the configuration files is
contained in [example/](example/).

Preserve the usage and file contracts in [README.md](README.md).

## References

- Use [msfs-rs](https://github.com/flybywiresim/msfs-rs) for simulator
  interaction.
- Use
  [A32NX source](https://github.com/flybywiresim/aircraft/tree/fs2020-master)
  for aircraft-specific interfaces.
- Use [YourControls](https://github.com/Sequal32/yourcontrols) as a starting
  point for mappings.

Verify names, units, signs, ranges and WASM API availability before implementing
mappings. Do not invent interfaces or assume external SimConnect techniques work
inside WASM.

## License

I haven't chosen the license for this repo yet.

## Codebase structure

- The folder `scripts` contains the powershell scripts to compile the gauge
  using a docker image for ease of portability in GitHub actions and installing
  the gauge in a copy of the a32nx. A copy of the plane is needed because the
  wind injection callback is always active even when replay isn't running,
  therefore it would prevent the weather system from working normally if
  installed in the base package of the a32nx.
- The folder `example` contains an example of the configuration files. Not all
  initialisation parameters may be shown in `example/replayer_config.toml`. Use
  the code in `testpilot-a32nx` and `testpilot-config` to determine the
  implemented initialisation parameters.
- The folder `crates` contains the codebase split into five crates

  - `testpilot`: It contains the entry point of the gauge with setup and
    orchestration
  - `testpilot-config`: It contains the TOML parsing, CSV streaming and input
    validation
  - `testpilot-core`: It contains the replay logic with interpolation,
    conversion and telemetry
  - `testpilot-a32nx`: It contains the customisations for the a32nx with
    aircraft detection, initialisation, controllers and readiness
  - `testpilot-msfs`: It contains the bindings to MSFS

## Coding standards

- Include unit and integration tests. Prefer lightweight fake implementations at
  genuine external I/O boundaries rather than introducing abstractions solely
  for testing.
- Run `cargo fmt`, `cargo clippy` and `cargo doc` as specified in
  `.github/workflows/ci.yml`.
- Keep unit tests in the source file they test, using `#[cfg(test)]` modules
  rather than separate `_test.rs` files. Use `tests/` outside `src/` only for
  integration tests.
- Prefer flat module structures until subdivision improves cohesion and
  readability.
- Use Rust's type system to make invalid states unrepresentable where practical.
  Prefer enums over combinations of flags representing mutually exclusive
  states.
- Avoid wrapping primitives without a clear benefit.
- Use ownership and borrowing to express resource lifetimes. Avoid unnecessary
  cloning, allocation, boxing, reference counting and interior mutability.
- Use the narrowest appropriate visibility and minimise public API surface.
- Prefer simple visibility rules: functions, types and methods should be either
  public (`pub`) or private (default visibility).
- Avoid restricted visibility specifiers such as `pub(crate)`, `pub(super)`,
  `pub(self)` and `pub(in ...)` unless necessary to preserve encapsulation.
- Do not expose implementation details merely to make them accessible from
  another module.
- Treat widespread use of restricted visibility as a potential indication of
  inappropriate module boundaries or fragmented responsibilities.
- Derive standard traits only where they are semantically appropriate and
  useful.
- Separate deterministic calculations from simulator I/O where practical and
  make side effects explicit.
- Document non-obvious invariants, units, physical assumptions and safety
  requirements of unsafe code. Avoid unsafe code unless necessary.
- Do not suppress compiler or Clippy warnings without justification.

## Maintainability and refactoring

Functional correctness is necessary but not sufficient. Every change must
preserve or improve the maintainability of the codebase.

- Understand the affected subsystem and its architectural boundaries before
  implementing changes.
- Prefer reducing total system complexity over minimising the immediate code
  change.
- Maintain clear ownership, high cohesion and low coupling between components.
- Keep a single authoritative representation of each domain concept and avoid
  duplicated business logic.
- Prefer concrete types and ordinary functions over unnecessary traits,
  wrappers, generics and indirection.
- Use abstractions only when they provide a demonstrable benefit.
- Do not introduce speculative extensibility for requirements that do not exist.
- Remove obsolete implementations, redundant abstractions and unused code rather
  than retaining them unnecessarily.
- Do not introduce workarounds to accommodate fundamentally unsuitable existing
  designs.
- Treat repeated special cases, excessive coupling, duplicated state and growing
  interface complexity as indications that refactoring may be necessary.
- Perform local refactoring where it directly improves the requested change.
- Identify and propose larger subsystem or architectural refactoring when
  justified, explaining the underlying problem, expected benefits, risks and
  migration strategy.
- Preserve observable behaviour during refactoring unless explicitly instructed
  otherwise.

Do not assume existing architectural decisions are correct merely because they
are already implemented. Consider whether the existing architecture remains
appropriate as requirements evolve.

For substantial refactoring, obtain approval of the proposed scope before
implementation, establish a behavioural baseline, define verifiable acceptance
criteria and migrate in independently verifiable stages. Separate intentional
behavioural changes from refactoring. Do not merely relocate complexity behind
new abstractions.

## Architectural boundaries

- `testpilot-config` must remain independent of simulator bindings, aircraft
  implementations and runtime orchestration. It owns file parsing and structural
  validation, not aircraft readiness or aircraft-specific physical limits.
- `testpilot-core` must remain independent of specific aircraft, MSFS SDK
  interfaces and gauge lifecycle management.
- Aircraft-specific behaviour, physical limits, controllers and readiness belong
  to the corresponding aircraft crate.
- Direct MSFS SDK interaction and unsafe simulator bindings belong to
  `testpilot-msfs`, except where required by the gauge entry point.
- Only `testpilot` coordinates the complete application lifecycle. Lower-level
  crates must not depend on it. Adding an aircraft must not require changes to
  the replay engine.
- Do not move functionality into a shared crate merely to make it accessible
  from multiple components. Shared functionality must have a coherent
  architectural responsibility.
- Do not edit markdown files.

## Architecture and execution

- Keep parsing, scheduling, interpolation and serialization
  simulator-independent and testable on the host. Keep simulator I/O behind a
  small adapter; put aircraft specific detection, commands and readback in a
  separate component.
- Read simulator time once per frame. Process only the phase active at the start
  of an update; newly entered phases advance on the following update.
- Stream scenarios and telemetry with bounded memory and no application-defined
  duration/sample limit. Do not load entire files or retain complete recordings.
  Memory consumption must not grow with scenario duration for a fixed signal
  configuration. Avoid blocking waits, unnecessary file I/O and hot-path
  allocations where practical. Minimise per-frame work and avoid unnecessary
  loops. Preserve required replay catch-up behaviour and assess the cost of
  large simulator-time advances.
- Drive playback from simulator callbacks and elapsed simulator time, using
  explicit timestamps and irregular-interval interpolation. Never use wall-clock
  time or callback counts to advance playback. Never interpolate discrete
  controls. Ignore paused time.
- Read simulator identifiers only from trusted configuration. Reject malformed
  or non-finite data and samples outside `source_range`. Never clamp inputs.
  Trust the operator's choice of `simulator_range` for replay inputs and check
  for numeric overflow. Keep physical limits for initialisation in the aircraft
  crate. Validate interfaces where possible. Validate configuration during
  preparation and streamed data as it is consumed. Do not assume that preparing
  a scenario validates the unread portion of a CSV file.
- Preserve explicit arming and the idle/initialising/running lifecycle. Check
  arming edges only while idle; active runs ignore arming changes. All runs pass
  through initialisation before playback. Supported aircraft must satisfy all
  configured readiness checks before the deadline; unsupported aircraft skip
  setup. Only configured initialisation groups may be commanded and read back.
- Hold the first configured wind vector throughout initialisation. Start the
  replay clock, other scenario inputs and telemetry sampling together at
  playback time zero. Clear wind when the run ends or fails.
- Attempt all applicable cleanup operations independently. Retain ownership
  information for temporary aircraft controls whose release failed and keep
  failed releases retryable. Do not accept another replay while outstanding
  cleanup could interfere with it. Make cleanup idempotent where practical.
- Keep the gauge alive after run failures and await event-stream closure before
  returning on shutdown or setup failure. An atmosphere callback fault disables
  all replay until module unload, including scenarios without wind. Continue
  retrying outstanding cleanup without polling for arming edges.
- Reopen the configuration and scenario files for each replay so they may be
  changed while the gauge is loaded. Continue streaming scenario data during
  playback.
- Input override requires a verified A32NX-compatible bypass; competing input
  events do not establish control ownership. Autopilot setup remains an operator
  precondition. Do not change autopilot modes or restore prior control
  positions.

## Errors and validation

- Return concrete `thiserror` enums. Use `#[from]` and `?` for direct
  conversions. Use `anyhow::Error` only at orchestration boundaries; do not use
  `anyhow!`, `bail!`, `Context` or `with_context`, or wrap an error in the same
  enum merely to add context.
- Avoid redundant error layers that contribute no diagnostic value.
- Do not use `unwrap`, `expect`, `todo!()` or panics for recoverable runtime
  failures. Report errors through the simulator's available logging facilities.
- Use host tests with a fake simulator for parsing, irregular interpolation and
  boundaries, conversions, bounded streaming, telemetry, lifecycle and failure
  cleanup.
- For substantial changes to streaming or frame processing, verify bounded
  memory and assess per-frame execution costs.
- Simulator changes require a WASM build and documented manual validation
  against stated MSFS/A32NX versions. Host tests or compilation alone do not
  prove compatibility.
- Keep changes focused. Add dependencies only when they materially simplify the
  code and work on the required WASM target; pin integration revisions for
  reproducibility.

## Documentation

README covers purpose, setup and public data/behavior contracts. AGENTS covers
enduring development rules. Code and tests describe implementation details. Keep
README files brief and avoid duplicating aircraft-specific documentation. Update
them only when users need new instructions for setup, configuration or file
contracts. Routine fixes, refactors, renames and controller tuning require no
Markdown updates. Keep algorithm and diagnostic details in code and tests;
report validation in task results. Do not add private API inventories or
per-change histories.

Update AGENTS.md when enduring architectural responsibilities, invariants or
engineering rules change. Do not update it merely to describe the current
implementation.

## Completion criteria

Before considering a task complete:

- Verify that the requested behaviour is implemented correctly.
- Verify that architectural boundaries and invariants remain satisfied. For
  substantial refactoring, demonstrate that the original structural problems
  have been eliminated.
- Review the complete diff for unnecessary complexity, duplicated logic,
  redundant abstractions and unintended behavioural changes.
- Remove obsolete code introduced or superseded by the change.
- Run the applicable formatting, linting, documentation, build and test checks.
- Report verification results, unresolved issues and any checks that could not
  be performed.
- Identify significant architectural weaknesses discovered during
  implementation, even when addressing them is outside the current task's scope.

Passing compilation and tests alone does not establish that an implementation is
maintainable.

@RTK.md
