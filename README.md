# TestPilot

WASM gauge for automated flight testing in Microsoft Flight Simulator 2020,
targeting the FlyByWire A32NX. It replays flight test sequences into the
simulator and records aircraft responses to CSV.

## How to run

Close MSFS and run the installer with the existing A32NX Community package:

```powershell
.\scripts\install.ps1 "C:\path\to\flybywire-aircraft-a320-neo"
```

The installer requires Docker and Python 3 on `PATH`. It builds the gauge,
copies [the example configuration](example/replayer_config.toml) and
[scenario](example/scenario.csv), and creates a separate sibling Community
package, `testpilot-a32nx-replay`. Select **A32NX Replay / TestPilot** before
the flight. Its panel inherits the installed A32NX cockpit and adds the replay
gauge. Rerun the installer after an A32NX update.

Use `-SkipExampleFiles` to preserve testpilot files already in the **new** work
directory, or `-WorkPath` to select the correct work directory for your MSFS
installation. Existing recordings and custom scenarios in the old A32NX work
directory remain there; copy the configuration and its referenced input files
into the new directory when migrating.

Configuration is loaded from `/work/replayer_config.toml` on every arm; relative
input paths resolve from `/work`. On Microsoft Store installations, that mount
is:

```text
%LOCALAPPDATA%\Packages\Microsoft.FlightSimulator_8wekyb3d8bbwe\LocalState\packages\testpilot-a32nx-replay\work
```

Load the aircraft, then set `L:REPLAYER_ARMED` from `0` to `1`. Loading the
gauge alone never starts playback. The replay variant supplies **calm wind**
while idle and initialising. During playback it supplies the configured wind;
unconfigured components remain zero. This replaces native airflow, including
gusts and local contributions, for the variant's entire loaded lifetime.

Optional aircraft setup waits for all configured readiness checks. Unsupported
or unidentified aircraft skip setup. Timeouts report pending parameters; waiting
produces no replay inputs or telemetry.

Arming changes during a run are ignored. Completion, failure and shutdown flush
telemetry and reset `L:REPLAYER_ARMED` to `0`. A failed run keeps telemetry from
completed frames. After cleanup you can arm again, except after an atmosphere
callback fault.

Normal A32NX flying uses native airflow once the replay gauge is unloaded. Keep
the replay gauge out of global modules and other aircraft panels.

## Configuration

The [example TOML](example/replayer_config.toml) is the starting point.
`format_version = 1` governs both configuration and scenario CSV.

- `input_file` selects the scenario.
- `inject.N` requires `name`, prefixed simulator `variable`, `source_range` and
  `simulator_range`. At least one injection is required.
- Optional `record.N` entries require `name` and prefixed `variable`. `A:`
  variables require a `unit`; other prefixes reject it. A positive
  `max_sampling_rate` in Hz limits sampling and must yield a positive,
  representable interval. Omit it to sample on every playback frame.

Indexes start at zero, are contiguous and determine processing/output order.
Logical names must be unique; simulator identifiers come from configuration,
never from CSV data. All range endpoints must be finite and strictly ordered.
Source samples outside their configured range are rejected without clamping.
Choose `simulator_range` to match the destination's operating limits. The gauge
checks for numeric overflow and trusts the range you supply.

Wind uses internal TestPilot destinations `WIND:X`, `WIND:Y`, and `WIND:Z`, in
**m/s** after range conversion. Assign each axis to at most one injection
signal. The scenario axes are earth-fixed. Positive X points north, positive Y
east, and positive Z down. Use equal source and simulator ranges when the CSV is
already in m/s. Ambient wind readback can lag commands by several frames.

Optional `[initialisation]` configures A32NX mass/balance, trim, flaps, gear,
altitude, airspeed and attitude. Omit it to skip setup; an empty table has the
same effect. See [A32NX initialisation](crates/testpilot-a32nx/README.md) for
options, units, limits and prerequisites.

## Scenario CSV

Use one header with adjacent `<name>.time,<name>.value` columns for each signal,
as in [the example](example/scenario.csv). Each pair represents explicit samples
in scenario-relative seconds, starting at zero with finite, strictly increasing
timestamps. Signals may have different timestamps and lengths on the same row.
Pairs must be populated from the first row, with only trailing empty pairs; a
time and value must both be present or both empty. Values must be within
`source_range`.

Continuous inputs are linearly interpolated using their actual timestamps, then
converted from source range `[x, y]` to simulator range `[a, b]`:

```text
simulator_value = a + (value - x) * (b - a) / (y - x)
```

Late frames consume samples until they bracket the current scenario time.
Shorter series hold their last value while other series continue. Playback ends
after all series finish.

## Telemetry

Output is written to `/work/telemetry_YYYYMMDDTHHMMSS.csv`, using host UTC
captured when entering playback, before the first running update. Existing files
are never overwritten. Host tests write beside their scenario.

Columns are adjacent `<name>.time,<name>.value` pairs: recordings first, then
injections, each in numeric configuration order. Samples use scenario-relative
seconds and are collected after input injection. Injection columns contain the
converted simulator values actually applied.

With sampling limits, rows are emitted when at least one recording is due;
non-due recordings have empty pairs. Injection pairs appear on every emitted
row. With no recordings, output contains injection pairs on every playback
frame.

## Development

See [AGENTS.md](AGENTS.md) for development rules and
[CHALLENGES.md](CHALLENGES.md) for known limits.

```sh
cargo fmt --check
cargo clippy --locked --all-targets --all-features -- -D warnings
cargo test --locked
```

Build the MSFS module with the repository's Docker environment:

```powershell
.\scripts\dev-env\run.cmd ./scripts/build-wasm.sh
```

Host tests and WASM compilation do not establish simulator compatibility, manual
testing in MSFS2020 is required.
