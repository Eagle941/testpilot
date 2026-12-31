# TestPilot

TestPilot is a WASM gauge that replays flight test inputs on the FlyByWire A32NX
in Microsoft Flight Simulator 2020 and records aircraft responses to CSV.

## Install and run

Requires MSFS 2020 (Microsoft Store edition), the A32NX Community package,
Docker and Windows PowerShell.

Close MSFS and run the installer from the repository root with your A32NX path.

```powershell
.\scripts\install.ps1 "C:\path\to\flybywire-aircraft-a320-neo"
```

The installer creates a separate replay aircraft and copies the
[configuration](example/replayer_config.toml) and
[scenario](example/scenario.csv) to `/work`. After A32NX updates, rerun the
installer with `-SkipExampleFiles` to preserve your files.

```text
%LOCALAPPDATA%\Packages\Microsoft.FlightSimulator_8wekyb3d8bbwe\LocalState\packages\testpilot-a32nx-replay\work
```

Load **A32NX Replay / TestPilot** and set `L:REPLAYER_ARMED` from `0` to `1`.
Each arm reloads `/work/replayer_config.toml` and the scenario. TestPilot
ignores arming changes during a run. If the flag fails to reset, hold it at `0`
for at least one idle update before rearming.

**The replay aircraft replaces native airflow whenever loaded.** Wind is calm
while idle. Unconfigured wind axes stay at zero.

## Configuration and scenario

Set `format_version = 1` and use `input_file` to select the scenario CSV. Number
injections and recordings separately from zero without gaps. Each needs a unique
`name` and a prefixed `variable`.

- Define at least one `[inject.N]`. For each input, supply `source_range` and
  `simulator_range` together or omit both to use simulator units directly. Each
  range needs two finite, increasing endpoints. TestPilot rejects samples
  outside the configured `source_range`.
- For optional `[record.N]` entries, specify `unit` only for `A:` variables,
  where it is required. Set a positive `max_sampling_rate` (Hz) or omit it to
  sample every playback frame.
- For wind, use `WIND:X` (north), `WIND:Y` (east) and `WIND:Z` (down) at most
  once each. Wind components are in m/s.
- Optional `[initialisation]` waits for all configured
  [A32NX readiness checks](crates/testpilot-a32nx/README.md) before playback.

Give each injection adjacent `<name>.time,<name>.value` CSV columns. All
timestamps and values must be finite. Each series starts at zero seconds with
strictly increasing timestamps. Only trailing pairs may be empty.

TestPilot linearly interpolates continuous inputs between timestamps, then
applies any configured scaling. Shorter series hold their final values until the
longest ends.

## Telemetry

`/work/telemetry_YYYYMMDDTHHMMSS.csv` uses the UTC playback start time. Existing
files are never overwritten.

Rows use the same time/value pairs, with recordings first and injections in
simulator units second, each in configuration order.

TestPilot samples after injection and writes a row whenever any recording is
due. Other recordings have empty pairs. Every row includes all injections.
Without recordings, TestPilot writes every playback frame.

## Development

See the [development rules](AGENTS.md), [CI checks](.github/workflows/ci.yml)
and [known limitations](CHALLENGES.md). Build the WASM module with Docker and
test manually in MSFS 2020.

```powershell
.\scripts\dev-env\run.cmd ./scripts/build-wasm.sh
```
