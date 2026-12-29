# A32NX initialisation

Add an optional `[initialisation]` table to `/work/replayer_config.toml`. See
the [project README](../../README.md) for installation, arming and file formats.

```toml
[initialisation]
zfw = 60000.0
gw = 65000.0
gwcg = 25.0
ths = 1.0
flaps = 2
landing_gear = "down"
geometric_height = 10000.0
calibrated_airspeed = 250.0
vertical_speed = 0.0
roll = 0.0
```

## Configuration

| Field                 | Meaning                                                           | Accepted values                                       |
| --------------------- | ----------------------------------------------------------------- | ----------------------------------------------------- |
| `zfw`                 | Zero-fuel weight, kg                                              | 42,500–64,300                                         |
| `gw`                  | Gross weight, kg                                                  | At least `zfw`, at most 79,000                        |
| `gwcg`                | Gross-weight CG, percent MAC                                      | Achievable by the loading model                       |
| `ths`                 | Initial stabilizer position, degrees                              | −4 to 13.5                                            |
| `flaps`               | Lever detent                                                      | Integer 0 (UP) to 4 (FULL)                            |
| `landing_gear`        | Gear demand                                                       | `"up"` or `"down"`                                    |
| `pressure_altitude`   | Pressure altitude at playback start, ft                           | Strictly positive                                     |
| `geometric_height`    | Height above the surface below the aircraft at playback start, ft | Strictly positive                                     |
| `calibrated_airspeed` | Calibrated airspeed, kt                                           | Strictly positive                                     |
| `vertical_speed`      | Vertical speed, ft/min, positive climb                            | Any finite value; defaults to 0 when pitch is omitted |
| `pitch`               | Pitch attitude, degrees, positive nose up                         | −90 to 90                                             |
| `roll`                | Roll, degrees, positive right wing down                           | −180 to 180                                           |

All numeric values must be finite and bounds are inclusive. Supply `zfw`, `gw`
and `gwcg` together or omit all three. Choose at most one altitude field and at
most one of `pitch` and `vertical_speed`. Flight setup defaults omitted roll to
0 degrees. Vertical-speed setup seeds pitch at 0 degrees and uses vertical-speed
feedback after repositioning. Pitch setup seeds the requested attitude and uses
pitch feedback after repositioning. THS is a reposition seed during flight
setup. Unknown fields and invalid values are rejected. An empty table behaves as
an omitted section.

## Setup behaviour

Setup requests instant passenger, cargo and fuel loading; unreachable
combinations fail. It waits for all configured groups to be ready before
playback. The deadline includes planned altitude/speed travel and a settling
allowance, measured from arming. Timeout errors list the parameters still
pending.

Altitude and speed approach their targets gradually, easing into the final
altitude. Once the ramps finish, direct altitude, attitude, angular-rate, IAS
and trim writes stop before natural-flight stabilisation. Automatic sidestick
and thrust feedback establish the requested flight conditions while the flight
controls trim naturally. Playback requires three seconds of unforced stability
with settled trim and nearly neutral stick. Setup commands stop before playback;
flight conditions are not held during playback.

With a nonzero `vertical_speed`, setup starts 60 seconds of vertical travel
before the requested playback altitude. Playback waits for arrival within 10 ft
or a crossing. Passing it before settling fails the run.

Pitch must settle within 0.5° with a pitch rate within 0.1°/s. When pitch and an
altitude are configured together, setup first establishes the requested pitch
and airspeed at a staging altitude. It then uses the measured rate of altitude
change to calculate a starting point for the approach to the playback altitude.
Playback waits for arrival within 10 ft or a crossing with all targets settled.
Passing the target before settling or contacting the ground during pitch
stabilisation fails the run.

With `geometric_height`, altitude is measured above the surface below the
aircraft.

`L:A32NX_IS_READY` is set to `0` before setup commands and to `1` when the
altitude and speed ramps finish, before stability verification. Shutdown, failure
and timeout also restore `1`; failed restoration is retried before another run.

Flap readiness confirms stopped flap/slat motion, not the requested physical
configuration. Lever 1 permits automatic CONF 1/1+F selection. Gear readiness
requires the requested locks and closed doors. Retraction also requires airborne
readback and IAS/Mach within 220 kt/M0.54; extension requires 250 kt/M0.60 or
less. With speed setup, its intermediate goal is at most 200 kt while gear is
pending. Gear-down targets above 280 kt are rejected. See the
[published A32NX limits](https://docs.flybywiresim.com/pilots-corner/a32nx/a32nx-briefing/limitations/).

## Prerequisites and validation

Provide electrical/hydraulic power, running engines and the required autopilot
setup. Flight-path stabilisation assumes the aircraft is airborne in Normal Law.
Initialisation supplies sidestick and thrust commands automatically; avoid
competing hardware or cockpit axis inputs. Speed setup uses the standard A32NX
idle mapping; custom idle calibrations are unsupported. Autopilot modes and
autothrust state are neither checked nor changed.

Manual MSFS 2020 validation and controller tuning remain pending. Record the
MSFS build, A32NX version and configuration; verify repositioning, speed
recovery, attitude/gear behaviour and cleanup on completion, failure and
shutdown. Host tests and WASM compilation alone do not establish simulator
compatibility.
