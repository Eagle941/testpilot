//! Automatic sidestick feedback after releasing repositioning and manual trim.
//! Airborne Normal Law operation is an operator precondition.
//!
//! Interfaces verified against A32NX ce46d9dbc7a90bd9afddc75d61c64316a6f78d0d:
//! SimConnectInterface.cpp normalises both axis events by 16384; FlyByWireInterface.cpp
//! negates them for the ELAC sidestick inputs.

use std::time::Duration;

use testpilot_core::config::InitialisationConfig;
use testpilot_core::error::InitialisationError;
use testpilot_core::simulator::SimulatorAdapter;

use crate::altitude::{ALTITUDE_TOLERANCE, AltitudeReference};
use crate::configuration::validate_interface;
use crate::orientation::{A32nxPitch, A32nxRoll};
use crate::ths::{TRIM_POSITION, read_trim_degrees};

/// Vertical-speed readback shared by setup feedback and timeout diagnostics.
pub(super) const VERTICAL_SPEED: &str = "A:VERTICAL SPEED";
/// Same sidestick events consumed by the A32NX ELAC input path.
pub(super) const STICK_EVENTS: [&str; 2] = ["K:AXIS_ELEVATOR_SET", "K:AXIS_AILERONS_SET"];
/// Inclusive vertical-speed tolerance in ft/min.
pub(super) const VS_TOLERANCE: f64 = 50.0;
/// Time reserved before the requested altitude for establishing a steady climb/descent.
pub(super) const ALTITUDE_LEAD_SECONDS: f64 = 60.0;
/// Vertical clearance above the playback target for measuring the natural flight path.
pub(super) const PITCH_PROBE_CLEARANCE: f64 = 1800.0;
/// Extra time for the pitch probe and the flight from the calculated approach altitude.
pub(super) const PITCH_APPROACH_ALLOWANCE: f64 = 120.0;
/// Required interval with neutral stick and settled trim.
const STABLE_TIME: Duration = Duration::from_secs(3);
/// Maximum automatic sidestick deflection; the output is a physical actuator demand.
const MAX_STICK: f64 = 0.2;
/// Limit changes to automatic sidestick deflection per simulator second.
const STICK_RATE: f64 = 0.2;
/// Centre the flight path before reaching the wider altitude acceptance boundary.
const ALTITUDE_CONTROL_BAND: f64 = 5.0;

/// A measured pitch approach using the same altitude reference as playback.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) struct PitchApproach {
    /// Repositioning altitude calculated from the settled altitude trend.
    pub(super) seed: f64,
    /// Expected direction of travel through the playback altitude.
    pub(super) direction: f64,
}

/// Records the altitude trend while the natural-flight readiness conditions hold.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) struct PitchProbe {
    /// First release from repositioning, used to estimate time to settle again.
    released_at: Duration,
    /// First settled altitude and its timestamp.
    baseline: Option<(Duration, f64)>,
}

impl PitchProbe {
    /// Starts one measurement after releasing the aircraft systems.
    pub(super) const fn new(released_at: Duration) -> Self {
        Self {
            released_at,
            baseline: None,
        }
    }

    /// Calculates the lead-in once the altitude trend has been sampled under steady conditions.
    pub(super) fn observe(
        &mut self,
        path: &A32nxFlightPath,
        target: f64,
        ready: bool,
    ) -> Result<Option<PitchApproach>, InitialisationError> {
        let Some(altitude) = path.altitude.filter(|_| ready) else {
            self.baseline = None;
            return Ok(None);
        };
        let (started_at, starting_altitude) = *self.baseline.get_or_insert((path.time, altitude));
        let elapsed = path.time - started_at;
        if elapsed < STABLE_TIME {
            return Ok(None);
        }
        let rate = (altitude - starting_altitude) / elapsed.as_secs_f64();
        let settling_allowance = (started_at - self.released_at).as_secs_f64() + 5.0;
        let travel = rate * settling_allowance;
        let (seed, direction) = if travel.abs() <= ALTITUDE_CONTROL_BAND {
            (target, 0.0)
        } else {
            (target - travel, rate.signum())
        };
        if !seed.is_finite() || seed <= 0.0 {
            return Err(InitialisationError::InvalidPitchApproachAltitude { target, rate, seed });
        }
        println!(
            "TESTPILOT: pitch approach rate={rate:+.2} ft/s seed={seed:.2} ft target={target:.2} ft"
        );
        Ok(Some(PitchApproach { seed, direction }))
    }
}

/// Flight-path observations and controller history for one stabilisation phase.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) struct A32nxFlightPath {
    /// Latest stabilizer position in degrees.
    trim: f64,
    /// Measured trim movement in degrees per second; absent on the first sample.
    pub(super) trim_rate: Option<f64>,
    /// Latest normalised nose-up/right-bank sidestick requests.
    sticks: [f64; 2],
    /// Observation timestamp.
    time: Duration,
    /// Start of the unforced verification interval.
    stable_since: Option<Duration>,
    /// Initial natural-flight altitude in feet and its simulator timestamp.
    reference: Option<(f64, Duration)>,
    /// Latest altitude in feet in the configured reference.
    pub(super) altitude: Option<f64>,
    /// Target altitude was crossed on this update in the demanded direction.
    crossed_altitude: bool,
}

impl A32nxFlightPath {
    /// Validates additional interfaces before any initialisation command.
    pub(super) fn validate(
        simulator: &mut dyn SimulatorAdapter,
        vertical_speed: Option<f64>,
    ) -> Result<(), InitialisationError> {
        if vertical_speed.is_some_and(|target| !target.is_finite()) {
            return Err(InitialisationError::InvalidFlightPath {
                reason: "vertical speed must be finite",
            });
        }
        validate_interface(simulator, TRIM_POSITION)?;
        if vertical_speed.is_some() {
            simulator
                .validate_read(VERTICAL_SPEED, Some("feet/minute"))
                .map_err(InitialisationError::Readback)?;
        }
        Ok(())
    }

    /// Chooses the reposition height on the approach side of the playback altitude.
    pub(super) fn reposition_altitude(
        target: f64,
        vertical_speed: f64,
    ) -> Result<f64, InitialisationError> {
        let start = target - vertical_speed * ALTITUDE_LEAD_SECONDS / 60.0;
        if !start.is_finite() || start <= 0.0 {
            return Err(InitialisationError::InvalidFlightPath {
                reason: "climb/descent lead-in must have a finite positive altitude",
            });
        }
        Ok(start)
    }

    /// Reads physical flight controls and prepares bounded sidestick feedback using simulator time.
    pub(super) fn prepare(
        simulator: &mut dyn SimulatorAdapter,
        targets: InitialisationConfig,
        (pitch, bank): (&A32nxPitch, &A32nxRoll),
        vertical_speed: Option<f64>,
        (altitude, direction): (Option<f64>, f64),
        now: Duration,
        previous: Option<Self>,
    ) -> Result<Self, InitialisationError> {
        let target_vs = targets.vertical_speed.unwrap_or(0.0);
        let altitude_target = AltitudeReference::configured(targets).map(|(_, target)| target);
        let pitch_rate = pitch.rate;
        let roll_rate = bank.rate;
        let bank = bank.observed;
        let trim = read_trim_degrees(simulator)?;
        let elapsed = previous.map_or(Ok(Duration::ZERO), |previous| {
            now.checked_sub(previous.time)
                .ok_or(InitialisationError::ClockMovedBackwards {
                    previous: previous.time,
                    current: now,
                })
        })?;
        let reference = if vertical_speed.is_some() {
            previous
                .and_then(|p| p.reference)
                .or_else(|| altitude.map(|height| (height, now)))
        } else {
            None
        };
        let (pitch_correction, longitudinal_ready, needs_capture, demanded_vs) =
            if let Some(observed) = vertical_speed {
                let reference_altitude = if target_vs == 0.0 {
                    altitude_target
                } else {
                    reference.map(|(height, time)| {
                        height + target_vs * (now - time).as_secs_f64() / 60.0
                    })
                };
                let path_error = reference_altitude
                    .zip(altitude)
                    .map_or(0.0, |(reference, altitude)| reference - altitude);
                let demanded = target_vs + (path_error * 6.0).clamp(-500.0, 500.0);
                (
                    (demanded - observed) * 0.00008,
                    (observed - target_vs).abs() <= VS_TOLERANCE
                        && path_error.abs() <= ALTITUDE_TOLERANCE,
                    path_error.abs() > ALTITUDE_CONTROL_BAND,
                    Some(demanded),
                )
            } else {
                (
                    0.025 * (pitch.target - pitch.observed),
                    pitch.is_ready(),
                    false,
                    None,
                )
            };
        let bank_target = targets.roll.unwrap_or(0.0);
        let bank_error = (bank_target - bank + 180.0).rem_euclid(360.0) - 180.0;
        let trim_rate = previous.and_then(|p| {
            if elapsed.is_zero() {
                if trim == p.trim { p.trim_rate } else { None }
            } else {
                Some((trim - p.trim) / elapsed.as_secs_f64())
            }
        });
        let near_path = longitudinal_ready && bank_error.abs() <= 0.5;
        let needs_correction = !near_path || needs_capture;
        let desired = if needs_correction {
            [
                (pitch_correction - pitch_rate * 0.04).clamp(-MAX_STICK, MAX_STICK),
                (bank_error * 0.025 - roll_rate * 0.04).clamp(-MAX_STICK, MAX_STICK),
            ]
        } else {
            [0.0; 2]
        };
        let old_sticks = previous.map_or([0.0; 2], |p| p.sticks);
        let sticks: [f64; 2] = std::array::from_fn(|i| {
            old_sticks[i]
                + (desired[i] - old_sticks[i]).clamp(
                    -STICK_RATE * elapsed.as_secs_f64(),
                    STICK_RATE * elapsed.as_secs_f64(),
                )
        });
        let steady = near_path
            && sticks.iter().all(|v| v.abs() <= 0.005)
            && trim_rate.is_some_and(|rate| rate.abs() <= 0.02);
        let stable_since = if steady {
            Some(previous.and_then(|p| p.stable_since).unwrap_or(now))
        } else {
            None
        };
        let crossed_altitude = altitude_target
            .zip(previous.and_then(|p| p.altitude))
            .zip(altitude)
            .is_some_and(|((goal, old), current)| {
                (old - goal) * direction < 0.0 && (current - goal) * direction >= 0.0
            });
        if previous.is_none_or(|previous| now.as_secs() != previous.time.as_secs()) {
            if let Some((observed, demanded)) = vertical_speed.zip(demanded_vs) {
                println!(
                    "TESTPILOT: flight path t={:.6} s altitude={altitude:?} ft vertical_speed={observed:+.1} ft/min demanded_vs={demanded:+.1} ft/min pitch={:.3} deg pitch_rate={pitch_rate:+.3} deg/s bank={bank:.3} deg sticks=({:+.4},{:+.4}) trim={trim:+.3} deg trim_rate={trim_rate:?} deg/s",
                    now.as_secs_f64(),
                    pitch.observed,
                    sticks[0],
                    sticks[1],
                );
            } else {
                println!(
                    "TESTPILOT: flight path t={:.6} s altitude={altitude:?} ft pitch_target={:.3} deg pitch={:.3} deg pitch_rate={pitch_rate:+.3} deg/s bank={bank:.3} deg sticks=({:+.4},{:+.4}) trim={trim:+.3} deg trim_rate={trim_rate:?} deg/s",
                    now.as_secs_f64(),
                    pitch.target,
                    pitch.observed,
                    sticks[0],
                    sticks[1],
                );
            }
        }
        Ok(Self {
            trim,
            trim_rate,
            sticks,
            time: now,
            stable_since,
            reference,
            altitude,
            crossed_altitude,
        })
    }

    /// Issues only the verified sidestick events; no attitude, velocity or trim setters.
    pub(super) fn submit(
        &self,
        simulator: &mut dyn SimulatorAdapter,
    ) -> Result<(), InitialisationError> {
        for (event, stick) in STICK_EVENTS.into_iter().zip(self.sticks) {
            simulator
                .write(event, (-stick * 16384.0).round(), None)
                .map_err(InitialisationError::Submit)?;
        }
        Ok(())
    }

    /// All flight-path checks have held with nearly neutral stick and settled trim for three seconds.
    pub(super) fn is_ready(&self) -> bool {
        self.stable_since
            .is_some_and(|since| self.time - since >= STABLE_TIME)
    }

    /// Level flight captures a fixed altitude; a climb/descent gates playback on arrival/crossing.
    pub(super) fn altitude_ready(&self, target: f64) -> bool {
        self.altitude.is_some_and(|current| {
            (current - target).abs() <= ALTITUDE_TOLERANCE || self.crossed_altitude
        })
    }

    /// Detects an altitude crossing that cannot be accepted after the current update.
    pub(super) fn missed_altitude(&self, target: f64, direction: f64) -> bool {
        direction != 0.0
            && !self.crossed_altitude
            && self
                .altitude
                .is_some_and(|current| (current - target) * direction > ALTITUDE_TOLERANCE)
    }
}
