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

use crate::altitude::ALTITUDE_TOLERANCE;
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
/// Required interval with neutral stick and settled trim.
const STABLE_TIME: Duration = Duration::from_secs(3);
/// Maximum automatic sidestick deflection; the output is a physical actuator demand.
const MAX_STICK: f64 = 0.2;
/// Limit changes to automatic sidestick deflection per simulator second.
const STICK_RATE: f64 = 0.2;
/// Centre the flight path before reaching the wider altitude acceptance boundary.
const ALTITUDE_CONTROL_BAND: f64 = 5.0;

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
    /// Initial natural-flight pressure altitude in feet and its simulator timestamp.
    reference: Option<(f64, Duration)>,
    /// Latest pressure altitude in feet.
    pub(super) altitude: Option<f64>,
    /// Target altitude was crossed on this update in the demanded direction.
    crossed_altitude: bool,
}

impl A32nxFlightPath {
    /// Validates additional interfaces before any initialisation command.
    pub(super) fn validate(
        simulator: &mut dyn SimulatorAdapter,
        target: f64,
    ) -> Result<(), InitialisationError> {
        if !target.is_finite() {
            return Err(InitialisationError::InvalidFlightPath {
                reason: "vertical speed must be finite",
            });
        }
        validate_interface(simulator, TRIM_POSITION)?;
        simulator
            .validate_read(VERTICAL_SPEED, Some("feet/minute"))
            .map_err(InitialisationError::Readback)
    }

    /// Chooses the reposition height on the approach side of the playback altitude.
    pub(super) fn reposition_altitude(
        target: f64,
        vertical_speed: f64,
    ) -> Result<f64, InitialisationError> {
        let start = target - vertical_speed * ALTITUDE_LEAD_SECONDS / 60.0;
        if !start.is_finite() || start <= 0.0 {
            return Err(InitialisationError::InvalidFlightPath {
                reason: "climb/descent lead-in must have a finite positive pressure altitude",
            });
        }
        Ok(start)
    }

    /// Reads physical flight controls and prepares bounded sidestick feedback using simulator time.
    pub(super) fn prepare(
        simulator: &mut dyn SimulatorAdapter,
        targets: InitialisationConfig,
        (pitch, bank): (&A32nxPitch, &A32nxRoll),
        observed: f64,
        altitude: Option<f64>,
        now: Duration,
        previous: Option<Self>,
    ) -> Result<Self, InitialisationError> {
        let target = targets.vertical_speed.unwrap_or(0.0);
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
        let reference = previous
            .and_then(|p| p.reference)
            .or_else(|| altitude.map(|height| (height, now)));
        let reference_altitude = if target == 0.0 {
            targets.pressure_altitude
        } else {
            reference.map(|(height, time)| height + target * (now - time).as_secs_f64() / 60.0)
        };
        let path_error = reference_altitude
            .zip(altitude)
            .map_or(0.0, |(reference, altitude)| reference - altitude);
        let demanded_vs = target + (path_error * 6.0).clamp(-500.0, 500.0);
        let bank_target = targets.roll.unwrap_or(0.0);
        let bank_error = (bank_target - bank + 180.0).rem_euclid(360.0) - 180.0;
        let trim_rate = previous.and_then(|p| {
            if elapsed.is_zero() {
                if trim == p.trim { p.trim_rate } else { None }
            } else {
                Some((trim - p.trim) / elapsed.as_secs_f64())
            }
        });
        let near_path = (observed - target).abs() <= VS_TOLERANCE
            && path_error.abs() <= ALTITUDE_TOLERANCE
            && bank_error.abs() <= 0.5;
        let needs_correction = !near_path || path_error.abs() > ALTITUDE_CONTROL_BAND;
        let desired = if needs_correction {
            [
                ((demanded_vs - observed) * 0.00008 - pitch_rate * 0.04)
                    .clamp(-MAX_STICK, MAX_STICK),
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
        let crossed_altitude = targets
            .pressure_altitude
            .zip(previous.and_then(|p| p.altitude))
            .zip(altitude)
            .is_some_and(|((goal, old), current)| {
                (old - goal) * target < 0.0 && (current - goal) * target >= 0.0
            });
        if previous.is_none_or(|previous| now.as_secs() != previous.time.as_secs()) {
            println!(
                "TESTPILOT: flight path t={:.6} s altitude={altitude:?} ft vertical_speed={observed:+.1} ft/min demanded_vs={demanded_vs:+.1} ft/min pitch={:.3} deg pitch_rate={pitch_rate:+.3} deg/s bank={bank:.3} deg sticks=({:+.4},{:+.4}) trim={trim:+.3} deg trim_rate={trim_rate:?} deg/s",
                now.as_secs_f64(),
                pitch.observed,
                sticks[0],
                sticks[1],
            );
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
    pub(super) fn missed_altitude(&self, target: f64, vertical_speed: f64) -> bool {
        vertical_speed != 0.0
            && !self.crossed_altitude
            && self.altitude.is_some_and(|current| {
                (current - target) * vertical_speed.signum() > ALTITUDE_TOLERANCE
            })
    }
}
