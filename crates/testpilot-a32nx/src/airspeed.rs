//! A32NX calibrated-airspeed setup with throttle settling before playback.
//!
//! MSFS 2020 documents AIRSPEED INDICATED in knots. The A32NX ADR maps its
//! computed airspeed to UpdateContext::indicated_airspeed in the common
//! navigation/adirs.rs implementation at aircraft revision
//! 76db0aef132fd9698fd4013e2d7239c517dd284e. Readiness uses observations from before
//! submission, since successful calculator evaluation does not prove acceptance.

use std::time::Duration;

use testpilot_core::error::InitialisationError;
use testpilot_core::simulator::SimulatorAdapter;

use crate::configuration::{ramp_towards, read_simvar, validate_flight_condition_target};
use crate::throttle::A32nxThrottles;

/// MSFS indicated airspeed used as computed CAS by the A32NX ADR.
pub(super) const CALIBRATED_AIRSPEED: &str = "A:AIRSPEED INDICATED";

/// Inclusive speed acceptance tolerance in knots.
pub(super) const SPEED_TOLERANCE: f64 = 1.0;
/// Maximum accepted pre-correction or unforced speed drift, in knots per second.
const DRIFT_TOLERANCE: f64 = 0.1;
/// Refresh the idle lever seed while the aircraft computers are inhibited.
const IDLE_REFRESH_INTERVAL: Duration = Duration::from_secs(1);
/// Average small readback oscillations without delaying recovery for two seconds.
const STABILISING_OBSERVATION_DURATION: Duration = Duration::from_secs(1);
/// Discard delayed setter readback before capturing a new drift baseline.
const SETTLING_DURATION: Duration = Duration::from_millis(500);
/// Sustained verification with fixed levers and no IAS writes.
const STABLE_DURATION: Duration = Duration::from_secs(3);
/// Maximum raw EX1 reduction rate during large speed errors.
const THROTTLE_RATE: f64 = 4096.0;
/// Maximum raw EX1 increase rate during large underspeed errors.
const THROTTLE_INCREASE_RATE: f64 = 8192.0;
/// Raw EX1 correction rate near capture, where engine lag can drive repeated overshoot.
const FINE_THROTTLE_RATE: f64 = 1024.0;
/// Speed error in knots at which the full recovery rate is available.
const FULL_RECOVERY_ERROR: f64 = 7.0;
/// Convert speed error into desired acceleration during throttle-only settling.
const SPEED_RECOVERY_SECONDS: f64 = 16.0;
/// Avoid holding maximum thrust merely to chase an unnecessarily high recovery rate.
const MAX_RECOVERY_ACCELERATION: f64 = 0.5;
/// Damping gain for lever movement still working through engine response, in kt/s per raw axis unit.
const PENDING_THRUST_GAIN: f64 = 0.0004;
/// Limit the damping term so measured drift retains authority under sustained disturbances.
const MAX_PENDING_THRUST_ACCELERATION: f64 = 1.5;
/// IAS setpoint rate in knots per simulator second.
const AIRSPEED_RATE: f64 = 5.0;
/// Intermediate IAS ceiling while configured landing gear is not yet ready.
pub(super) const GEAR_TRANSIT_SPEED: f64 = 200.0;

/// State owned only by the active airspeed setup phase.
#[derive(Debug, Clone, Copy, PartialEq)]
enum AirspeedPhase {
    /// IAS corrections while the aircraft computers are inhibited.
    Repositioning {
        /// Intermediate IAS setpoint, starting at the initial observed speed.
        ramped_target: f64,
        /// IAS setter demand corrected from actual readback.
        demanded: f64,
        /// The final IAS ramp setpoint has been prepared for submission.
        finished: bool,
    },
    /// Throttle-only feedback after release; IAS writes cannot resume.
    Stabilising {
        /// Beginning of the current stable interval with fixed levers.
        stable_since: Option<Duration>,
    },
}

/// Per-run airspeed setup with bounded observation history and prepared commands.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) struct A32nxAirspeed {
    /// Strictly positive finite demand in knots.
    target: f64,
    /// Latest update timestamp, independent of drift sampling.
    updated_at: Duration,
    /// Phase-specific ramp or verification state.
    phase: AirspeedPhase,
    /// Latest idle refresh, or beginning of the natural-flight settling/observation interval.
    sampled_at: Duration,
    /// Baseline absent until delayed setter readback has settled.
    reference_speed: Option<f64>,
    /// Latest complete unforced drift sample for diagnostics.
    last_drift: Option<f64>,
    /// Common raw demand for both throttle axes.
    throttles: A32nxThrottles,
    /// IAS command prepared for this update, absent after release.
    airspeed_command: Option<f64>,
    /// Submit the idle seed/refresh or the latest complete natural-flight correction.
    write_throttles: bool,
}

impl A32nxAirspeed {
    /// Validates the demand and captures readback before issuing any command.
    pub(super) fn prepare(
        simulator: &mut dyn SimulatorAdapter,
        target: f64,
        now: Duration,
        previous: Option<Self>,
        gear_pending: bool,
    ) -> Result<Self, InitialisationError> {
        validate_flight_condition_target("calibrated_airspeed", target)?;
        let observed = read_simvar(simulator, CALIBRATED_AIRSPEED, "knots")?;
        if observed < 0.0 {
            return Err(InitialisationError::InvalidReadback {
                variable: CALIBRATED_AIRSPEED,
                value: observed,
                reason: "airspeed must be non-negative",
            });
        }
        let goal = if gear_pending {
            target.min(GEAR_TRANSIT_SPEED)
        } else {
            target
        };
        let Some(mut control) = previous.filter(|control| control.target == target) else {
            return Ok(Self {
                target,
                updated_at: now,
                phase: AirspeedPhase::Repositioning {
                    ramped_target: observed,
                    demanded: observed,
                    finished: goal == target && observed == target,
                },
                sampled_at: now,
                reference_speed: None,
                last_drift: None,
                throttles: A32nxThrottles::new(),
                airspeed_command: Some(observed),
                write_throttles: true,
            });
        };
        let elapsed = now.checked_sub(control.updated_at).ok_or(
            InitialisationError::ClockMovedBackwards {
                previous: control.updated_at,
                current: now,
            },
        )?;
        if let AirspeedPhase::Repositioning {
            ramped_target,
            finished: false,
            ..
        } = &mut control.phase
        {
            *ramped_target =
                ramp_towards(*ramped_target, goal, AIRSPEED_RATE * elapsed.as_secs_f64());
        }
        control.updated_at = now;
        control.airspeed_command = None;
        control.write_throttles = false;
        control.advance(observed, now, elapsed, goal == target)?;
        Ok(control)
    }

    /// Prepares each IAS ramp step, or samples natural drift after settling.
    fn advance(
        &mut self,
        observed: f64,
        now: Duration,
        frame_elapsed: Duration,
        final_goal: bool,
    ) -> Result<(), InitialisationError> {
        if let AirspeedPhase::Repositioning {
            ramped_target,
            demanded,
            finished,
        } = &mut self.phase
        {
            if frame_elapsed.is_zero() {
                return Ok(());
            }
            let previous_demand = *demanded;
            let maximum_change = AIRSPEED_RATE * frame_elapsed.as_secs_f64();
            let correction = previous_demand
                + (*ramped_target - observed).clamp(-maximum_change, maximum_change);
            if !correction.is_finite() || correction < 0.0 {
                return Err(InitialisationError::InvalidAirspeedCorrection {
                    previous_demand,
                    observed,
                    target: *ramped_target,
                    value: correction,
                });
            }
            *demanded = correction;
            *finished |= final_goal && *ramped_target == self.target;
            self.airspeed_command = Some(correction);
            if now - self.sampled_at >= IDLE_REFRESH_INTERVAL {
                self.write_throttles = true;
                self.sampled_at = now;
            }
            if now.as_secs() != (now - frame_elapsed).as_secs() {
                println!(
                    "TESTPILOT: IAS ramp t={:.6} s dt={:.6} s observed={observed:.4} kt command={correction:.4} kt command_step={:+.4} kt",
                    now.as_secs_f64(),
                    frame_elapsed.as_secs_f64(),
                    correction - previous_demand,
                );
            }
            return Ok(());
        }
        let elapsed = now - self.sampled_at;
        let Some(reference) = self.reference_speed else {
            // Setter echo is not a physical observation. Establish a fresh baseline later.
            if elapsed >= SETTLING_DURATION {
                self.reference_speed = Some(observed);
                self.sampled_at = now;
            }
            return Ok(());
        };
        let within_speed =
            observed >= self.target - SPEED_TOLERANCE && observed <= self.target + SPEED_TOLERANCE;
        if elapsed < STABILISING_OBSERVATION_DURATION {
            // Check every frame; short intervals amplify small steps in drift readback.
            if !within_speed {
                self.invalidate_stability();
            }
            return Ok(());
        }
        let seconds = elapsed.as_secs_f64();
        let drift = (observed - reference) / seconds;
        let pending_acceleration = (self.throttles.pending_movement(elapsed) * PENDING_THRUST_GAIN)
            .clamp(
                -MAX_PENDING_THRUST_ACCELERATION,
                MAX_PENDING_THRUST_ACCELERATION,
            );
        let predicted_drift = drift + pending_acceleration;
        self.write_throttles = true;
        if let AirspeedPhase::Stabilising { stable_since } = &mut self.phase {
            let stable = within_speed && drift.abs() <= DRIFT_TOLERANCE;
            let increment = if stable {
                0.0
            } else {
                throttle_increment(self.target - observed, predicted_drift, seconds)
            };
            let fixed_levers = self.throttles.adjust(increment);
            if stable && fixed_levers {
                stable_since.get_or_insert(now);
            } else {
                *stable_since = None;
            }
        }
        self.reference_speed = Some(observed);
        self.last_drift = Some(drift);
        self.sampled_at = now;
        println!(
            "TESTPILOT: IAS settling t={:.6} s observed={observed:.4} kt target={:.4} kt drift={drift:+.4} kt/s predicted_drift={predicted_drift:+.4} kt/s throttles={:?}",
            now.as_secs_f64(),
            self.target,
            self.throttles,
        );
        Ok(())
    }

    /// Current unforced verification window, absent during repositioning.
    const fn stable_since(&self) -> Option<Duration> {
        match self.phase {
            AirspeedPhase::Repositioning { .. } => None,
            AirspeedPhase::Stabilising { stable_since } => stable_since,
        }
    }

    /// Restarts verification when another configured group is unsettled.
    pub(super) fn invalidate_stability(&mut self) {
        if let AirspeedPhase::Stabilising { stable_since } = &mut self.phase {
            *stable_since = None;
        }
    }

    /// Whether the terminal IAS ramp command has been prepared.
    pub(super) const fn ramp_finished(&self) -> bool {
        matches!(
            self.phase,
            AirspeedPhase::Repositioning { finished: true, .. } | AirspeedPhase::Stabilising { .. }
        )
    }

    /// Stops IAS writes before live flight controls resume. IAS setters and body
    /// acceleration are not a validated speed-hold loop during natural flight.
    pub(super) fn begin_stabilising(&mut self, now: Duration) {
        self.phase = AirspeedPhase::Stabilising { stable_since: None };
        self.reference_speed = None;
        self.last_drift = None;
        self.sampled_at = now;
        self.airspeed_command = None;
        self.write_throttles = false;
    }

    /// Initial travel allowance, including a detour through the gear transit speed.
    pub(super) fn ramp_seconds(&self, gear_pending: bool) -> f64 {
        let ramped_target = match self.phase {
            AirspeedPhase::Repositioning { ramped_target, .. } => ramped_target,
            AirspeedPhase::Stabilising { .. } => self.target,
        };
        let intermediate = if gear_pending {
            self.target.min(GEAR_TRANSIT_SPEED)
        } else {
            self.target
        };
        ((ramped_target - intermediate).abs() + (self.target - intermediate).abs()) / AIRSPEED_RATE
    }

    /// Readiness uses complete drift samples without commanding or sampling the simulator.
    pub(super) fn is_ready(&self, target: f64) -> bool {
        self.target == target
            && self
                .stable_since()
                .is_some_and(|since| self.sampled_at - since >= STABLE_DURATION)
    }

    /// Appends cached verification state without additional simulator I/O.
    pub(super) fn describe_verification(&self, output: &mut String) {
        let stable_seconds = self
            .stable_since()
            .map_or(0.0, |since| (self.sampled_at - since).as_secs_f64());
        let drift = self
            .last_drift
            .map_or_else(|| "pending".to_owned(), |drift| format!("{drift:.4} kt/s"));
        output.push_str(&format!(
            "\n  calibrated_airspeed: ready={} stable_for={stable_seconds:.3}/{:.3} s drift={drift} drift_tolerance=+/-{DRIFT_TOLERANCE:.4} kt/s sample_age={:.3} s observation_interval={:.3} s ramp_finished={} throttle_feedback={}",
            self.is_ready(self.target), STABLE_DURATION.as_secs_f64(),
            (self.updated_at - self.sampled_at).as_secs_f64(), STABILISING_OBSERVATION_DURATION.as_secs_f64(),
            self.ramp_finished(), matches!(self.phase, AirspeedPhase::Stabilising { .. }),
        ));
    }

    /// Submits the prepared lever and IAS commands, retaining observations for readiness.
    pub(super) fn submit(
        &self,
        simulator: &mut dyn SimulatorAdapter,
    ) -> Result<(), InitialisationError> {
        if self.write_throttles {
            self.throttles.submit(simulator)?;
        }
        if let Some(demanded) = self.airspeed_command {
            simulator
                .write(CALIBRATED_AIRSPEED, demanded, Some("knots"))
                .map_err(InitialisationError::Submit)?;
        }
        Ok(())
    }
}

/// Acceleration feedback with a gradual transition from capture to coarse recovery.
fn throttle_increment(speed_error: f64, predicted_drift: f64, seconds: f64) -> f64 {
    let desired_drift = (speed_error / SPEED_RECOVERY_SECONDS)
        .clamp(-MAX_RECOVERY_ACCELERATION, MAX_RECOVERY_ACCELERATION);
    let acceleration_error = desired_drift - predicted_drift;
    let (recovery_error, recovery_rate) = if acceleration_error < 0.0 {
        (speed_error.abs(), THROTTLE_RATE)
    } else {
        // Thrust increases during overspeed stay at the fine rate.
        (speed_error, THROTTLE_INCREASE_RATE)
    };
    let capture_error = 2.0 * SPEED_TOLERANCE;
    let recovery_weight =
        ((recovery_error - capture_error) / (FULL_RECOVERY_ERROR - capture_error)).clamp(0.0, 1.0);
    let rate = FINE_THROTTLE_RATE + (recovery_rate - FINE_THROTTLE_RATE) * recovery_weight;
    acceleration_error.clamp(-1.0, 1.0) * rate * seconds
}
