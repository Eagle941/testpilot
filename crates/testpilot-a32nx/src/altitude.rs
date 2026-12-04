//! Pressure-altitude feedback through the simulator's geometric-altitude setter.

use std::time::Duration;

use testpilot_core::error::InitialisationError;
use testpilot_core::simulator::SimulatorAdapter;

use crate::configuration::{ramp_towards, read_simvar, validate_flight_condition_target};

/// Actual geometric altitude, distinct from pressure altitude in current weather.
pub(super) const PLANE_ALTITUDE: &str = "A:PLANE ALTITUDE";
/// Read-only standard-pressure altitude; explicitly request conversion to feet.
pub(super) const PRESSURE_ALTITUDE: &str = "A:PRESSURE ALTITUDE";

/// Pressure-altitude setpoint rate, in feet per simulator second (30,000 ft/min).
const ALTITUDE_RATE: f64 = 500.0;
/// Reduce the imposed vertical rate to zero over the final four simulator seconds.
const ALTITUDE_DECELERATION: f64 = ALTITUDE_RATE / 4.0;
/// Smooth pressure/geometric disagreement instead of following each sensor step.
const OFFSET_FILTER_SECONDS: f64 = 1.0;
/// Inclusive pressure-altitude acceptance tolerance in feet.
pub(super) const ALTITUDE_TOLERANCE: f64 = 10.0;

/// Per-run pressure-altitude ramp and the corresponding geometric correction.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) struct A32nxPressureAltitude {
    /// Final configured pressure altitude in feet.
    target: f64,
    /// Intermediate pressure-altitude setpoint in feet.
    ramped_target: f64,
    /// Timestamp of the preceding ramp update.
    time: Duration,
    /// Finite geometric altitude demand in feet for this update.
    demanded: f64,
    /// Filtered geometric-minus-pressure altitude, in feet.
    geometric_offset: f64,
    /// Pressure altitude in feet observed before any setup writes in this update.
    pub(super) observed: f64,
}

impl A32nxPressureAltitude {
    /// The ramp and actual pressure altitude have reached the repositioning seed.
    pub(super) fn ready_for_release(&self) -> bool {
        self.ramp_seconds() == 0.0 && self.is_ready(self.target)
    }
    /// Validates and observes the target's interfaces, without issuing a command.
    pub(super) fn prepare(
        simulator: &mut dyn SimulatorAdapter,
        target: f64,
        now: Duration,
        previous: Option<Self>,
    ) -> Result<Self, InitialisationError> {
        validate_flight_condition_target("pressure_altitude", target)?;
        let observed = read_simvar(simulator, PRESSURE_ALTITUDE, "feet")?;
        let plane_altitude = read_simvar(simulator, PLANE_ALTITUDE, "feet")?;
        let previous = previous.filter(|p| p.target == target);
        let elapsed = previous.map_or(Ok(Duration::ZERO), |previous| {
            now.checked_sub(previous.time)
                .ok_or(InitialisationError::ClockMovedBackwards {
                    previous: previous.time,
                    current: now,
                })
        })?;
        let ramped_target = previous.map_or(observed, |previous| {
            approach_altitude(previous.ramped_target, target, elapsed.as_secs_f64())
        });
        let measured_offset = plane_altitude - observed;
        let geometric_offset = previous.map_or(measured_offset, |previous| {
            let weight = 1.0 - (-elapsed.as_secs_f64() / OFFSET_FILTER_SECONDS).exp();
            (1.0 - weight) * previous.geometric_offset + weight * measured_offset
        });
        let demanded = ramped_target + geometric_offset;
        if !demanded.is_finite() {
            return Err(InitialisationError::InvalidAltitudeCorrection {
                plane_altitude,
                pressure_altitude: observed,
                target,
                value: demanded,
            });
        }
        // Pressure and geometric readback may arrive at different times. Limit the
        // position command too, easing against the final geometric goal rather than
        // the moving intermediate setpoint, which would slow the entire ramp.
        let demanded = if let Some(previous) = previous {
            // Bound the actual command against the same smoothed final goal.
            let remaining = (target - previous.demanded) + geometric_offset;
            if !remaining.is_finite() {
                return Err(InitialisationError::InvalidAltitudeCorrection {
                    plane_altitude,
                    pressure_altitude: observed,
                    target,
                    value: remaining,
                });
            }
            let maximum_change = approach_altitude(0.0, remaining, elapsed.as_secs_f64()).abs();
            ramp_towards(previous.demanded, demanded, maximum_change)
        } else {
            demanded
        };
        if let Some(previous) = previous
            && previous.ramped_target != target
        {
            let commanded_step = demanded - previous.demanded;
            let planned_step = ramped_target - previous.ramped_target;
            let interrupted = (target - ramped_target).abs() > 1000.0
                && planned_step.abs() > 0.5
                && (commanded_step * planned_step < 0.0
                    || commanded_step.abs() < planned_step.abs() * 0.8);
            if now.as_secs() != previous.time.as_secs()
                || elapsed > Duration::from_millis(50)
                || interrupted
            {
                println!(
                    "TESTPILOT: altitude ramp t={:.6} s dt={:.6} s pressure={observed:.2} ft plane={plane_altitude:.2} ft previous_command={:.2} ft command={demanded:.2} ft command_step={commanded_step:+.2} ft readback_minus_previous_command={:+.2} ft pressure_offset={measured_offset:+.2} ft filtered_offset={geometric_offset:+.2} ft interrupted={interrupted}",
                    now.as_secs_f64(),
                    elapsed.as_secs_f64(),
                    previous.demanded,
                    plane_altitude - previous.demanded,
                );
            }
        }
        Ok(Self {
            target,
            ramped_target,
            time: now,
            demanded,
            geometric_offset,
            observed,
        })
    }

    /// Travel allowance from the initial observed altitude, in simulator seconds.
    pub(super) fn ramp_seconds(&self) -> f64 {
        approach_seconds((self.target - self.ramped_target).abs())
    }

    /// Confirms altitude and its setpoint using the pre-write observations.
    pub(super) fn is_ready(&self, target: f64) -> bool {
        self.target == target
            && self.observed >= target - ALTITUDE_TOLERANCE
            && self.observed <= target + ALTITUDE_TOLERANCE
            && self.ramped_target >= target - ALTITUDE_TOLERANCE
            && self.ramped_target <= target + ALTITUDE_TOLERANCE
    }

    /// Applies one altitude correction; the next update obtains fresh feedback.
    pub(super) fn submit(
        &self,
        simulator: &mut dyn SimulatorAdapter,
    ) -> Result<(), InitialisationError> {
        simulator
            .write(PLANE_ALTITUDE, self.demanded, Some("feet"))
            .map_err(InitialisationError::Submit)
    }
}

/// Remaining travel time with a constant-rate segment followed by finite deceleration.
fn approach_seconds(distance: f64) -> f64 {
    let braking_distance = ALTITUDE_RATE * ALTITUDE_RATE / (2.0 * ALTITUDE_DECELERATION);
    (distance - braking_distance).max(0.0) / ALTITUDE_RATE
        + (2.0 * distance.min(braking_distance) / ALTITUDE_DECELERATION).sqrt()
}

/// Integrates the arrival profile analytically, including irregular or repeated timestamps.
fn approach_altitude(value: f64, target: f64, seconds: f64) -> f64 {
    if seconds == 0.0 || value == target {
        return value;
    }
    let remaining_seconds = (approach_seconds((target - value).abs()) - seconds).max(0.0);
    let braking_seconds = ALTITUDE_RATE / ALTITUDE_DECELERATION;
    let remaining_distance = if remaining_seconds > braking_seconds {
        ALTITUDE_RATE * (remaining_seconds - braking_seconds)
            + 0.5 * ALTITUDE_DECELERATION * braking_seconds * braking_seconds
    } else {
        0.5 * ALTITUDE_DECELERATION * remaining_seconds * remaining_seconds
    };
    target - (target - value).signum() * remaining_distance
}
