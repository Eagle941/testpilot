//! Altitude feedback through the simulator's geometric-altitude setter.

use std::time::Duration;

use crate::InitialisationError;
use testpilot_config::Altitude;
use testpilot_core::Simulator;

use crate::configuration::{ramp_towards, read_simvar, validate_flight_condition_target};

/// Actual geometric altitude, distinct from pressure altitude in current weather.
pub const PLANE_ALTITUDE: &str = "A:PLANE ALTITUDE";
/// Height above the surface directly below the aircraft.
pub const PLANE_ALT_ABOVE_GROUND: &str = "A:PLANE ALT ABOVE GROUND";
/// Read-only standard-pressure altitude; explicitly request conversion to feet.
pub const PRESSURE_ALTITUDE: &str = "A:PRESSURE ALTITUDE";

/// Altitude setpoint rate, in feet per simulator second (30,000 ft/min).
const ALTITUDE_RATE: f64 = 500.0;
/// Reduce the imposed vertical rate to zero over the final four simulator seconds.
const ALTITUDE_DECELERATION: f64 = ALTITUDE_RATE / 4.0;
/// Smooth pressure/geometric disagreement instead of following each sensor step.
const OFFSET_FILTER_SECONDS: f64 = 1.0;
/// Inclusive altitude acceptance tolerance in feet.
pub const ALTITUDE_TOLERANCE: f64 = 10.0;

/// Altitude reference selected by the initialisation config.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AltitudeReference {
    /// Standard-pressure altitude.
    Pressure,
    /// Geometric height above ground.
    Geometric,
}

impl AltitudeReference {
    /// Selects the altitude target from a validated configuration.
    pub fn configured(altitude: Option<Altitude>) -> Option<(Self, f64)> {
        altitude.map(|altitude| match altitude {
            Altitude::Pressure(v) => (Self::Pressure, v),
            Altitude::Geometric(v) => (Self::Geometric, v),
        })
    }

    /// Sample the configured reference directly, without running the ramp.
    pub fn describe(self, simulator: &mut dyn Simulator, target: f64, output: &mut String) {
        crate::configuration::describe_deviation(
            output,
            self.field(),
            target,
            read_simvar(simulator, self.variable(), "feet"),
            ALTITUDE_TOLERANCE,
            "feet",
        );
    }

    /// TOML field name used in readiness and error reporting.
    pub const fn field(self) -> &'static str {
        match self {
            Self::Pressure => "pressure_altitude",
            Self::Geometric => "geometric_height",
        }
    }

    /// Simulator variable supplying the altitude observation.
    const fn variable(self) -> &'static str {
        match self {
            Self::Pressure => PRESSURE_ALTITUDE,
            Self::Geometric => PLANE_ALT_ABOVE_GROUND,
        }
    }
}

/// Simultaneous altitude measurements in feet, before any repositioning.
#[derive(Debug)]
struct AltitudeSample {
    /// Current altitude in the requested reference.
    observed: f64,
    /// Geometric altitude used by the simulator setter.
    plane_altitude: f64,
}

impl AltitudeSample {
    /// Read only the selected reference and its geometric counterpart.
    fn observe(
        simulator: &mut dyn Simulator,
        reference: AltitudeReference,
    ) -> Result<Self, InitialisationError> {
        Ok(Self {
            observed: read_simvar(simulator, reference.variable(), "feet")?,
            plane_altitude: read_simvar(simulator, PLANE_ALTITUDE, "feet")?,
        })
    }
}

/// Per-run altitude ramp and the geometric demand sent to the simulator.
#[derive(Debug)]
pub struct A32nxAltitude {
    /// Final reposition altitude in feet.
    target: f64,
    /// Intermediate setpoint in feet in the selected reference.
    ramped_target: f64,
    /// Timestamp of the preceding ramp update.
    time: Duration,
    /// Finite geometric altitude demand in feet for this update.
    demanded: f64,
    /// Offset from the selected reference to plane altitude, in feet.
    geometric_offset: f64,
    /// Altitude in feet observed before any setup writes in this update.
    pub observed: f64,
}

impl A32nxAltitude {
    /// The ramp and actual altitude have reached the repositioning seed.
    pub fn ready_for_release(&self) -> bool {
        self.ramp_seconds() == 0.0 && self.is_ready(self.target)
    }

    /// Validates and observes the target's interfaces, without issuing a command.
    pub fn prepare(
        simulator: &mut dyn Simulator,
        reference: AltitudeReference,
        target: f64,
        now: Duration,
        previous: Option<&Self>,
    ) -> Result<Self, InitialisationError> {
        if previous.is_none() {
            validate_flight_condition_target(reference.field(), target)?;
        }
        let sample = AltitudeSample::observe(simulator, reference)?;
        let next = Self::advance(&sample, reference, target, now, previous)?;
        if let Some(previous) = previous
            && previous.ramped_target != target
        {
            next.log_step(previous, &sample, reference);
        }
        Ok(next)
    }

    /// Calculate the ramp and pressure correction from pre-command observations.
    fn advance(
        sample: &AltitudeSample,
        reference: AltitudeReference,
        target: f64,
        now: Duration,
        previous: Option<&Self>,
    ) -> Result<Self, InitialisationError> {
        let AltitudeSample {
            observed,
            plane_altitude,
        } = *sample;
        let elapsed = previous.map_or(Duration::ZERO, |p| now - p.time);
        let ramped_target = previous.map_or(observed, |previous| {
            approach_altitude(previous.ramped_target, target, elapsed.as_secs_f64())
        });
        // In geometric mode the difference is the elevation of the surface below.
        let measured_offset = plane_altitude - observed;
        let geometric_offset = match (reference, previous) {
            (AltitudeReference::Pressure, Some(previous)) => {
                let weight = 1.0 - (-elapsed.as_secs_f64() / OFFSET_FILTER_SECONDS).exp();
                (1.0 - weight) * previous.geometric_offset + weight * measured_offset
            }
            _ => measured_offset,
        };
        let invalid_correction = |value| match reference {
            AltitudeReference::Pressure => InitialisationError::InvalidAltitudeCorrection {
                plane_altitude,
                pressure_altitude: observed,
                target,
                value,
            },
            AltitudeReference::Geometric => InitialisationError::InvalidGeometricHeightDemand {
                plane_altitude,
                observed,
                target,
                value,
            },
        };
        let demanded = ramped_target + geometric_offset;
        if !demanded.is_finite() {
            return Err(invalid_correction(demanded));
        }
        // Bound changes from the ramp and the changing offset against the final goal.
        let demanded = if let Some(previous) = previous {
            let remaining = (target - previous.demanded) + geometric_offset;
            if !remaining.is_finite() {
                return Err(invalid_correction(remaining));
            }
            let maximum_change = approach_altitude(0.0, remaining, elapsed.as_secs_f64()).abs();
            ramp_towards(previous.demanded, demanded, maximum_change)
        } else {
            demanded
        };
        Ok(Self {
            target,
            ramped_target,
            time: now,
            demanded,
            geometric_offset,
            observed,
        })
    }

    /// Log interruptions and slower frames without affecting the ramp.
    fn log_step(&self, previous: &Self, sample: &AltitudeSample, reference: AltitudeReference) {
        let Self {
            demanded,
            ramped_target,
            target,
            time: now,
            geometric_offset,
            observed,
            ..
        } = *self;
        let elapsed = now - previous.time;
        let plane_altitude = sample.plane_altitude;
        let measured_offset = plane_altitude - observed;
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
                "TESTPILOT: altitude ramp t={:.6} s dt={:.6} s {}={observed:.2} ft plane={plane_altitude:.2} ft previous_command={:.2} ft command={demanded:.2} ft command_step={commanded_step:+.2} ft readback_minus_previous_command={:+.2} ft measured_offset={measured_offset:+.2} ft applied_offset={geometric_offset:+.2} ft interrupted={interrupted}",
                now.as_secs_f64(),
                elapsed.as_secs_f64(),
                reference.field(),
                previous.demanded,
                plane_altitude - previous.demanded,
            );
        }
    }

    /// Travel allowance from the initial observed altitude, in simulator seconds.
    pub fn ramp_seconds(&self) -> f64 {
        approach_seconds((self.target - self.ramped_target).abs())
    }

    /// Confirms altitude and its setpoint using the pre-write observations.
    pub fn is_ready(&self, target: f64) -> bool {
        self.target == target
            && self.observed >= target - ALTITUDE_TOLERANCE
            && self.observed <= target + ALTITUDE_TOLERANCE
            && self.ramped_target >= target - ALTITUDE_TOLERANCE
            && self.ramped_target <= target + ALTITUDE_TOLERANCE
    }

    /// Applies one altitude correction; the next update obtains fresh feedback.
    pub fn submit(&self, simulator: &mut dyn Simulator) -> Result<(), InitialisationError> {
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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Setup;
    use crate::testing::*;
    use testpilot_config::InitialisationConfig;
    use testpilot_core::{Aircraft, Progress};

    #[test]
    fn altitude_arrival_eases_to_zero_in_both_directions_without_overshoot() {
        for (initial, target) in [(1000.0, 6000.0), (6000.0, 1000.0)] {
            let mut previous = None;
            let mut actual = initial;
            let mut last_time = 0.0;
            let mut last_rate = 500.0;
            for elapsed in [
                0.0, 0.017, 0.1, 0.1, 1.0, 7.9, 8.0, 9.0, 10.0, 11.0, 11.9, 11.99, 12.0, 12.1,
            ] {
                let sample = AltitudeSample {
                    observed: actual,
                    plane_altitude: actual + 300.0,
                };
                let control = A32nxAltitude::advance(
                    &sample,
                    AltitudeReference::Pressure,
                    target,
                    duration(100.0 + elapsed),
                    previous.as_ref(),
                )
                .unwrap();
                let command = control.demanded - 300.0;
                let distance = if elapsed <= 8.0 {
                    500.0 * elapsed
                } else {
                    5000.0 - 62.5 * (12.0_f64 - elapsed).max(0.0).powi(2)
                };
                let expected = initial + (target - initial).signum() * distance;
                assert!(
                    (command - expected).abs() < 1e-7,
                    "t={elapsed}: {command} != {expected}"
                );
                assert!((initial.min(target)..=initial.max(target)).contains(&command));
                if elapsed > last_time {
                    let rate = (command - actual).abs() / (elapsed - last_time);
                    assert!(rate <= 500.0 + 1e-7);
                    if last_time >= 8.0 {
                        assert!(rate <= last_rate + 1e-7);
                    }
                    last_rate = rate;
                } else {
                    assert_eq!(command, actual);
                }
                if elapsed == 0.0 {
                    assert!((control.ramp_seconds() - 12.0).abs() < 1e-8);
                }
                if elapsed == 12.1 {
                    assert!(control.ready_for_release());
                    assert!(last_rate < 1.0);
                }
                last_time = elapsed;
                actual = command;
                previous = Some(control);
            }
        }
    }

    #[test]
    fn pressure_readback_spikes_cannot_reverse_or_interrupt_the_mid_altitude_ramp() {
        for direction in [1.0, -1.0] {
            let initial = if direction > 0.0 { 11800.0 } else { 15000.0 };
            let target = if direction > 0.0 { 31089.0 } else { 1000.0 };
            let mut geometric = initial + 500.0;
            let mut previous = None;
            let dt = 1.0 / 60.0;
            for frame in 0..=420 {
                // Exercise the 12,000--14,000 ft region with alternating pressure noise
                // and short spikes; geometric position follows its preceding command.
                let noise = if frame == 0 {
                    0.0
                } else if frame % 53 == 0 {
                    direction * 30.0
                } else if frame % 2 == 0 {
                    14.0
                } else {
                    -14.0
                };
                let sample = AltitudeSample {
                    observed: geometric - 500.0 + noise,
                    plane_altitude: geometric,
                };
                let control = A32nxAltitude::advance(
                    &sample,
                    AltitudeReference::Pressure,
                    target,
                    duration(100.0 + f64::from(frame) * dt),
                    previous.as_ref(),
                )
                .unwrap();
                let demand = control.demanded;
                if frame > 0 {
                    let advance = direction * (demand - geometric);
                    assert!(
                        (450.0 * dt..=500.0 * dt + 1e-6).contains(&advance),
                        "pressure noise disrupted travel at frame {frame}: step={advance}, direction={direction}"
                    );
                }
                geometric = demand;
                previous = Some(control);
            }
        }
    }

    #[test]
    fn smoothing_pressure_feedback_does_not_hide_an_unready_raw_altitude() {
        let mut simulator = flight_simulator();
        let target = 13000.0;
        simulator.set_reads(PRESSURE_ALTITUDE, [target]);
        simulator.set_reads(PLANE_ALTITUDE, [target + 500.0]);
        let initial = A32nxAltitude::prepare(
            &mut simulator,
            AltitudeReference::Pressure,
            target,
            duration(100.0),
            None,
        )
        .unwrap();
        assert!(initial.ready_for_release());
        simulator.set_reads(PRESSURE_ALTITUDE, [target + 25.0]);
        simulator.set_reads(PLANE_ALTITUDE, [target + 500.0]);
        let control = A32nxAltitude::prepare(
            &mut simulator,
            AltitudeReference::Pressure,
            target,
            duration(100.017),
            Some(&initial),
        )
        .unwrap();
        simulator.clear_operations();
        control.submit(&mut simulator).unwrap();
        assert!((last_write(&simulator, PLANE_ALTITUDE) - (target + 500.0)).abs() < 1.0);
        assert_eq!(control.observed, target + 25.0);
        assert!(!control.ready_for_release());
    }

    #[test]
    fn altitude_ramps_in_both_directions_using_irregular_elapsed_simulator_time() {
        for (initial, target) in [(1000.0, 2000.0), (2000.0, 1000.0)] {
            let mut simulator = flight_simulator();
            let targets = InitialisationConfig {
                altitude: Some(Altitude::Pressure(target)),
                ..InitialisationConfig::default()
            };
            let mut aircraft = Setup::new(targets, duration(100.0));
            let mut actual = initial;
            for elapsed in [
                0.0, 0.017, 0.1, 0.1, 0.65, 0.9, 1.0, 1.6, 2.0, 2.6, 4.0, 4.1,
            ] {
                simulator.set_reads(PRESSURE_ALTITUDE, [actual]);
                simulator.set_reads(PLANE_ALTITUDE, [actual + 300.0]);
                simulator.clear_operations();
                aircraft
                    .update(&mut simulator, duration(100.0 + elapsed))
                    .unwrap();
                let demand = last_write(&simulator, PLANE_ALTITUDE);
                let travelled = 1000.0 - 62.5 * (4.0_f64 - elapsed).max(0.0).powi(2);
                let expected = initial + (target - initial).signum() * travelled;
                assert!((demand - (expected + 300.0)).abs() < 1e-8);
                actual = demand - 300.0;
            }
            assert!((actual - target).abs() < 1e-8);
            assert_eq!(
                last_write(&simulator, crate::overrides::AIRCRAFT_READY),
                1.0
            );
        }
    }

    #[test]
    fn altitude_position_commands_advance_evenly_with_delayed_pressure_readback() {
        for (initial, target) in [(1000.0, 6000.0), (10000.0, 5000.0)] {
            let mut simulator = flight_simulator();
            let targets = InitialisationConfig {
                altitude: Some(Altitude::Pressure(target)),
                ..InitialisationConfig::default()
            };
            let mut aircraft = Setup::new(targets, duration(100.0));
            let mut geometric = initial + 300.0;
            let mut pressure = initial;
            for elapsed in [
                0.0, 0.017, 0.05, 0.1, 0.1, 0.2, 0.217, 0.25, 0.3, 0.4, 0.4, 0.5, 0.7, 1.0, 1.017,
            ] {
                simulator.set_reads(PRESSURE_ALTITUDE, [pressure]);
                simulator.set_reads(PLANE_ALTITUDE, [geometric]);
                simulator.clear_operations();
                aircraft
                    .update(&mut simulator, duration(100.0 + elapsed))
                    .unwrap();
                let demand = last_write(&simulator, PLANE_ALTITUDE);
                let expected = initial + 300.0 + (target - initial).signum() * 500.0 * elapsed;
                assert!(
                    (demand - expected).abs() < 1e-8,
                    "uneven position command: initial={initial}, elapsed={elapsed}, demand={demand}, expected={expected}"
                );
                // Pressure reflects the preceding geometric observation, one update behind.
                pressure = geometric - 300.0;
                geometric = demand;
            }
        }
    }

    #[test]
    fn positive_targets_allow_negative_initial_altitudes_and_geometric_demands() {
        for (pressure, geometric, target, demanded) in [
            (-500.0, 1000.0, 10000.0, 1500.0),
            (
                500.0,
                -500.0,
                100.0,
                -900.0 + 62.5 * (6.4_f64.sqrt() - 1.0).powi(2),
            ),
        ] {
            let mut simulator = flight_simulator();
            simulator.set_reads(PRESSURE_ALTITUDE, [pressure; 2]);
            simulator.set_reads(PLANE_ALTITUDE, [geometric; 2]);
            let targets = InitialisationConfig {
                altitude: Some(Altitude::Pressure(target)),
                ..Default::default()
            };
            let mut aircraft = Setup::new(targets, Duration::ZERO);
            aircraft.update(&mut simulator, Duration::ZERO).unwrap();
            assert_eq!(last_write(&simulator, PLANE_ALTITUDE), geometric);
            aircraft.update(&mut simulator, duration(1.0)).unwrap();
            assert!((last_write(&simulator, PLANE_ALTITUDE) - demanded).abs() < 1e-8);
        }
    }

    #[test]
    fn altitude_tolerances_are_inclusive_during_natural_flight_verification() {
        for (actual, ready) in [
            (9990.0, true),
            (10010.0, true),
            (9989.999, false),
            (10010.001, false),
        ] {
            let mut simulator = flight_simulator();
            let targets = InitialisationConfig {
                altitude: Some(Altitude::Pressure(10000.0)),
                ..InitialisationConfig::default()
            };
            let mut aircraft = Setup::new(targets, Duration::ZERO);
            simulator.set_reads(PRESSURE_ALTITUDE, [10000.0]);
            aircraft.update(&mut simulator, Duration::ZERO).unwrap();
            for now in [1.0, 2.0, 3.0, 4.0, 5.0] {
                simulator.set_reads(PRESSURE_ALTITUDE, [actual]);
                let progress = aircraft.update(&mut simulator, duration(now)).unwrap();
                if now == 5.0 {
                    assert_eq!(progress == Progress::Ready, ready);
                }
            }
        }
    }
}
