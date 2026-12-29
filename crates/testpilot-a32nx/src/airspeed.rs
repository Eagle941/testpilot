//! A32NX calibrated-airspeed setup with throttle settling before playback.
//!
//! MSFS 2020 documents AIRSPEED INDICATED in knots. The A32NX ADR maps its
//! computed airspeed to UpdateContext::indicated_airspeed in the common
//! navigation/adirs.rs implementation at aircraft revision
//! 76db0aef132fd9698fd4013e2d7239c517dd284e. Readiness uses observations from before
//! submission, since successful calculator evaluation does not prove acceptance.

use std::time::Duration;

use crate::InitialisationError;
use testpilot_core::Simulator;

use crate::configuration::{ramp_towards, read_simvar, validate_flight_condition_target};
use crate::throttle::A32nxThrottles;

/// MSFS indicated airspeed used as computed CAS by the A32NX ADR.
pub const CALIBRATED_AIRSPEED: &str = "A:AIRSPEED INDICATED";

/// Inclusive speed acceptance tolerance in knots.
const SPEED_TOLERANCE: f64 = 1.0;
/// Maximum accepted unforced speed drift, in knots per second.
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
const GEAR_TRANSIT_SPEED: f64 = 200.0;

/// Per-frame writes, separate from the persistent feedback history.
#[derive(Debug, Default)]
pub struct Command {
    /// Direct IAS setter, used only during repositioning.
    airspeed: Option<f64>,
    /// Raw EX1 command shared by both levers.
    throttle: Option<f64>,
}

impl Command {
    /// The idle seed or refresh precedes the corresponding IAS setter.
    pub fn submit(&self, simulator: &mut dyn Simulator) -> Result<(), InitialisationError> {
        if let Some(axis) = self.throttle {
            crate::throttle::submit(simulator, axis)?;
        }
        if let Some(demanded) = self.airspeed {
            simulator
                .write(CALIBRATED_AIRSPEED, demanded, Some("knots"))
                .map_err(InitialisationError::Submit)?;
        }
        Ok(())
    }
}

/// Direct repositioning and natural flight have distinct clocks and histories.
#[derive(Debug)]
enum AirspeedPhase {
    /// Ramp the IAS setter while the aircraft computers are inhibited.
    Repositioning(Ramp),
    /// Observe natural drift and adjust only thrust.
    Stabilising(Verification),
}

/// Time-based IAS commands while aircraft computers are inhibited.
#[derive(Debug)]
struct Ramp {
    /// Last commanded IAS in knots.
    setpoint: f64,
    /// Hold the final setpoint once reached, past any gear transit.
    finished: bool,
    /// Latest idle command while the aircraft was inhibited.
    refreshed_at: Duration,
}

/// Throttle-only feedback after release.
#[derive(Debug)]
struct Verification {
    /// Last complete sample or time of release before the first sample.
    sampled_at: Duration,
    /// Discard the initial setter echo before measuring natural drift.
    reference_speed: Option<f64>,
    /// Last complete drift in knots per second for diagnostics.
    last_drift: Option<f64>,
    /// Start of uninterrupted verification at fixed thrust.
    stable_since: Option<Duration>,
}

/// Controller history for a configured speed, preserved across the pitch approach.
#[derive(Debug)]
pub struct A32nxAirspeed {
    /// Strictly positive finite demand in knots.
    target: f64,
    /// Latest update timestamp, independent of drift sampling.
    updated_at: Duration,
    /// Only the active control law retains its history.
    phase: AirspeedPhase,
    /// The second release restarts verification at the current thrust.
    throttles: A32nxThrottles,
}

/// The gear transit ceiling applies to both ramp planning and execution.
fn intermediate_target(target: f64, gear_pending: bool) -> f64 {
    if gear_pending {
        target.min(GEAR_TRANSIT_SPEED)
    } else {
        target
    }
}

/// Keep the signed IAS in knots. MSFS can report a negative value at low
/// ground speed with wind, before the first repositioning command.
pub fn read_calibrated(simulator: &mut dyn Simulator) -> Result<f64, InitialisationError> {
    read_simvar(simulator, CALIBRATED_AIRSPEED, "knots")
}

/// Fresh indicated airspeed alongside the last completed verification sample.
pub fn describe(
    simulator: &mut dyn Simulator,
    target: f64,
    controller: Option<&A32nxAirspeed>,
    output: &mut String,
) {
    crate::configuration::describe_deviation(
        output,
        "calibrated_airspeed",
        target,
        read_calibrated(simulator),
        SPEED_TOLERANCE,
        "knots",
    );
    if let Some(speed) = controller {
        speed.describe_verification(output);
    }
}

impl Ramp {
    /// Wind can bias IAS while the setter is active. Use readback here only
    /// for diagnostics and leave speed feedback to the throttles after release.
    fn advance(
        &mut self,
        observed: f64,
        target: f64,
        now: Duration,
        frame_elapsed: Duration,
        gear_pending: bool,
    ) -> Command {
        if frame_elapsed.is_zero() {
            return Command::default();
        }
        let previous = self.setpoint;
        if !self.finished {
            let goal = intermediate_target(target, gear_pending);
            let step = AIRSPEED_RATE * frame_elapsed.as_secs_f64();
            self.setpoint = ramp_towards(previous, goal, step);
            self.finished = goal == target && self.setpoint == target;
        }
        let refresh = now - self.refreshed_at >= IDLE_REFRESH_INTERVAL;
        if refresh {
            self.refreshed_at = now;
        }
        if now.as_secs() != (now - frame_elapsed).as_secs() {
            println!(
                "TESTPILOT: IAS ramp t={:.6} s dt={:.6} s observed={observed:.4} kt command={:.4} kt command_step={:+.4} kt",
                now.as_secs_f64(),
                frame_elapsed.as_secs_f64(),
                self.setpoint,
                self.setpoint - previous,
            );
        }

        Command {
            airspeed: Some(self.setpoint),
            throttle: refresh.then_some(crate::throttle::IDLE_AXIS),
        }
    }
}

impl Verification {
    /// Check the speed band every frame, but adjust thrust only on complete samples.
    fn advance(
        &mut self,
        observed: f64,
        target: f64,
        now: Duration,
        throttles: &mut A32nxThrottles,
    ) -> Command {
        let elapsed = now - self.sampled_at;
        let Some(reference) = self.reference_speed else {
            // Setter echo is not a physical observation. Establish a fresh baseline later.
            if elapsed >= SETTLING_DURATION {
                self.reference_speed = Some(observed);
                self.sampled_at = now;
            }
            return Command::default();
        };
        let within_speed = crate::configuration::within(observed, target, SPEED_TOLERANCE);
        if elapsed < STABILISING_OBSERVATION_DURATION {
            // Check every frame; short intervals amplify small steps in drift readback.
            if !within_speed {
                self.stable_since = None;
            }
            return Command::default();
        }
        let seconds = elapsed.as_secs_f64();
        let drift = (observed - reference) / seconds;
        let pending_acceleration = (throttles.pending_movement(elapsed) * PENDING_THRUST_GAIN)
            .clamp(
                -MAX_PENDING_THRUST_ACCELERATION,
                MAX_PENDING_THRUST_ACCELERATION,
            );
        let predicted_drift = drift + pending_acceleration;
        let stable = within_speed && drift.abs() <= DRIFT_TOLERANCE;
        let increment = if stable {
            0.0
        } else {
            throttle_increment(target - observed, predicted_drift, seconds)
        };
        let fixed_levers = throttles.adjust(increment);
        if stable && fixed_levers {
            self.stable_since.get_or_insert(now);
        } else {
            self.stable_since = None;
        }
        self.reference_speed = Some(observed);
        self.last_drift = Some(drift);
        self.sampled_at = now;
        println!(
            "TESTPILOT: IAS settling t={:.6} s observed={observed:.4} kt target={:.4} kt drift={drift:+.4} kt/s predicted_drift={predicted_drift:+.4} kt/s throttles={:?}",
            now.as_secs_f64(),
            target,
            throttles,
        );

        Command {
            airspeed: None,
            throttle: Some(throttles.command()),
        }
    }

    /// Count only completed drift samples toward the stable interval.
    fn stable_for(&self) -> Duration {
        self.stable_since
            .map_or(Duration::ZERO, |since| self.sampled_at - since)
    }
}

impl A32nxAirspeed {
    /// Begin at a non-negative setter demand and seed idle thrust.
    pub fn prepare(
        observed: f64,
        target: f64,
        now: Duration,
        gear_pending: bool,
    ) -> Result<(Self, Command), InitialisationError> {
        validate_flight_condition_target("calibrated_airspeed", target)?;
        // A negative observation is valid at low ground speed, but the
        // initial IAS command must be non-negative.
        let seed = observed.max(0.0);
        let ramp = Ramp {
            setpoint: seed,
            finished: intermediate_target(target, gear_pending) == target && seed == target,
            refreshed_at: now,
        };
        let control = Self {
            target,
            updated_at: now,
            phase: AirspeedPhase::Repositioning(ramp),
            throttles: A32nxThrottles::new(),
        };
        let command = Command {
            airspeed: Some(seed),
            throttle: Some(control.throttles.command()),
        };
        Ok((control, command))
    }

    /// Advance exactly one control law using the current simulator timestamp.
    pub fn advance(
        &mut self,
        observed: f64,
        now: Duration,
        gear_pending: bool,
    ) -> Result<Command, InitialisationError> {
        let elapsed = now - self.updated_at;
        self.updated_at = now;
        match &mut self.phase {
            AirspeedPhase::Repositioning(ramp) => {
                Ok(ramp.advance(observed, self.target, now, elapsed, gear_pending))
            }
            AirspeedPhase::Stabilising(_) if observed < 0.0 => {
                Err(InitialisationError::InvalidReadback {
                    variable: CALIBRATED_AIRSPEED,
                    value: observed,
                    reason: "airspeed must be non-negative during stabilisation",
                })
            }
            AirspeedPhase::Stabilising(verification) => {
                Ok(verification.advance(observed, self.target, now, &mut self.throttles))
            }
        }
    }

    /// Restart verification when another configuration group is unsettled.
    pub fn invalidate_stability(&mut self) {
        if let AirspeedPhase::Stabilising(verification) = &mut self.phase {
            verification.stable_since = None;
        }
    }

    /// Release follows the planned ramp. Actual speed is verified in natural flight.
    pub fn ramp_finished(&self) -> bool {
        match &self.phase {
            AirspeedPhase::Repositioning(ramp) => ramp.finished,
            AirspeedPhase::Stabilising(_) => true,
        }
    }

    /// The final pitch ramp suspends IAS updates. Restart both clocks on every
    /// release so even an immediate timeout has sampled_at <= updated_at.
    pub fn begin_stabilising(&mut self, now: Duration) {
        self.updated_at = now;
        self.phase = AirspeedPhase::Stabilising(Verification {
            sampled_at: now,
            reference_speed: None,
            last_drift: None,
            stable_since: None,
        });
    }

    /// Initial travel allowance, including the gear transit speed.
    pub fn ramp_seconds(&self, gear_pending: bool) -> f64 {
        let AirspeedPhase::Repositioning(ramp) = &self.phase else {
            return 0.0;
        };
        let intermediate = intermediate_target(self.target, gear_pending);
        ((ramp.setpoint - intermediate).abs() + (self.target - intermediate).abs()) / AIRSPEED_RATE
    }

    /// Readiness uses complete drift samples without additional simulator I/O.
    pub fn is_ready(&self) -> bool {
        matches!(&self.phase, AirspeedPhase::Stabilising(v) if v.stable_for() >= STABLE_DURATION)
    }

    /// Add verification state from the last completed frame.
    fn describe_verification(&self, output: &mut String) {
        let (sampled_at, stable_seconds, drift) = match &self.phase {
            AirspeedPhase::Repositioning(ramp) => (ramp.refreshed_at, 0.0, None),
            AirspeedPhase::Stabilising(v) => {
                (v.sampled_at, v.stable_for().as_secs_f64(), v.last_drift)
            }
        };
        let drift = drift.map_or_else(|| "pending".to_owned(), |drift| format!("{drift:.4} kt/s"));
        output.push_str(&format!(
            "\n  calibrated_airspeed: ready={} stable_for={stable_seconds:.3}/{:.3} s drift={drift} drift_tolerance=+/-{DRIFT_TOLERANCE:.4} kt/s sample_age={:.3} s observation_interval={:.3} s ramp_finished={} throttle_feedback={}",
            self.is_ready(), STABLE_DURATION.as_secs_f64(),
            (self.updated_at - sampled_at).as_secs_f64(), STABILISING_OBSERVATION_DURATION.as_secs_f64(),
            self.ramp_finished(), matches!(self.phase, AirspeedPhase::Stabilising(_)),
        ));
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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::testing::*;
    use crate::{
        Setup,
        flight_path::STICK_EVENTS,
        overrides::AIRCRAFT_READY,
        throttle::{IDLE_AXIS, THROTTLE_EVENTS},
    };
    use testpilot_config::InitialisationConfig;
    use testpilot_core::{Aircraft, Progress};

    #[test]
    fn negative_ias_seeds_a_zero_demand_and_keeps_the_normal_ramp_rate() {
        let (mut control, first) =
            A32nxAirspeed::prepare(-31.31658172607422, 142.0, Duration::ZERO, false).unwrap();
        assert_eq!(first.airspeed, Some(0.0));
        assert_eq!(first.throttle, Some(IDLE_AXIS));
        assert_eq!(control.ramp_seconds(false), 28.4);
        let paused = control.advance(-30.0, Duration::ZERO, false).unwrap();
        assert_eq!(paused.airspeed, None);
        for (now, observed, demand) in [(0.1, -30.0, 0.5), (0.5, -0.1, 2.5), (1.0, 2.5, 5.0)] {
            let command = control.advance(observed, duration(now), false).unwrap();
            assert_eq!(command.airspeed, Some(demand));
            assert!(!control.is_ready());
        }
    }

    #[test]
    fn ias_commands_follow_elapsed_time_even_when_readback_crosses_the_target() {
        let (mut speed, _) = A32nxAirspeed::prepare(132.0, 142.0, Duration::ZERO, false).unwrap();
        for (time, observed, expected) in [
            (0.25, 170.0, 133.25),
            (1.0, 98.0, 137.0),
            (1.75, 142.0, 140.75),
            (2.1, 180.0, 142.0),
            (6.0, 103.0, 142.0),
        ] {
            let command = speed.advance(observed, duration(time), false).unwrap();
            assert_eq!(command.airspeed, Some(expected));
            assert_eq!(speed.ramp_finished(), time >= 2.0);
            assert!(!speed.is_ready());
        }
    }

    #[test]
    fn gear_transit_holds_the_intermediate_command_until_the_gear_is_ready() {
        let (mut speed, _) = A32nxAirspeed::prepare(210.0, 210.0, Duration::ZERO, true).unwrap();
        assert_eq!(speed.ramp_seconds(true), 4.0);
        assert!(!speed.ramp_finished());
        for (time, pending, expected) in [
            (1.0, true, 205.0),
            (2.0, true, 200.0),
            (5.0, true, 200.0),
            (5.5, false, 202.5),
            (7.0, false, 210.0),
        ] {
            let command = speed.advance(165.0, duration(time), pending).unwrap();
            assert_eq!(command.airspeed, Some(expected));
            assert_eq!(speed.ramp_finished(), time == 7.0);
        }
    }

    #[test]
    fn airspeed_ramp_commands_each_elapsed_callback_with_delayed_readback() {
        for initial in [0.0, 300.0] {
            let (mut control, first) =
                A32nxAirspeed::prepare(initial, 250.0, duration(100.0), false).unwrap();
            assert_eq!(first.airspeed, Some(initial));
            assert_eq!(first.throttle, Some(IDLE_AXIS));
            let mut observed = initial;
            let mut previous_demand = initial;
            let mut previous_time = duration(100.0);
            for elapsed_ms in [
                17, 33, 50, 50, 99, 100, 167, 250, 333, 500, 750, 999, 1000, 1100,
            ] {
                let now = duration(100.0) + Duration::from_millis(elapsed_ms);
                let command = control.advance(observed, now, false).unwrap();
                // Readback follows the preceding command, one update behind.
                observed = previous_demand;
                if now == previous_time {
                    assert!(command.airspeed.is_none());
                    assert!(command.throttle.is_none());
                } else {
                    let demand = command.airspeed.unwrap();
                    let expected = initial
                        + (250.0 - initial).signum() * 5.0 * (now - duration(100.0)).as_secs_f64();
                    assert!(
                        (demand - expected).abs() < 1e-8,
                        "uneven IAS command: initial={initial}, time={now:?}, demand={demand}, expected={expected}"
                    );
                    assert!(
                        (demand - previous_demand).abs()
                            <= 5.0 * (now - previous_time).as_secs_f64() + 1e-8
                    );
                    previous_demand = demand;
                }
                previous_time = now;
            }
        }
    }

    fn speed_targets() -> InitialisationConfig {
        InitialisationConfig {
            calibrated_airspeed: Some(250.0),
            ..InitialisationConfig::default()
        }
    }

    fn speed_step(
        aircraft: &mut Setup,
        simulator: &mut FakeSimulator,
        now: f64,
        observed: f64,
    ) -> bool {
        simulator.set_reads(CALIBRATED_AIRSPEED, [observed]);
        simulator.clear_operations();
        aircraft.update(simulator, duration(now)).unwrap() == Progress::Ready
    }

    #[test]
    fn raw_axis_feedback_converges_with_engine_lag_irregular_intervals_and_setter_bias() {
        for (equilibrium, setter_bias, setter_delay) in [
            (-6000.0, 0.0, 0.0),
            (4000.0, 0.0, 0.0),
            (12000.0, 0.0, 0.0),
            (4000.0, 12.8, 0.0),
            (4000.0, 12.8, 0.2),
        ] {
            let mut simulator = flight_simulator();
            let mut aircraft = Setup::new(speed_targets(), duration(100.0));
            assert!(!speed_step(&mut aircraft, &mut simulator, 100.0, 230.0));
            // Include planned ramp travel while preserving the unforced settling budget.
            let deadline = 100.0 + 20.0 / 5.0 + 60.0;
            let mut now = 100.0;
            let mut speed = last_write(&simulator, CALIBRATED_AIRSPEED) + setter_bias;
            let mut setter_echo = speed - setter_bias;
            let mut setter_echo_until = now + setter_delay;
            let mut engine_axis = IDLE_AXIS;
            let mut command = IDLE_AXIS;
            let mut verified_since = None;
            let mut final_ias_at = None;
            let mut unforced = false;
            let mut ready = false;
            for step in 0..2000 {
                let dt = [0.017, 0.043, 0.071, 0.029][step % 4];
                now += dt;
                engine_axis += (command - engine_axis) * (1.0 - (-dt / 2.0_f64).exp());
                let acceleration = 0.0002 * (engine_axis - equilibrium);
                speed += acceleration * dt;
                let readback = if now < setter_echo_until {
                    setter_echo
                } else {
                    speed
                };
                ready = speed_step(&mut aircraft, &mut simulator, now, readback);
                if simulator.writes_to(THROTTLE_EVENTS[0]) {
                    command = last_write(&simulator, THROTTLE_EVENTS[0]);
                    assert_eq!(command, last_write(&simulator, THROTTLE_EVENTS[1]));
                }
                assert!((IDLE_AXIS..=16384.0).contains(&command));
                if simulator.writes_to(CALIBRATED_AIRSPEED) {
                    assert!(
                        !unforced,
                        "IAS writes resumed after releasing flight controls"
                    );
                    final_ias_at = Some(now);
                    setter_echo = last_write(&simulator, CALIBRATED_AIRSPEED);
                    setter_echo_until = now + setter_delay;
                    speed = setter_echo + setter_bias;
                    verified_since = None;
                } else {
                    unforced |= simulator.writes_to(STICK_EVENTS[0]);
                    verified_since.get_or_insert(now);
                }
                if ready || now >= deadline {
                    break;
                }
            }
            assert!(
                ready,
                "no convergence for raw equilibrium {equilibrium}, setter bias {setter_bias}, readback delay {setter_delay}; final axis {command}"
            );
            assert!(now < deadline);
            assert!(now - final_ias_at.unwrap() >= 3.0);
            assert!(now - verified_since.unwrap() >= 3.0);
            assert!((speed - 250.0).abs() <= 1.0);
        }
    }

    #[test]
    fn airspeed_commands_ramp_in_both_directions_and_allow_a_zero_initial_speed() {
        for initial in [0.0, 300.0] {
            let mut simulator = flight_simulator();
            let mut aircraft = Setup::new(speed_targets(), duration(100.0));
            let mut observed = initial;
            let mut previous_time = 100.0;
            let mut previous_demand = initial;
            let mut corrections = 0;
            for now in [
                100.0, 100.0, 100.17, 100.31, 100.81, 100.9, 101.6, 101.9, 102.5, 102.99, 103.0,
                103.6, 104.1, 104.1, 104.5,
            ] {
                assert!(!speed_step(&mut aircraft, &mut simulator, now, observed));
                if simulator.writes_to(CALIBRATED_AIRSPEED) {
                    let demand = last_write(&simulator, CALIBRATED_AIRSPEED);
                    if now == 100.0 {
                        assert_eq!(demand, initial);
                    } else {
                        assert!(
                            (demand - previous_demand).abs() <= 5.0 * (now - previous_time) + 1e-8
                        );
                        assert_eq!(
                            (demand - previous_demand).signum(),
                            (250.0 - initial).signum()
                        );
                        corrections += 1;
                    }
                    previous_time = now;
                    previous_demand = demand;
                    observed = demand;
                }
            }
            assert!(corrections >= 3);
            assert!((observed - initial).abs() <= 22.5 + 1e-8);
        }
    }

    #[test]
    fn speed_ramp_allows_an_unforced_interval_before_adjusting_the_throttles() {
        let mut simulator = flight_simulator();
        let mut aircraft = Setup::new(speed_targets(), duration(100.0));
        assert!(!speed_step(&mut aircraft, &mut simulator, 100.0, 240.0));
        assert!(simulator.writes_to(CALIBRATED_AIRSPEED));
        let mut observed = 240.0;
        for now in [
            100.1, 100.2, 100.4, 100.5, 100.9, 101.0, 101.1, 101.5, 102.0,
        ] {
            assert!(!speed_step(&mut aircraft, &mut simulator, now, observed));
            assert!(simulator.writes_to(CALIBRATED_AIRSPEED));
            observed = last_write(&simulator, CALIBRATED_AIRSPEED);
            for event in THROTTLE_EVENTS {
                if simulator.writes_to(event) {
                    assert_eq!(last_write(&simulator, event), IDLE_AXIS);
                }
            }
        }
        assert_eq!(last_write(&simulator, AIRCRAFT_READY), 1.0);
        // Same-time readback cannot establish a new baseline.
        assert!(!speed_step(&mut aircraft, &mut simulator, 102.0, 300.0));
        assert!(!simulator.writes_to(CALIBRATED_AIRSPEED));
        // After release, wait for setter readback to settle and then measure natural drift.
        for (now, observed) in [(102.1, 300.0), (102.5, 250.0), (103.0, 249.5)] {
            assert!(!speed_step(&mut aircraft, &mut simulator, now, observed));
            for event in [CALIBRATED_AIRSPEED, THROTTLE_EVENTS[0], THROTTLE_EVENTS[1]] {
                assert!(!simulator.writes_to(event));
            }
        }
        assert!(!speed_step(&mut aircraft, &mut simulator, 103.5, 249.0));
        assert!(!simulator.writes_to(CALIBRATED_AIRSPEED));
        for event in THROTTLE_EVENTS {
            assert!(last_write(&simulator, event) > IDLE_AXIS);
        }
    }

    /// Start with the speed ramp complete and both levers at idle.
    fn stabilising(target: f64) -> A32nxAirspeed {
        let now = duration(100.0);
        let (mut control, seed) = A32nxAirspeed::prepare(target, target, now, false).unwrap();
        assert_eq!(seed.throttle, Some(IDLE_AXIS));
        assert!(control.ramp_finished());
        control.begin_stabilising(now);
        control
    }

    #[test]
    fn negative_ias_is_rejected_after_the_ramp_even_inside_the_target_tolerance() {
        let mut control = stabilising(0.5);
        assert!(matches!(
            control.advance(-0.1, duration(100.5), false),
            Err(InitialisationError::InvalidReadback {
                variable: CALIBRATED_AIRSPEED,
                value: -0.1,
                ..
            })
        ));
        assert!(!control.is_ready());
    }

    #[test]
    fn second_release_preserves_thrust_and_restarts_both_verification_clocks() {
        let mut control = stabilising(250.0);
        control.advance(245.0, duration(100.5), false).unwrap();
        let thrust = control
            .advance(244.0, duration(101.5), false)
            .unwrap()
            .throttle
            .unwrap();
        assert!(thrust > IDLE_AXIS);
        for now in [102.5, 103.5, 106.5] {
            control.advance(250.0, duration(now), false).unwrap();
        }
        assert!(control.is_ready());
        let previous = control.throttles.command();
        assert!(previous > IDLE_AXIS);
        control.begin_stabilising(duration(110.0));
        assert!(!control.is_ready());
        assert_eq!(control.throttles.command(), previous);
        let mut diagnostic = String::new();
        control.describe_verification(&mut diagnostic);
        assert!(diagnostic.contains("sample_age=0.000 s"));
        assert!(diagnostic.contains("drift=pending"));
        for now in [110.0, 110.5, 111.49] {
            let command = control.advance(250.0, duration(now), false).unwrap();
            assert!(command.airspeed.is_none() && command.throttle.is_none());
        }
        let command = control.advance(250.0, duration(111.5), false).unwrap();
        assert_eq!(command.throttle, Some(previous));
    }

    #[test]
    fn throttle_feedback_obeys_rate_limits_and_never_commands_below_idle() {
        let mut control = stabilising(250.0);
        let mut previous = IDLE_AXIS;
        let mut now = 100.5;
        let mut observed = 230.0;
        let baseline = control.advance(observed, duration(now), false).unwrap();
        assert!(baseline.throttle.is_none());
        // Acceleration beyond the recovery demand reduces thrust even below target.
        for (delta, min_step, max_step, stop) in [
            (-1.0, 0.0, 8192.0 + 1.0, 16384.0),
            (2.0, -4096.0 - 1.0, 0.0, IDLE_AXIS),
        ] {
            for _ in 0..16 {
                now += 1.0;
                observed += delta;
                let command = control.advance(observed, duration(now), false).unwrap();
                assert!(!control.is_ready());
                assert!(command.airspeed.is_none());
                let axis = command.throttle.unwrap();
                assert!((min_step..=max_step).contains(&(axis - previous)));
                assert!((IDLE_AXIS..=16384.0).contains(&axis));
                previous = axis;
            }
            assert_eq!(previous, stop);
        }
    }

    #[test]
    fn small_drift_sign_changes_do_not_stall_the_next_throttle_ramp() {
        let mut control = stabilising(250.0);
        // These reversals stay within the accepted drift tolerance at 60 Hz.
        for tick in 1..=60 {
            let noise = if tick % 2 == 0 { 0.0002 } else { -0.0002 };
            let now = duration(100.0 + f64::from(tick) / 60.0);
            control.advance(250.0 + noise, now, false).unwrap();
            assert!(!control.is_ready());
        }
        control.advance(249.9, duration(101.5), false).unwrap();
        let correction = control.advance(249.6, duration(102.5), false).unwrap();
        assert!(correction.throttle.unwrap() > IDLE_AXIS + 383.0);
    }

    #[test]
    fn raw_throttle_setup_does_not_access_mapping_variables() {
        let mut simulator = flight_simulator();
        let mut aircraft = Setup::new(speed_targets(), duration(100.0));
        for (now, speed) in [(100.0, 250.0), (100.5, 250.0), (101.5, 249.5)] {
            assert!(!speed_step(&mut aircraft, &mut simulator, now, speed));
            for operation in &simulator.operations {
                let variable = match operation {
                    Operation::Read { variable, .. }
                    | Operation::Write { variable, .. }
                    | Operation::ReadString(variable) => variable,
                };
                assert!(!variable.contains("THROTTLE_MAPPING"));
            }
        }
        assert!(last_write(&simulator, THROTTLE_EVENTS[0]) > IDLE_AXIS);
    }

    #[test]
    fn airspeed_diagnostics_report_confirmed_stability_and_drift_sample_age() {
        let mut simulator = flight_simulator();
        let mut aircraft = Setup::new(speed_targets(), duration(100.0));
        for now in [100.0, 100.5, 102.5, 104.5, 104.517, 104.75] {
            assert!(!speed_step(&mut aircraft, &mut simulator, now, 250.0));
        }
        simulator.set_reads(CALIBRATED_AIRSPEED, [250.0]);
        simulator.clear_operations();
        let message = aircraft
            .update(&mut simulator, duration(160.0))
            .unwrap_err()
            .to_string();
        assert!(message.contains("calibrated_airspeed: ready=false stable_for=2.000/3.000 s"));
        assert!(message.contains("drift=0.0000 kt/s drift_tolerance=+/-0.1000 kt/s"));
        assert!(message.contains(
            "sample_age=0.250 s observation_interval=1.000 s ramp_finished=true throttle_feedback=true"
        ));
        assert!(write_operations(&simulator).is_empty());
    }

    #[test]
    fn real_speed_or_sampled_drift_excursions_restart_the_airspeed_stability_window() {
        for (disturbed, settled, ready_at) in [(251.1, 250.0, 110.5), (250.25, 250.4, 112.5)] {
            let mut control = stabilising(250.0);
            for (now, observed) in [
                (100.5, 250.0),
                (102.5, 250.0),
                (104.5, 250.0),
                (105.0, disturbed),
                (106.5, settled),
            ] {
                control.advance(observed, duration(now), false).unwrap();
                assert!(!control.is_ready());
            }
            for now in [107.0, 108.5, 109.0, 110.5, 110.5, 112.5] {
                let command = control.advance(settled, duration(now), false).unwrap();
                assert!(command.airspeed.is_none());
                assert_eq!(
                    control.is_ready(),
                    now >= ready_at,
                    "disturbed={disturbed}, time={now}"
                );
            }
        }
    }

    #[test]
    fn disturbed_speed_restarts_verification_and_repeated_time_cannot_advance_it() {
        let mut simulator = flight_simulator();
        let mut aircraft = Setup::new(speed_targets(), duration(100.0));
        for now in [100.0, 100.5, 102.5] {
            assert!(!speed_step(&mut aircraft, &mut simulator, now, 250.0));
        }
        assert!(!speed_step(&mut aircraft, &mut simulator, 102.5, 248.0));
        assert!(!simulator.writes_to(CALIBRATED_AIRSPEED));
        assert!(!speed_step(&mut aircraft, &mut simulator, 104.5, 249.5));
        assert!(!simulator.writes_to(CALIBRATED_AIRSPEED));
        assert!(last_write(&simulator, THROTTLE_EVENTS[0]) > IDLE_AXIS);
        for now in [105.0, 106.5, 108.5, 110.5, 110.5] {
            assert!(!speed_step(&mut aircraft, &mut simulator, now, 250.0));
            assert!(!simulator.writes_to(CALIBRATED_AIRSPEED));
        }
        assert!(speed_step(&mut aircraft, &mut simulator, 112.5, 250.0));
        aircraft = Setup::new(speed_targets(), Duration::ZERO);
        assert!(!speed_step(&mut aircraft, &mut simulator, 0.0, 250.0));
        assert!(simulator.writes_to(CALIBRATED_AIRSPEED));
    }

    #[test]
    fn completed_speed_ramps_recover_speed_errors_with_thrust_and_never_resume_ias_writes() {
        for initial in [240.0, 260.0] {
            let mut simulator = flight_simulator();
            let mut aircraft = Setup::new(speed_targets(), duration(100.0));
            for (now, observed) in [(100.0, initial), (100.5, initial), (101.0, initial - 0.5)] {
                assert!(!speed_step(&mut aircraft, &mut simulator, now, observed));
            }
            let demand = last_write(&simulator, CALIBRATED_AIRSPEED);
            assert!(!speed_step(&mut aircraft, &mut simulator, 101.5, demand));
            assert!(!speed_step(
                &mut aircraft,
                &mut simulator,
                102.0,
                demand - 0.5
            ));
            assert!(simulator.writes_to(CALIBRATED_AIRSPEED));
            // The last IAS command must settle before natural drift is measured.
            for now in [102.0, 102.1, 102.5, 103.0] {
                assert!(!speed_step(&mut aircraft, &mut simulator, now, 240.0));
                assert!(!simulator.writes_to(CALIBRATED_AIRSPEED));
                for event in THROTTLE_EVENTS {
                    assert!(!simulator.writes_to(event));
                }
            }
            // Build a demand above idle so both upward and downward correction are observable.
            for now in [103.5, 104.5, 105.5] {
                assert!(!speed_step(&mut aircraft, &mut simulator, now, 240.0));
                assert!(!simulator.writes_to(CALIBRATED_AIRSPEED));
            }
            let direction = (250.0 - initial).signum();
            let disturbed_speed = initial - 2.0 * direction;
            let previous = last_write(&simulator, THROTTLE_EVENTS[0]);
            assert!(!speed_step(
                &mut aircraft,
                &mut simulator,
                106.5,
                disturbed_speed
            ));
            let command = last_write(&simulator, THROTTLE_EVENTS[0]);
            assert_eq!((command - previous).signum(), direction);
            assert_eq!(last_write(&simulator, THROTTLE_EVENTS[1]), command);
            assert!(!simulator.writes_to(CALIBRATED_AIRSPEED));

            // Subsequent corrections account for the previous command's pending response.
            assert!(!speed_step(
                &mut aircraft,
                &mut simulator,
                107.5,
                disturbed_speed + direction * 0.25,
            ));
            assert!(!simulator.writes_to(CALIBRATED_AIRSPEED));
            let next_command = last_write(&simulator, THROTTLE_EVENTS[0]);
            assert!((next_command - command).abs() <= 8192.0);
        }
    }

    #[test]
    fn airspeed_setup_ignores_missing_and_enabled_autothrust_status() {
        for status in [None, Some(1.0), Some(2.0)] {
            let mut simulator = flight_simulator();
            if let Some(status) = status {
                simulator.set_reads("L:A32NX_AUTOTHRUST_STATUS", [status]);
            }
            let mut aircraft = Setup::new(speed_targets(), duration(100.0));
            assert!(!speed_step(&mut aircraft, &mut simulator, 100.0, 250.0));
            assert!(!speed_step(&mut aircraft, &mut simulator, 100.5, 250.0));
            assert!(!speed_step(&mut aircraft, &mut simulator, 101.5, 249.5));
            assert!(last_write(&simulator, THROTTLE_EVENTS[0]) > IDLE_AXIS);
            assert!(
                simulator
                    .operations
                    .iter()
                    .all(|operation| match operation {
                        Operation::Read { variable, .. } => !variable.contains("AUTOTHRUST"),
                        _ => true,
                    })
            );
        }
    }

    #[test]
    fn approach_speed_settles_without_repeated_idle_to_maximum_throttle_reversals() {
        let target = 133.0;
        for (engine_lag, acceleration_per_axis, equilibrium) in
            [(3.5_f64, 0.00065, 0.0), (4.0, 0.00085, 2000.0)]
        {
            let mut control = stabilising(target);

            let mut elapsed: f64 = 0.0;
            let mut speed = 131.5;
            let mut command = IDLE_AXIS;
            let mut engine_axis = command;
            let mut fixed_since = 0.0;
            let mut peak_speed = speed;
            let mut stops_reached = 0;
            let mut ready = false;
            // Synthetic engine lag and a release disturbance exercise the controller
            // near approach speed without assuming the simulator's exact dynamics.
            for step in 0..2000 {
                let dt = [0.017, 0.043, 0.071, 0.029][step % 4];
                elapsed += dt;
                engine_axis += (command - engine_axis) * (1.0 - (-dt / engine_lag).exp());
                let acceleration = (acceleration_per_axis * (engine_axis - equilibrium)).max(-1.2);
                let release_disturbance = -0.7 * (elapsed * 0.7).sin() * (-elapsed / 12.0).exp();
                speed += (acceleration + release_disturbance) * dt;
                peak_speed = peak_speed.max(speed);
                let demand = control
                    .advance(speed, duration(100.0 + elapsed), false)
                    .unwrap();
                assert!(demand.airspeed.is_none());
                if let Some(next) = demand.throttle {
                    if command != next {
                        if next == 16384.0 || next == IDLE_AXIS {
                            stops_reached += 1;
                        }
                        fixed_since = elapsed;
                    }
                    command = next;
                }
                ready = control.is_ready();
                if ready || elapsed >= 60.0 {
                    break;
                }
            }
            assert!(
                ready,
                "did not settle with {engine_lag} s engine lag: speed={speed}, axis={command}"
            );
            assert!(peak_speed <= target + 3.0, "overshot to {peak_speed} kt");
            assert!(
                stops_reached <= 1,
                "hit the throttle stops {stops_reached} times"
            );
            assert!((speed - target).abs() <= 1.0);
            assert!(elapsed - fixed_since >= 3.0);
        }
    }

    #[test]
    fn throttle_feedback_settles_with_lag_and_limited_acceleration_at_high_axis_demands() {
        for (initial_speed, engine_lag) in [(287.0, 2.0_f64), (283.3, 2.0), (283.3, 4.0)] {
            let mut control = stabilising(287.0);
            let mut now = 100.0;
            let mut speed = initial_speed;
            let mut peak_speed = speed;
            let mut command = IDLE_AXIS;
            let mut engine_axis = IDLE_AXIS;
            let mut fixed_since = now;
            let mut ready = false;
            for step in 0..2000 {
                let dt = [0.017, 0.043, 0.071, 0.029][step % 4];
                now += dt;
                engine_axis += (command - engine_axis) * (1.0 - (-dt / engine_lag).exp());
                // Synthetic saturation represents the roughly 0.4 kt/s acceleration
                // seen over a wide range of high axis demands. This is not an A32NX model.
                speed += (0.0002 * (engine_axis + 2400.0)).min(0.4) * dt;
                peak_speed = peak_speed.max(speed);
                let demand = control.advance(speed, duration(now), false).unwrap();
                ready = control.is_ready();
                assert!(demand.airspeed.is_none());
                if let Some(next) = demand.throttle {
                    if command != next {
                        fixed_since = now;
                    }
                    command = next;
                }
                if ready || now >= 160.0 {
                    break;
                }
            }
            assert!(
                ready,
                "initial speed {initial_speed}, lag {engine_lag}: speed={speed}, peak={peak_speed}, axis={command}"
            );
            assert!((speed - 287.0).abs() <= 1.0);
            assert!(now - fixed_since >= 3.0);
            assert!(
                peak_speed <= 289.5,
                "large overshoot with lag {engine_lag}: {peak_speed}"
            );
        }
    }

    #[test]
    fn airspeed_feedback_settles_with_engine_lag_and_small_oscillations_in_readback() {
        for (amplitude, period, engine_lag) in
            [(0.07, 2.3, 2.0_f64), (0.05, 1.3, 4.0), (0.04, 4.0, 4.0)]
        {
            let mut simulator = flight_simulator();
            let targets = InitialisationConfig {
                calibrated_airspeed: Some(287.0),
                ..InitialisationConfig::default()
            };
            let mut aircraft = Setup::new(targets, duration(100.0));
            // Exercise unforced feedback independently of the assisted capture tests.
            simulator.set_reads(CALIBRATED_AIRSPEED, [287.0]);
            aircraft.update(&mut simulator, duration(100.0)).unwrap();
            let mut now = 100.0;
            let mut speed = 287.35;
            let mut command = IDLE_AXIS;
            let mut engine_axis = IDLE_AXIS;
            let mut fixed_since = now;
            let mut ready = false;
            // This synthetic plant checks feedback under lag and small speed oscillations;
            // it does not represent a validated A32NX flight-dynamics model.
            for step in 0..2000 {
                let dt = [0.017, 0.043, 0.071, 0.029][step % 4];
                now += dt;
                engine_axis += (command - engine_axis) * (1.0 - (-dt / engine_lag).exp());
                speed += 0.0002 * (engine_axis + 2600.0) * dt;
                let phase = std::f64::consts::TAU * (now - 100.0) / period;
                let noise = amplitude * phase.sin();
                simulator.set_reads(CALIBRATED_AIRSPEED, [speed + noise]);
                simulator.set_reads("A:ROTATION VELOCITY BODY X", [0.05 * phase.cos()]);
                simulator.set_reads(
                    "A:PLANE PITCH DEGREES",
                    [-1.9 + 0.05 * period / std::f64::consts::TAU * phase.sin()],
                );
                simulator.clear_operations();
                let progress = aircraft.update(&mut simulator, duration(now)).unwrap();
                ready = progress == Progress::Ready;
                if simulator.writes_to(THROTTLE_EVENTS[0]) {
                    let previous_command = command;
                    command = last_write(&simulator, THROTTLE_EVENTS[0]);
                    if command != previous_command {
                        fixed_since = now;
                    }
                    assert_eq!(command, last_write(&simulator, THROTTLE_EVENTS[1]));
                }
                assert!((IDLE_AXIS..=16384.0).contains(&command));
                assert_eq!(last_write(&simulator, STICK_EVENTS[0]), 0.0);
                if ready || now >= 160.0 {
                    break;
                }
            }
            assert!(
                ready,
                "did not settle within the 60-second allowance; amplitude={amplitude}, period={period}, engine_lag={engine_lag}, speed={speed}, axis={command}"
            );
            assert!((speed - 287.0).abs() <= 1.0);
            assert!(now - fixed_since >= 3.0);
        }
    }

    #[test]
    fn descending_ias_ramp_keeps_idle_thrust_even_with_low_readback() {
        let mut simulator = flight_simulator();
        let targets = InitialisationConfig {
            calibrated_airspeed: Some(287.0),
            ..InitialisationConfig::default()
        };
        let mut aircraft = Setup::new(targets, duration(100.0));
        for (now, observed) in [(100.0, 300.0), (100.5, 260.0), (101.0, 255.0)] {
            simulator.set_reads(CALIBRATED_AIRSPEED, [observed]);
            aircraft.update(&mut simulator, duration(now)).unwrap();
        }
        for event in THROTTLE_EVENTS {
            assert_eq!(last_write(&simulator, event), IDLE_AXIS);
        }
        assert_eq!(last_write(&simulator, CALIBRATED_AIRSPEED), 295.0);
    }

    #[test]
    fn delayed_ias_setter_readback_is_discarded_before_throttle_feedback_starts() {
        let mut simulator = flight_simulator();
        let targets = InitialisationConfig {
            calibrated_airspeed: Some(287.0),
            ..InitialisationConfig::default()
        };
        let mut aircraft = Setup::new(targets, duration(100.0));
        for (now, observed) in [
            (100.0, 275.3),
            (100.1, 276.243), // The first later read still contains the setter transient.
            (100.25, 286.946),
            (100.5, 286.9),
            (101.0, 286.4), // Once settled, the aircraft is actually decelerating.
            (101.5, 286.0),
            (102.0, 285.5),
            (102.5, 285.0), // Terminal ramp command releases the computers.
            (102.6, 275.3), // Discard a further setter transient after release.
            (103.0, 287.0), // Capture the settled baseline.
            (103.5, 286.5),
            (104.0, 286.0),
        ] {
            simulator.set_reads(CALIBRATED_AIRSPEED, [observed]);
            simulator.clear_operations();
            aircraft.update(&mut simulator, duration(now)).unwrap();
            if now <= 102.5 {
                assert!(simulator.writes_to(CALIBRATED_AIRSPEED));
                for event in THROTTLE_EVENTS {
                    if simulator.writes_to(event) {
                        assert_eq!(last_write(&simulator, event), IDLE_AXIS);
                    }
                }
            } else {
                assert!(!simulator.writes_to(CALIBRATED_AIRSPEED));
                if now < 104.0 {
                    for event in THROTTLE_EVENTS {
                        assert!(!simulator.writes_to(event));
                    }
                }
            }
        }
        for event in THROTTLE_EVENTS {
            assert!(last_write(&simulator, event) > IDLE_AXIS);
        }
    }

    #[test]
    fn throttle_reduction_starts_below_target_and_is_bounded_near_capture() {
        for (observed, drift, maximum_reduction) in [
            (280.235, 0.4778, 8192.0),
            (284.322, 0.3657, 3072.0),
            (286.884, 0.4867, 2048.0),
        ] {
            let mut speed = stabilising(287.0);
            let baseline = observed - 2.0 * drift;
            // Reach full thrust with a fixed synthetic speed, then replay the
            // acceleration measured in the log. This can take longer than a run.
            let mut now = duration(100.5);
            let mut axis = IDLE_AXIS;
            for _ in 0..512 {
                let demand = speed.advance(baseline, now, false).unwrap();
                axis = demand.throttle.unwrap_or(axis);
                now += Duration::from_secs(2);
                if axis == 16384.0 {
                    break;
                }
            }
            assert_eq!(axis, 16384.0);
            let demand = speed.advance(observed, now, false).unwrap();
            let reduction = axis - demand.throttle.unwrap();
            assert!((1.0..=maximum_reduction).contains(&reduction));
        }
    }

    #[test]
    fn overspeed_deceleration_does_not_trigger_the_fast_thrust_increase() {
        let mut control = stabilising(287.0);
        control.advance(290.059, duration(100.5), false).unwrap();
        let demand = control.advance(289.530, duration(101.513), false).unwrap();
        let increase = demand.throttle.unwrap() - IDLE_AXIS;
        assert!((0.0..=1024.0).contains(&increase));
        assert!(demand.airspeed.is_none());
    }
}
