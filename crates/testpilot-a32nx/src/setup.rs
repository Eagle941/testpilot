//! Per-run sequencing of loading, repositioning and stabilisation.
//!
//! Loading consumes the first frame's observations only for the deadline.
//! Active updates observe flight conditions before commands, then confirm
//! loading and equipment before accepting that frame's flight observations.

use std::time::Duration;

use testpilot_config::InitialisationConfig;
use testpilot_core::{AdapterError, Aircraft, Progress, Simulator};

use crate::InitialisationError;
use crate::equipment::Equipment;
use crate::flight::{Flight, Frame, Phase};
use crate::loading::{self, A32nxLoading};
use crate::overrides::Overrides;

/// Minimum setup allowance, extended once by planned flight travel.
const INITIALISATION_TIMEOUT: Duration = Duration::from_secs(60);

/// One active stage. No controller advances while loading is pending.
#[derive(Debug)]
enum Stage {
    /// No simulator interfaces have been accessed.
    NotStarted,
    /// Stations have been submitted. Wait for the aircraft's computed payload.
    AwaitingPayload(A32nxLoading),
    /// Recheck the confirmed payload just before issuing the two start requests.
    StartLoading(A32nxLoading),
    /// Both requests have been issued. Retain the targets for timeout diagnostics only.
    Loading(A32nxLoading),
    /// Mass was confirmed on the previous update. Observe fresh ramp seeds.
    Loaded,
    /// Equipment and flight conditions must now settle together.
    Active(Phase),
}

/// Initialisation state and temporary controls owned by one armed run.
#[derive(Debug)]
pub struct Setup {
    /// Original request for error reporting, including omitted defaults.
    targets: InitialisationConfig,
    /// Simulator time from which the entire allowance is measured.
    armed_at: Duration,
    /// Last accepted simulator timestamp.
    previous_time: Duration,
    /// Fixed after the first observation.
    timeout: Duration,
    /// The sole owner of sequencing, including the measured pitch approach.
    stage: Stage,
    /// Last mass and balance checks, also required during flight.
    mass: loading::Readiness,
    /// Fixed demands and current equipment readiness.
    equipment: Equipment,
    /// Flight plan, controller history and readiness.
    flight: Flight,
    /// Temporary changes remain retryable regardless of stage.
    overrides: Overrides,
}

impl Aircraft for Setup {
    type Error = InitialisationError;

    fn update(&mut self, sim: &mut dyn Simulator, now: Duration) -> Result<Progress, Self::Error> {
        if matches!(self.stage, Stage::NotStarted) && self.progress() == Progress::Ready {
            return Ok(Progress::Ready);
        }
        self.check_deadline(sim, now)?;
        let frame = match &mut self.stage {
            Stage::NotStarted => self.start(sim, now)?,
            Stage::AwaitingPayload(loading) => {
                if loading.payload_confirmed(sim)? {
                    println!("TESTPILOT: payload confirmed t={:.6} s", now.as_secs_f64());
                    self.stage = Stage::StartLoading(*loading);
                }
                return Ok(Progress::Waiting);
            }
            Stage::StartLoading(loading) => {
                if loading.payload_confirmed(sim)? {
                    loading.start(sim)?;
                    self.stage = Stage::Loading(*loading);
                } else {
                    self.stage = Stage::AwaitingPayload(*loading);
                }
                return Ok(Progress::Waiting);
            }
            Stage::Loading(_) => return self.wait_for_loading(sim, now),
            Stage::Loaded => {
                self.stage = Stage::Active(Phase::Repositioning);
                self.flight.prepare(sim, now, &mut self.equipment)?
            }
            Stage::Active(phase) => self.flight.observe(sim, now, phase, &mut self.equipment)?,
        };
        let Stage::Active(phase) = &mut self.stage else {
            // Payload submission uses the first flight observations only for the deadline.
            return Ok(Progress::Waiting);
        };
        self.flight
            .submit(sim, phase, &frame, &self.equipment, &mut self.overrides)?;
        if let Some(target) = self.targets.mass_balance {
            self.mass.observe(sim, target)?;
        }
        self.equipment.check_readiness(sim)?;
        let configuration_ready = self.mass.is_ready() && self.equipment.is_ready();
        self.flight
            .check_readiness(phase, frame, configuration_ready)?;
        Ok(self.progress())
    }

    fn release(&mut self, simulator: &mut dyn Simulator) -> Result<(), AdapterError> {
        self.overrides.release(simulator)
    }
}

impl Setup {
    /// Resolve the request without simulator I/O. Validation precedes the first write.
    pub fn new(targets: InitialisationConfig, armed_at: Duration) -> Self {
        Self {
            targets,
            armed_at,
            previous_time: armed_at,
            timeout: INITIALISATION_TIMEOUT,
            stage: Stage::NotStarted,
            mass: loading::Readiness::new(targets.mass_balance),
            equipment: Equipment::new(&targets),
            flight: Flight::new(&targets),
            overrides: Overrides::default(),
        }
    }

    /// Validate every requested interface and budget both ramps before any write.
    fn start(
        &mut self,
        sim: &mut dyn Simulator,
        now: Duration,
    ) -> Result<Frame, InitialisationError> {
        // Keep validation order stable if several targets are invalid.
        let controlled = self.flight.controlled();
        self.flight.validate_attitude()?;
        self.equipment
            .validate_interfaces(sim, &self.targets, controlled)?;
        self.flight.validate_path()?;
        let loading = self
            .targets
            .mass_balance
            .map(A32nxLoading::prepare)
            .transpose()?;
        self.equipment.prepare(sim, &self.targets, controlled)?;
        let frame = self.flight.prepare(sim, now, &mut self.equipment)?;
        let seconds = self.flight.timeout_seconds(
            INITIALISATION_TIMEOUT.as_secs_f64(),
            self.equipment.gear_pending(),
        );
        self.timeout = Duration::try_from_secs_f64(seconds)
            .map_err(|_| InitialisationError::InvalidInitialisationDuration { seconds })?;
        if let Some(loading) = loading {
            self.overrides.inhibit_for_loading(sim)?;
            loading.submit_payload(sim)?;
            println!("TESTPILOT: payload submitted t={:.6} s", now.as_secs_f64());
            self.stage = Stage::AwaitingPayload(loading);
        } else {
            self.overrides.inhibit(sim)?;
            self.stage = Stage::Active(Phase::Repositioning);
        }
        Ok(frame)
    }

    /// Loading alone may finish here. Other groups start on the next update.
    fn wait_for_loading(
        &mut self,
        sim: &mut dyn Simulator,
        now: Duration,
    ) -> Result<Progress, InitialisationError> {
        if let Some(target) = self.targets.mass_balance {
            self.mass.observe(sim, target)?;
        }
        if self.mass.is_ready() {
            println!("TESTPILOT: loading complete t={:.6} s", now.as_secs_f64());
            self.stage = Stage::Loaded;
        }
        Ok(self.progress())
    }

    /// All configured groups must be ready on this update.
    fn progress(&self) -> Progress {
        if self.mass.is_ready() && self.equipment.is_ready() && self.flight.is_ready() {
            Progress::Ready
        } else {
            Progress::Waiting
        }
    }

    /// A timeout always precedes commands, even at the exact deadline.
    fn check_deadline(
        &mut self,
        simulator: &mut dyn Simulator,
        now: Duration,
    ) -> Result<(), InitialisationError> {
        if now < self.previous_time {
            return Err(InitialisationError::ClockMovedBackwards {
                previous: self.previous_time,
                current: now,
            });
        }
        self.previous_time = now;
        if now - self.armed_at >= self.timeout {
            return Err(InitialisationError::Timeout {
                timeout: self.timeout,
                targets: Box::new(self.targets),
                pending: self.pending_fields(),
                details: self.timeout_diagnostics(simulator),
            });
        }
        Ok(())
    }

    /// Allocate field names only for timeout reporting.
    fn pending_fields(&self) -> Vec<&'static str> {
        let mut fields = Vec::new();
        if let Some(mass) = self.targets.mass_balance {
            self.mass.append_pending(mass, &mut fields);
        }
        self.equipment.append_pending(&mut fields);
        self.flight.append_pending(&mut fields);
        fields
    }

    /// Fresh diagnostic reads never issue commands or replace the timeout.
    fn timeout_diagnostics(&self, sim: &mut dyn Simulator) -> String {
        let mut output = String::new();
        match &self.stage {
            Stage::AwaitingPayload(loading) => {
                output.push_str(
                    "\n  Waiting for payload confirmation before boarding and refuelling.",
                );
                loading.describe_payload(sim, &mut output);
            }
            Stage::StartLoading(loading) => {
                output.push_str("\n  Payload confirmed on the previous update. Boarding and refuelling have not started.");
                loading.describe_payload(sim, &mut output);
            }
            Stage::Loading(loading) => {
                output.push_str(
                    "\n  Boarding and refuelling requested. Waiting for actual mass and balance.",
                );
                loading.describe_payload(sim, &mut output);
            }
            _ => {}
        }
        if let Some(mass) = self.targets.mass_balance {
            loading::describe(sim, mass, &mut output);
        }
        let natural = self.flight.controlled()
            && matches!(&self.stage, Stage::Active(phase) if phase.released());
        Equipment::describe(sim, &self.targets, natural, &mut output);
        self.flight.describe(sim, natural, &mut output);
        output
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::air_data::{AIRSPEED_MACH, CALIBRATED_AIRSPEED, TRUE_AIRSPEED};
    use crate::altitude::{PLANE_ALTITUDE, PRESSURE_ALTITUDE};
    use crate::flaps::MOVEMENT_VARIABLES;
    use crate::flight_path::{STICK_EVENTS, VERTICAL_SPEED};
    use crate::landing_gear::GEAR_VARIABLES;
    use crate::orientation::{BANK, PITCH, PITCH_RATE, ROLL_RATE};
    use crate::overrides::AIRCRAFT_READY;
    use crate::testing::*;
    use crate::throttle::{IDLE_AXIS, THROTTLE_EVENTS};
    use crate::ths::TRIM_POSITION;
    use testpilot_config::{Altitude, LandingGear, Longitudinal};

    const ATTITUDE_VARIABLES: [&str; 4] = [PITCH, BANK, PITCH_RATE, ROLL_RATE];

    #[test]
    fn loading_reports_requested_fields_then_flight_reports_effective_conditions() {
        let targets = InitialisationConfig {
            ths: Some(1.0),
            calibrated_airspeed: Some(240.0),
            ..TARGETS
        };
        for start_flight in [false, true] {
            let mut sim = flight_simulator();
            let mut setup = Setup::new(targets, Duration::ZERO);
            for (variable, value) in [
                ("L:A32NX_AIRFRAME_ZFW", 60000.0),
                ("L:A32NX_AIRFRAME_GW", 65000.0),
                ("L:A32NX_AIRFRAME_GW_CG_PERCENT_MAC", 25.0),
            ] {
                sim.queue_reads(variable, [value; 3]);
            }
            finish_loading(&mut setup, &mut sim, targets);
            assert!(!sim.writes_to(TRUE_AIRSPEED));
            if start_flight {
                assert_eq!(
                    setup.update(&mut sim, duration(1.0)).unwrap(),
                    Progress::Waiting
                );
            }
            sim.clear_operations();
            let InitialisationError::Timeout { pending, .. } =
                setup.update(&mut sim, duration(60.0)).unwrap_err()
            else {
                panic!("expected timeout")
            };
            if start_flight {
                assert_eq!(pending, ["calibrated_airspeed", "vertical_speed"]);
            } else {
                assert_eq!(pending, ["ths", "calibrated_airspeed"]);
            }
            assert!(write_operations(&sim).is_empty());
        }
    }

    #[test]
    fn mixed_setup_preserves_write_order_and_stops_seeding_at_release() {
        let mut sim = flight_simulator();
        sim.set_reads(CALIBRATED_AIRSPEED, [200.0; 4]);
        let mut setup = Setup::new(
            InitialisationConfig {
                ths: Some(1.0),
                flaps: Some(2),
                landing_gear: Some(LandingGear::Down),
                altitude: Some(Altitude::Pressure(9500.0)),
                calibrated_airspeed: Some(200.0),
                ..Default::default()
            },
            Duration::ZERO,
        );
        let writes = |sim: &FakeSimulator| {
            sim.operations
                .iter()
                .filter_map(|op| match op {
                    Operation::Write { variable, .. } => Some(variable.clone()),
                    _ => None,
                })
                .collect::<Vec<_>>()
        };
        assert_eq!(
            setup.update(&mut sim, Duration::ZERO).unwrap(),
            Progress::Waiting
        );
        assert_eq!(
            writes(&sim),
            [
                AIRCRAFT_READY,
                "K:AXIS_ELEV_TRIM_SET",
                "K:FLAPS_2",
                PITCH,
                PITCH_RATE,
                BANK,
                ROLL_RATE,
                PLANE_ALTITUDE,
                "K:GEAR_DOWN",
                THROTTLE_EVENTS[0],
                THROTTLE_EVENTS[1],
                TRUE_AIRSPEED,
            ]
        );
        for now in [0.1, 0.35] {
            sim.clear_operations();
            setup.update(&mut sim, duration(now)).unwrap();
            assert_eq!(sim.writes_to(AIRCRAFT_READY), now == 0.35);
        }
        assert_eq!(last_write(&sim, AIRCRAFT_READY), 1.0);
        sim.clear_operations();
        assert_eq!(
            setup.update(&mut sim, duration(0.5)).unwrap(),
            Progress::Waiting
        );
        assert_eq!(
            writes(&sim),
            ["K:FLAPS_2", "K:GEAR_DOWN", STICK_EVENTS[0], STICK_EVENTS[1]]
        );
    }

    #[test]
    fn pitch_gear_and_speed_share_airborne_ias_and_mach_observations() {
        use crate::landing_gear::SIM_ON_GROUND;
        let mut sim = flight_simulator();
        let mut setup = Setup::new(
            InitialisationConfig {
                landing_gear: Some(LandingGear::Up),
                calibrated_airspeed: Some(200.0),
                longitudinal: Some(Longitudinal::Pitch(0.0)),
                ..Default::default()
            },
            Duration::ZERO,
        );
        sim.set_reads(CALIBRATED_AIRSPEED, [200.0; 4]);
        for now in [Duration::ZERO, duration(0.1), duration(0.35), duration(0.6)] {
            sim.clear_operations();
            setup.update(&mut sim, now).unwrap();
            for name in [SIM_ON_GROUND, CALIBRATED_AIRSPEED, AIRSPEED_MACH] {
                let reads = sim
                    .operations
                    .iter()
                    .filter(|op| matches!(op, Operation::Read {variable,..} if variable == name));
                assert_eq!(reads.count(), 1, "{name} at {now:?}");
            }
        }
        assert!(sim.writes_to(STICK_EVENTS[0]));
    }

    #[test]
    fn empty_setup_does_not_touch_aircraft() {
        let mut simulator = FakeSimulator::new(Duration::ZERO);
        let mut setup = Setup::new(InitialisationConfig::default(), Duration::ZERO);
        assert_eq!(
            setup.update(&mut simulator, Duration::ZERO).unwrap(),
            Progress::Ready
        );
        setup.release(&mut simulator).unwrap();
        assert!(simulator.operations.is_empty());
    }

    #[test]
    fn configured_interfaces_are_checked_in_native_units_before_the_first_command() {
        use crate::overrides::DEVELOPER_STATE;
        let targets = InitialisationConfig {
            ths: Some(1.0),
            flaps: Some(2),
            landing_gear: Some(LandingGear::Down),
            ..TARGETS
        };
        let mut simulator = lever_simulator();
        simulator.queue_reads(TRIM_POSITION, [0.0]);
        let mut setup = Setup::new(targets, Duration::ZERO);
        finish_loading(&mut setup, &mut simulator, targets);
        let reads: Vec<_> = simulator
            .operations
            .iter()
            .take_while(|op| matches!(op, Operation::Read { .. }))
            .collect();
        let expected = [
            (GEAR_VARIABLES[0], None),
            (GEAR_VARIABLES[1], None),
            (TRIM_POSITION, None),
            (MOVEMENT_VARIABLES[0], None),
            (MOVEMENT_VARIABLES[1], None),
            (CALIBRATED_AIRSPEED, Some("knots")),
            (AIRSPEED_MACH, Some("mach")),
            (DEVELOPER_STATE, None),
        ];
        assert_eq!(reads.len(), expected.len());
        for (name, expected_unit) in expected {
            assert!(
                reads.iter().any(|op| matches!(op,
                    Operation::Read { variable, unit } if variable == name && unit.as_deref() == expected_unit
                )),
                "missing {name}"
            );
        }
    }

    #[test]
    fn invalid_programmatic_detents_are_rejected_before_writes() {
        let mut simulator = lever_simulator();
        let targets = InitialisationConfig {
            flaps: Some(5),
            ..Default::default()
        };
        let mut initialiser = Setup::new(targets, Duration::ZERO);
        simulator.clear_operations();
        assert!(matches!(
            initialiser.update(&mut simulator, Duration::ZERO),
            Err(InitialisationError::InvalidFlapsTarget { detent: 5 })
        ));
        assert!(simulator.operations.is_empty());
    }

    #[test]
    fn trim_settling_does_not_restart_steady_airspeed_verification() {
        let mut simulator = flight_simulator();
        let targets = InitialisationConfig {
            ths: Some(1.0),
            calibrated_airspeed: Some(250.0),
            ..Default::default()
        };
        let mut aircraft = Setup::new(targets, duration(100.0));
        for tick in 0..=20 {
            simulator.clear_operations();
            simulator.set_reads(CALIBRATED_AIRSPEED, [250.0]);
            let trim = if tick < 13 {
                f64::from(tick)
            } else {
                5.0 / 17.5 * 100.0
            };
            simulator.set_reads("L:A32NX_HYD_TRIM_WHEEL_PERCENT", [trim]);
            let progress = aircraft
                .update(&mut simulator, duration(100.0 + f64::from(tick) * 0.5))
                .unwrap();
            assert_eq!(simulator.writes_to(TRUE_AIRSPEED), tick <= 2);
            assert_eq!(progress == Progress::Ready, tick == 20);
            if tick >= 11 {
                assert!(!aircraft.pending_fields().contains(&"calibrated_airspeed"));
            }
        }
    }

    #[test]
    fn trim_and_flight_setup_check_the_shared_trim_interface_once() {
        let mut simulator = flight_simulator();
        let targets = InitialisationConfig {
            ths: Some(1.0),
            calibrated_airspeed: Some(250.0),
            ..Default::default()
        };
        let mut setup = Setup::new(targets, Duration::ZERO);
        setup.update(&mut simulator, Duration::ZERO).unwrap();
        assert_eq!(
            simulator
                .operations
                .iter()
                .filter(
                    |op| matches!(op, Operation::Read {variable, ..} if variable == TRIM_POSITION)
                )
                .count(),
            1
        );
    }

    #[test]
    fn live_flight_controls_never_overlap_airspeed_altitude_or_attitude_setters() {
        let mut simulator = flight_simulator();
        let targets = InitialisationConfig {
            altitude: Some(Altitude::Pressure(10000.0)),
            calibrated_airspeed: Some(250.0),
            ..InitialisationConfig::default()
        };
        let mut aircraft = Setup::new(targets, duration(100.0));
        let mut geometric = 9500.0;
        let mut speed = 240.0;
        let mut released = false;
        let mut natural_updates = 0;
        for frame in 0..400 {
            if released {
                speed -= 0.02;
            }
            simulator.set_reads(PRESSURE_ALTITUDE, [geometric - 500.0]);
            simulator.set_reads(PLANE_ALTITUDE, [geometric]);
            simulator.set_reads(CALIBRATED_AIRSPEED, [speed]);
            simulator.set_reads(PITCH, [if released { -3.0 } else { 0.0 }]);
            simulator.set_reads(PITCH_RATE, [if released { -0.2 } else { 0.0 }]);
            simulator.set_reads(VERTICAL_SPEED, [if released { 120.0 } else { 0.0 }]);
            simulator.clear_operations();
            aircraft
                .update(&mut simulator, duration(100.0 + f64::from(frame) * 0.04))
                .unwrap();
            if released {
                for forbidden in [
                    TRUE_AIRSPEED,
                    PLANE_ALTITUDE,
                    PITCH,
                    PITCH_RATE,
                    BANK,
                    ROLL_RATE,
                    "K:AXIS_ELEV_TRIM_SET",
                ] {
                    assert!(
                        !simulator.writes_to(forbidden),
                        "{forbidden} competes with live flight controls"
                    );
                }
                for allowed in STICK_EVENTS {
                    assert!(simulator.writes_to(allowed));
                }
                natural_updates += 1;
                if natural_updates == 100 {
                    break;
                }
            } else {
                if simulator.writes_to(PLANE_ALTITUDE) {
                    geometric = last_write(&simulator, PLANE_ALTITUDE);
                }
                if simulator.writes_to(TRUE_AIRSPEED) {
                    speed = last_write(&simulator, TRUE_AIRSPEED);
                }
                released = simulator.writes_to(AIRCRAFT_READY)
                    && last_write(&simulator, AIRCRAFT_READY) == 1.0;
            }
        }
        assert_eq!(natural_updates, 100);
    }

    #[test]
    fn altitude_setup_seeds_attitude_then_releases_it_to_the_flight_controls() {
        let mut simulator = flight_simulator();
        let targets = InitialisationConfig {
            altitude: Some(Altitude::Pressure(10000.0)),
            ..InitialisationConfig::default()
        };
        simulator.set_reads(PRESSURE_ALTITUDE, [10000.0; 3]);
        simulator.set_reads("A:PLANE PITCH DEGREES", [-12.0; 3]);
        simulator.set_reads("A:PLANE BANK DEGREES", [35.0; 3]);
        simulator.set_reads("A:ROTATION VELOCITY BODY X", [-2.0; 3]);
        simulator.set_reads("A:ROTATION VELOCITY BODY Z", [3.0; 3]);
        let mut aircraft = Setup::new(targets, duration(100.0));
        aircraft.update(&mut simulator, duration(100.0)).unwrap();
        for variable in ATTITUDE_VARIABLES {
            assert_eq!(last_write(&simulator, variable), 0.0);
        }
        for now in [100.25, 100.75] {
            simulator.clear_operations();
            aircraft.update(&mut simulator, duration(now)).unwrap();
            for variable in ATTITUDE_VARIABLES.into_iter().chain([PLANE_ALTITUDE]) {
                assert!(!simulator.writes_to(variable));
            }
            for event in STICK_EVENTS {
                assert!(simulator.writes_to(event));
            }
        }
        assert!(last_write(&simulator, STICK_EVENTS[1]) < 0.0);
    }

    #[test]
    fn airspeed_only_setup_observes_flight_path_without_altitude_io() {
        let mut simulator = flight_simulator();
        let targets = InitialisationConfig {
            calibrated_airspeed: Some(250.0),
            ..InitialisationConfig::default()
        };
        let mut aircraft = Setup::new(targets, Duration::ZERO);
        simulator.clear_operations();
        aircraft.update(&mut simulator, Duration::ZERO).unwrap();
        for variable in [PRESSURE_ALTITUDE, PLANE_ALTITUDE] {
            assert!(!simulator.operations.iter().any(|op| match op {
                Operation::Read { variable: name, .. }
                | Operation::Write { variable: name, .. } => name == variable,
                _ => false,
            }));
        }
        for variable in ATTITUDE_VARIABLES {
            assert!(simulator.writes_to(variable));
        }
        assert_eq!(simulator.operations.iter().filter(|operation|
            matches!(operation, Operation::Read { variable, .. } if variable == VERTICAL_SPEED)
        ).count(), 1);
    }

    #[test]
    fn invalid_programmatic_bank_targets_fail_before_simulator_commands() {
        for value in [
            f64::NAN,
            f64::INFINITY,
            f64::NEG_INFINITY,
            -180.001,
            180.001,
        ] {
            let mut simulator = flight_simulator();
            simulator.clear_operations();
            let targets = InitialisationConfig {
                roll: Some(value),
                ..InitialisationConfig::default()
            };
            let error = Setup::new(targets, Duration::ZERO)
                .update(&mut simulator, Duration::ZERO)
                .unwrap_err();
            assert!(matches!(
                error,
                InitialisationError::InvalidAttitudeTarget { field: "roll", .. }
            ));
            assert!(simulator.operations.is_empty());
        }
    }

    #[test]
    fn inhibited_aircraft_cannot_accumulate_throttle_demand_before_release() {
        let mut simulator = flight_simulator();
        let targets = InitialisationConfig {
            altitude: Some(Altitude::Pressure(31089.0)),
            calibrated_airspeed: Some(287.0),
            ..InitialisationConfig::default()
        };
        let mut aircraft = Setup::new(targets, duration(100.0));
        for now in [100.0, 100.5, 101.0, 102.0, 104.0, 106.0, 108.0, 110.0] {
            simulator.set_reads(CALIBRATED_AIRSPEED, [250.0 - (now - 100.0) * 0.5]);
            simulator.clear_operations();
            aircraft.update(&mut simulator, duration(now)).unwrap();
            assert!(!simulator.writes_to(STICK_EVENTS[0]));
            for event in THROTTLE_EVENTS {
                if simulator.writes_to(event) {
                    assert_eq!(last_write(&simulator, event), IDLE_AXIS);
                }
            }
        }
        simulator.set_reads(PRESSURE_ALTITUDE, [31089.0]);
        simulator.set_reads(PLANE_ALTITUDE, [31589.0]);
        simulator.set_reads(CALIBRATED_AIRSPEED, [287.0]);
        aircraft.update(&mut simulator, duration(146.0)).unwrap();
        assert_eq!(last_write(&simulator, AIRCRAFT_READY), 1.0);
        for (now, speed) in [(146.5, 287.0), (148.5, 286.4)] {
            simulator.set_reads(PRESSURE_ALTITUDE, [31089.0]);
            simulator.set_reads(PLANE_ALTITUDE, [31589.0]);
            simulator.set_reads(CALIBRATED_AIRSPEED, [speed]);
            simulator.clear_operations();
            aircraft.update(&mut simulator, duration(now)).unwrap();
        }
        for event in THROTTLE_EVENTS {
            assert!(last_write(&simulator, event) > IDLE_AXIS);
        }
    }

    #[test]
    fn completed_speed_ramp_keeps_correcting_tas_until_computers_are_released() {
        let mut simulator = flight_simulator();
        let targets = InitialisationConfig {
            altitude: Some(Altitude::Pressure(31089.0)),
            calibrated_airspeed: Some(287.0),
            ..InitialisationConfig::default()
        };
        let mut aircraft = Setup::new(targets, duration(100.0));
        let mut speed = 287.0;
        let mut last_tas_at = 100.0;
        let mut released_at = None;
        for tick in 0..=96 {
            let elapsed = f64::from(tick) * 0.5;
            let now = 100.0 + elapsed;
            let altitude = (9500.0 + 500.0 * elapsed).min(31089.0);
            if tick != 0 {
                // The log shows about -3.3 kt/s during the inhibited handoff gap.
                // This synthetic setter has no bias; engine feedback remains disabled.
                speed -= 3.3 * 0.5;
            }
            simulator.set_reads(PRESSURE_ALTITUDE, [altitude]);
            simulator.set_reads(PLANE_ALTITUDE, [altitude + 500.0]);
            simulator.set_reads(CALIBRATED_AIRSPEED, [speed]);
            simulator.clear_operations();
            aircraft.update(&mut simulator, duration(now)).unwrap();
            if simulator.writes_to(TRUE_AIRSPEED) {
                speed = last_write(&simulator, TRUE_AIRSPEED);
                last_tas_at = now;
            }
            for event in THROTTLE_EVENTS {
                if simulator.writes_to(event) {
                    assert_eq!(last_write(&simulator, event), IDLE_AXIS);
                }
            }
            assert!(
                (speed - 287.0).abs() <= 5.0,
                "speed escaped during inhibited altitude travel: time={now}, speed={speed}"
            );
            if simulator.writes_to(AIRCRAFT_READY) && last_write(&simulator, AIRCRAFT_READY) == 1.0
            {
                assert!(now - last_tas_at <= 1.0);
                released_at = Some(now);
                break;
            }
        }
        let released_at = released_at.unwrap();
        assert!(released_at >= 145.0);
        for offset in [0.5, 1.0, 1.5, 2.0] {
            simulator.set_reads(PRESSURE_ALTITUDE, [31089.0]);
            simulator.set_reads(PLANE_ALTITUDE, [31589.0]);
            simulator.set_reads(CALIBRATED_AIRSPEED, [speed - 0.2 * offset]);
            simulator.clear_operations();
            aircraft
                .update(&mut simulator, duration(released_at + offset))
                .unwrap();
            assert!(!simulator.writes_to(TRUE_AIRSPEED));
        }
    }

    fn finish_loading(
        initialiser: &mut Setup,
        simulator: &mut FakeSimulator,
        targets: InitialisationConfig,
    ) {
        let mass = targets.mass_balance.unwrap();
        for (variable, value) in [
            ("L:A32NX_AIRFRAME_ZFW", mass.zfw),
            ("L:A32NX_AIRFRAME_GW", mass.gw),
            ("L:A32NX_AIRFRAME_GW_CG_PERCENT_MAC", mass.gwcg),
        ] {
            simulator
                .reads
                .entry(variable.to_owned())
                .or_default()
                .push_front(value);
        }
        assert_eq!(
            initialiser.update(simulator, Duration::ZERO).unwrap(),
            Progress::Waiting
        );
        payload_observations(simulator, mass.zfw, 23.94);
        for time in [0.01, 0.02, 0.03] {
            assert_eq!(
                initialiser.update(simulator, duration(time)).unwrap(),
                Progress::Waiting
            );
        }
        assert!(matches!(initialiser.stage, Stage::Loaded));
    }

    #[test]
    fn ths_and_flight_path_reject_out_of_range_trim_percentages() {
        for flight_setup in [false, true] {
            for percent in [-0.01, 100.01] {
                let mut simulator = flight_simulator();
                let targets = InitialisationConfig {
                    ths: (!flight_setup).then_some(1.0),
                    longitudinal: flight_setup.then_some(Longitudinal::VerticalSpeed(0.)),
                    ..InitialisationConfig::default()
                };
                let mut aircraft = Setup::new(targets, duration(100.0));
                aircraft.update(&mut simulator, duration(100.0)).unwrap();
                simulator.set_reads(crate::ths::TRIM_POSITION, [percent]);
                let result = aircraft.update(&mut simulator, duration(100.5));
                assert!(
                    matches!(result, Err(InitialisationError::InvalidReadback { variable: crate::ths::TRIM_POSITION, value, .. }) if value == percent)
                );
            }
        }
    }

    #[test]
    fn readiness_checks_every_configured_group_even_while_waiting() {
        let targets = InitialisationConfig {
            ths: Some(1.0),
            flaps: Some(2),
            landing_gear: Some(LandingGear::Down),
            ..TARGETS
        };
        let ready_values = [
            ("L:A32NX_AIRFRAME_ZFW", 60000.0),
            ("L:A32NX_AIRFRAME_GW", 65000.0),
            ("L:A32NX_AIRFRAME_GW_CG_PERCENT_MAC", 25.0),
            ("L:A32NX_HYD_TRIM_WHEEL_PERCENT", 5.0 * 100.0 / 17.5),
            (MOVEMENT_VARIABLES[0], 0.0),
            (MOVEMENT_VARIABLES[1], 0.0),
            (GEAR_VARIABLES[0], packed(DOWN, 3)),
            (GEAR_VARIABLES[1], packed(DOWN, 0)),
        ];
        for waiting in [
            None,
            Some(("L:A32NX_AIRFRAME_ZFW", 60101.0)),
            Some(("L:A32NX_AIRFRAME_GW", 65101.0)),
            Some(("L:A32NX_AIRFRAME_GW_CG_PERCENT_MAC", 26.0)),
            Some(("L:A32NX_HYD_TRIM_WHEEL_PERCENT", 0.0)),
            Some((MOVEMENT_VARIABLES[0], 1.0)),
            Some((MOVEMENT_VARIABLES[1], 1.0)),
            Some((GEAR_VARIABLES[0], packed(DOWN, 0))),
        ] {
            let mut simulator = FakeSimulator::new(Duration::ZERO);
            for (variable, ready_value) in ready_values {
                let actual = match waiting {
                    Some((source, value)) if source == variable => value,
                    _ => ready_value,
                };
                simulator.queue_reads(variable, [actual; 2]);
            }
            let mut initialiser = Setup::new(targets, Duration::ZERO);
            finish_loading(&mut initialiser, &mut simulator, targets);
            simulator.clear_operations();
            assert_eq!(
                initialiser
                    .update(&mut simulator, duration(1.0))
                    .map(|p| p == Progress::Ready)
                    .unwrap(),
                waiting.is_none(),
                "waiting group: {waiting:?}"
            );
            assert_eq!(
                simulator.operations[simulator.operations.len() - ready_values.len()..],
                ready_values.map(|(variable, _)| Operation::Read {
                    variable: variable.to_owned(),
                    unit: None,
                })
            );
        }
    }

    #[test]
    fn later_malformed_readback_fails_after_an_unsettled_mass() {
        let targets = InitialisationConfig {
            flaps: Some(2),
            ..TARGETS
        };
        let mut simulator = FakeSimulator::new(Duration::ZERO);
        for (variable, value) in [
            ("L:A32NX_AIRFRAME_ZFW", 61000.0),
            ("L:A32NX_AIRFRAME_GW", 65000.0),
            ("L:A32NX_AIRFRAME_GW_CG_PERCENT_MAC", 25.0),
            (MOVEMENT_VARIABLES[0], 0.0),
            (MOVEMENT_VARIABLES[1], 2.0),
        ] {
            simulator.queue_reads(variable, [value; 2]);
        }
        let mut initialiser = Setup::new(targets, Duration::ZERO);
        finish_loading(&mut initialiser, &mut simulator, targets);
        simulator.clear_operations();
        assert!(matches!(
            initialiser.update(&mut simulator, duration(1.0)),
            Err(InitialisationError::InvalidReadback { variable, value: 2.0, .. })
                if variable == MOVEMENT_VARIABLES[1]
        ));
        assert!(simulator.operations.len() >= 5);
        assert!(
            simulator
                .operations
                .iter()
                .rev()
                .take(5)
                .all(|operation| matches!(operation, Operation::Read { unit: None, .. }))
        );
    }

    #[test]
    fn speed_waits_at_200_knots_for_gear_locks_and_closed_doors() {
        for target in [200.0, 287.0] {
            let mut simulator = flight_simulator();
            let targets = InitialisationConfig {
                landing_gear: Some(LandingGear::Up),
                calibrated_airspeed: Some(target),
                ..InitialisationConfig::default()
            };
            let mut aircraft = Setup::new(targets, duration(100.0));
            for (now, word) in [
                (100.0, DOWN),
                (100.25, DOWN),
                (101.0, 1 << 16), // Up selection and uplocks alone do not confirm closed doors.
                (101.25, 1 << 16),
                (102.0, 1 << 16),
                (103.0, 0),
                (104.0, 0),
            ] {
                simulator.set_reads(CALIBRATED_AIRSPEED, [200.0]);
                for variable in GEAR_VARIABLES {
                    simulator.set_reads(variable, [packed(word, 3); 2]);
                }
                simulator.clear_operations();
                aircraft.update(&mut simulator, duration(now)).unwrap();
                let pending = aircraft.pending_fields();
                assert_eq!(simulator.operations.iter().filter(|op|
                    matches!(op, Operation::Read { variable, .. } if variable == CALIBRATED_AIRSPEED)
                ).count(), 1);
                assert_eq!(pending.contains(&"landing_gear"), word != 0);
                assert!(pending.contains(&"calibrated_airspeed"));
                if target == 200.0 {
                    assert_eq!(simulator.writes_to(TRUE_AIRSPEED), now <= 101.0);
                }
                if simulator.writes_to(TRUE_AIRSPEED) {
                    let demand = last_write(&simulator, TRUE_AIRSPEED);
                    assert!((demand - if now == 104.0 { 205.0 } else { 200.0 }).abs() < 1e-9);
                }
            }
            assert_eq!(simulator.writes_to(TRUE_AIRSPEED), target > 200.0);
        }
    }

    #[test]
    fn altitude_feedback_corrects_inside_the_acceptance_band_without_widening_it() {
        for error in [-10.26_f64, -8.0, -4.0, 4.0, 8.0, 10.26] {
            let mut simulator = flight_simulator();
            let targets = InitialisationConfig {
                altitude: Some(Altitude::Pressure(31089.0)),
                ..InitialisationConfig::default()
            };
            let mut aircraft = Setup::new(targets, duration(100.0));
            simulator.set_reads(PRESSURE_ALTITUDE, [31089.0]);
            simulator.set_reads(PLANE_ALTITUDE, [31589.0]);
            aircraft.update(&mut simulator, duration(100.0)).unwrap();
            for tick in 1..=8 {
                simulator.set_reads(PRESSURE_ALTITUDE, [31089.0 - error]);
                simulator.set_reads(PLANE_ALTITUDE, [31589.0 - error]);
                simulator.clear_operations();
                aircraft
                    .update(&mut simulator, duration(100.0 + f64::from(tick) * 0.5))
                    .unwrap();
                if tick >= 2 {
                    let pitch_axis = last_write(&simulator, STICK_EVENTS[0]);
                    if error.abs() > 5.0 {
                        assert_eq!(pitch_axis.signum(), -error.signum());
                        assert!(pitch_axis.abs() <= 82.0);
                    } else {
                        assert_eq!(pitch_axis, 0.0);
                    }
                }
            }

            let pending = aircraft.pending_fields();
            assert_eq!(pending.contains(&"pressure_altitude"), error.abs() > 10.0);
            assert_eq!(pending.contains(&"vertical_speed"), error.abs() > 10.0);
        }
    }

    #[test]
    fn speed_and_flight_path_keep_independent_dwell_intervals_and_both_gate_playback() {
        for (altitude_error, vertical_speed, bank) in
            [(10.26, 0.0, 0.0), (0.0, 150.0, 0.0), (0.0, 0.0, 1.0)]
        {
            let mut simulator = flight_simulator();
            let targets = InitialisationConfig {
                altitude: Some(Altitude::Pressure(31089.0)),
                calibrated_airspeed: Some(287.0),
                ..InitialisationConfig::default()
            };
            let mut aircraft = Setup::new(targets, duration(100.0));
            for tick in 0..=16 {
                let disturbed = (3..10).contains(&tick);
                let error = if disturbed { altitude_error } else { 0.0 };
                simulator.set_reads(PRESSURE_ALTITUDE, [31089.0 - error]);
                simulator.set_reads(PLANE_ALTITUDE, [31589.0 - error]);
                simulator.set_reads(
                    CALIBRATED_AIRSPEED,
                    [if tick == 0 { 287.0 } else { 287.84 }],
                );
                simulator.set_reads(
                    VERTICAL_SPEED,
                    [if disturbed { vertical_speed } else { 0.0 }],
                );
                simulator.set_reads(
                    "A:PLANE BANK DEGREES",
                    [if disturbed { -bank } else { 0.0 }],
                );
                let progress = aircraft
                    .update(&mut simulator, duration(100.0 + f64::from(tick) * 0.5))
                    .unwrap();

                assert_eq!(progress == Progress::Ready, tick == 16);
                let pending = aircraft.pending_fields();
                if tick >= 11 {
                    assert!(!pending.contains(&"calibrated_airspeed"));
                }
                assert_eq!(
                    !pending.contains(&"vertical_speed"),
                    tick == 16,
                    "flight path became ready before its own three-second dwell: tick={tick}"
                );
            }
            simulator.set_reads(PRESSURE_ALTITUDE, [31089.0]);
            simulator.set_reads(PLANE_ALTITUDE, [31589.0]);
            simulator.set_reads(CALIBRATED_AIRSPEED, [290.0]);
            simulator.set_reads("A:PLANE BANK DEGREES", [0.0]);
            simulator.set_reads(VERTICAL_SPEED, [0.0]);
            assert_eq!(
                aircraft.update(&mut simulator, duration(108.1)).unwrap(),
                Progress::Waiting
            );
            assert_eq!(aircraft.pending_fields(), ["calibrated_airspeed"]);
        }
    }

    #[test]
    fn altitude_readiness_requires_both_level_angles_and_small_rotation_with_inclusive_bounds() {
        for (variable, tolerance) in [
            ("A:PLANE PITCH DEGREES", 0.5),
            ("A:PLANE BANK DEGREES", 0.5),
            ("A:ROTATION VELOCITY BODY X", 0.1),
            ("A:ROTATION VELOCITY BODY Z", 0.1),
        ] {
            for (actual, ready) in [
                (-tolerance, true),
                (tolerance, true),
                (-tolerance - 0.0001, false),
                (tolerance + 0.0001, false),
            ] {
                let mut simulator = flight_simulator();
                simulator.set_reads(PRESSURE_ALTITUDE, [10000.0]);
                simulator.set_reads(variable, [actual]);
                let targets = InitialisationConfig {
                    altitude: Some(Altitude::Pressure(10000.0)),
                    ..InitialisationConfig::default()
                };
                let mut aircraft = Setup::new(targets, Duration::ZERO);
                aircraft.update(&mut simulator, Duration::ZERO).unwrap();
                let pending = aircraft.pending_fields();
                assert_eq!(
                    !pending.contains(&"pressure_altitude"),
                    ready,
                    "{variable} readback {actual}"
                );
                assert!(
                    simulator
                        .operations
                        .iter()
                        .skip_while(|op| matches!(op, Operation::Read { .. }))
                        .all(|op| matches!(op, Operation::Write { .. })),
                    "readiness must use pre-write observations"
                );
            }
        }
    }

    #[test]
    fn timeout_diagnostics_omit_inclusive_tolerances_and_wrap_roll_like_readiness() {
        let mut simulator = flight_simulator();
        let targets = InitialisationConfig {
            mass_balance: TARGETS.mass_balance,
            altitude: Some(Altitude::Pressure(10000.0)),
            calibrated_airspeed: Some(250.0),

            roll: Some(180.0),
            ..InitialisationConfig::default()
        };
        for (variable, value) in [
            ("L:A32NX_AIRFRAME_ZFW", 60100.0),
            ("L:A32NX_AIRFRAME_GW", 64900.0),
            ("L:A32NX_AIRFRAME_GW_CG_PERCENT_MAC", 25.01),
            (PRESSURE_ALTITUDE, 10010.0),
            (CALIBRATED_AIRSPEED, 249.0),
            ("A:PLANE PITCH DEGREES", -0.5),
            ("A:PLANE BANK DEGREES", 180.0),
            ("A:ROTATION VELOCITY BODY X", 0.1),
            ("A:ROTATION VELOCITY BODY Z", -0.1),
        ] {
            simulator.set_reads(variable, [value]);
        }
        let mut initialiser = Setup::new(targets, Duration::ZERO);
        simulator.clear_operations();
        let InitialisationError::Timeout { details, .. } = initialiser
            .update(&mut simulator, duration(60.0))
            .unwrap_err()
        else {
            panic!("expected timeout")
        };
        assert!(details.is_empty(), "{details}");
        assert!(write_operations(&simulator).is_empty());
        for (variable, value) in [
            ("L:A32NX_AIRFRAME_ZFW", 59899.0),
            ("L:A32NX_AIRFRAME_GW", 65101.0),
            ("L:A32NX_AIRFRAME_GW_CG_PERCENT_MAC", 25.02),
        ] {
            simulator.set_reads(variable, [value]);
        }
        let message = Setup::new(TARGETS, Duration::ZERO)
            .update(&mut simulator, duration(60.0))
            .unwrap_err()
            .to_string();
        assert!(message.contains(
            "zfw: target=60000.0000 kg, current=59899.0000 kg, difference(target-current)=+101.0000 kg"
        ));
        assert!(message.contains(
            "gw: target=65000.0000 kg, current=65101.0000 kg, difference(target-current)=-101.0000 kg"
        ));
        assert!(message.contains("gwcg: target=25.0000 % MAC, current=25.0200 % MAC, difference(target-current)=-0.0200 % MAC"));
    }

    #[test]
    fn backwards_time_stops_setup_before_any_simulator_io() {
        let mut simulator = flight_simulator();
        let mut setup = Setup::new(
            InitialisationConfig {
                calibrated_airspeed: Some(250.),
                ..Default::default()
            },
            duration(100.),
        );
        assert_eq!(
            setup.update(&mut simulator, duration(102.)).unwrap(),
            Progress::Waiting
        );
        simulator.clear_operations();
        assert!(
            matches!(setup.update(&mut simulator,duration(101.)),Err(InitialisationError::ClockMovedBackwards{previous, current}) if previous==duration(102.) && current==duration(101.))
        );
        assert!(simulator.operations.is_empty());
    }
}
