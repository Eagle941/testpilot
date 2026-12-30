//! Integration fixtures for the host gauge.
use std::cell::RefCell;
use std::collections::VecDeque;
use std::fs;
use std::path::{Path, PathBuf};
use std::rc::Rc;
use std::sync::atomic::{AtomicU64, Ordering};
use std::time::Duration;
use testpilot_a32nx::{
    InitialisationError,
    testing::{
        Failure, FakeSimulator, Operation, duration, flight_observations, last_write,
        lever_simulator, packed, payload_observations, write_operations,
    },
};
use testpilot_config::{Altitude, LandingGear, Longitudinal};
use testpilot_core::{AdapterError, Simulator};

type Runtime = testpilot::Runtime<SharedSimulator>;
mod equipment;
mod flight;
mod loading;
mod replay;
mod speed;

// Expected simulator interfaces are independent of the production mappings.
const ARMED_VARIABLE: &str = "L:REPLAYER_ARMED";
const AIRCRAFT_READY: &str = "L:A32NX_IS_READY";
const DEVELOPER_STATE: &str = "L:A32NX_DEVELOPER_STATE";
const CALIBRATED_AIRSPEED: &str = "A:AIRSPEED INDICATED";
const TRUE_AIRSPEED: &str = "A:AIRSPEED TRUE";
const PLANE_ALTITUDE: &str = "A:PLANE ALTITUDE";
const PLANE_ALT_ABOVE_GROUND: &str = "A:PLANE ALT ABOVE GROUND";
const PRESSURE_ALTITUDE: &str = "A:PRESSURE ALTITUDE";
const VERTICAL_SPEED: &str = "A:VERTICAL SPEED";
const SIM_ON_GROUND: &str = "A:SIM ON GROUND";
const AIRSPEED_MACH: &str = "A:AIRSPEED MACH";
const PITCH: &str = "A:PLANE PITCH DEGREES";
const BANK: &str = "A:PLANE BANK DEGREES";
const PITCH_RATE: &str = "A:ROTATION VELOCITY BODY X";
const ROLL_RATE: &str = "A:ROTATION VELOCITY BODY Z";
const ATTITUDE_VARIABLES: [&str; 4] = [PITCH, BANK, PITCH_RATE, ROLL_RATE];
const TRIM_POSITION: &str = "L:A32NX_HYD_TRIM_WHEEL_PERCENT";
const GEAR_VARIABLES: [&str; 2] = [
    "L:A32NX_LGCIU_1_DISCRETE_WORD_1",
    "L:A32NX_LGCIU_2_DISCRETE_WORD_1",
];
const DOWN: u32 = (1 << 28) | (0b111 << 22);
const MOVEMENT_VARIABLES: [&str; 2] = ["L:A32NX_IS_FLAPS_MOVING", "L:A32NX_IS_SLATS_MOVING"];
const THROTTLE_EVENTS: [&str; 2] = ["K:THROTTLE1_AXIS_SET_EX1", "K:THROTTLE2_AXIS_SET_EX1"];
const IDLE_AXIS: f64 = -8192.0;
const STICK_EVENTS: [&str; 2] = ["K:AXIS_ELEVATOR_SET", "K:AXIS_AILERONS_SET"];

#[derive(Debug, Clone)]
struct SharedSimulator(SimulatorHandle);

type SimulatorHandle = Rc<RefCell<FakeSimulator>>;

impl Simulator for SharedSimulator {
    fn validate_wind(&self, wind: [f32; 3]) -> Result<(), AdapterError> {
        self.0.borrow().validate_wind(wind)
    }

    fn write_wind(&mut self, wind: [f32; 3]) -> Result<(), AdapterError> {
        self.0.borrow_mut().write_wind(wind)
    }

    fn read_string(&mut self, variable: &str) -> Result<String, AdapterError> {
        self.0.borrow_mut().read_string(variable)
    }

    fn simulation_time(&self) -> Result<Duration, AdapterError> {
        self.0.borrow().simulation_time()
    }

    fn write(
        &mut self,
        variable: &str,
        value: f64,
        unit: Option<&str>,
    ) -> Result<(), AdapterError> {
        self.0.borrow_mut().write(variable, value, unit)
    }

    fn read(&mut self, variable: &str, unit: Option<&str>) -> Result<f64, AdapterError> {
        self.0.borrow_mut().read(variable, unit)
    }
}

fn observations(
    simulator: &SimulatorHandle,
    variable: &str,
    values: impl IntoIterator<Item = f64>,
) {
    simulator.borrow_mut().set_reads(variable, values);
}

fn writes_to(simulator: &SimulatorHandle, variable: &str) -> bool {
    simulator.borrow().writes_to(variable)
}

const CONFIG: &str = r#"format_version = 1
input_file = "scenario.csv"

[inject.0]
name = "sidestick_pitch_position"
variable = "K:AXIS_ELEVATOR_SET"
source_range = [-100.0, 100.0]
simulator_range = [-1.0, 1.0]

[record.0]
name = "pitch"
variable = "A:PLANE PITCH DEGREES"
unit = "radians"

[record.1]
name = "elevator_position"
variable = "L:ELEVATOR_POSITION"
"#;

const SCENARIO: &str =
    "sidestick_pitch_position.time,sidestick_pitch_position.value\n0,0\n1,100\n2,0\n";

static NEXT_FIXTURE_ID: AtomicU64 = AtomicU64::new(0);

#[derive(Debug)]
struct Fixture {
    directory: PathBuf,
    config_path: PathBuf,
}

impl Fixture {
    fn new(config: &str) -> Self {
        let id = NEXT_FIXTURE_ID.fetch_add(1, Ordering::Relaxed);
        let directory =
            std::env::temp_dir().join(format!("replay-gauge-runtime-{}-{id}", std::process::id()));
        fs::create_dir_all(&directory)
            .unwrap_or_else(|error| panic!("failed to create fixture directory: {error}"));
        let config_path = directory.join("replayer_config.toml");
        fs::write(&config_path, config)
            .unwrap_or_else(|error| panic!("failed to write fixture config: {error}"));
        fs::write(directory.join("scenario.csv"), SCENARIO)
            .unwrap_or_else(|error| panic!("failed to write fixture scenario: {error}"));

        Self {
            directory,
            config_path,
        }
    }

    fn clear_telemetry_files(&self) {
        for entry in fs::read_dir(&self.directory)
            .unwrap_or_else(|error| panic!("failed to list fixture directory: {error}"))
            .filter_map(Result::ok)
        {
            let path = entry.path();
            if path
                .file_name()
                .and_then(|name| name.to_str())
                .is_some_and(|name| name.starts_with("telemetry_") && name.ends_with(".csv"))
            {
                fs::remove_file(&path).unwrap_or_else(|error| {
                    panic!("failed to remove old telemetry file {:?}: {error}", path)
                });
            }
        }
    }

    // Preserve the previous run without colliding with a new file in the same UTC second.
    fn archive_telemetry(&self) -> PathBuf {
        let archive = self.directory.join("previous.csv");
        fs::rename(telemetry_path(&self.directory), &archive).unwrap();
        archive
    }

    fn telemetry_contents(&self) -> String {
        let path = telemetry_path(&self.directory);
        fs::read_to_string(path)
            .unwrap_or_else(|error| panic!("failed to read telemetry fixture: {error}"))
    }
}

impl Drop for Fixture {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.directory);
    }
}

fn telemetry_path(directory: &Path) -> PathBuf {
    fs::read_dir(directory)
        .unwrap_or_else(|error| panic!("failed to list fixture directory: {error}"))
        .filter_map(Result::ok)
        .map(|entry| entry.path())
        .find(|path| {
            path.file_name()
                .and_then(|name| name.to_str())
                .is_some_and(|name| name.starts_with("telemetry_") && name.ends_with(".csv"))
        })
        .unwrap_or_else(|| panic!("telemetry file was not created"))
}

fn initialisation_fixture() -> Fixture {
    let (input_config, _) = CONFIG.split_once("[record.0]").unwrap();
    Fixture::new(&format!(
        "{input_config}\n[initialisation]\nzfw = 60000\ngw = 65000\ngwcg = 25\n"
    ))
}

fn trim_runtime() -> (Fixture, Runtime, SimulatorHandle) {
    let fixture = initialisation_fixture();
    let config = fs::read_to_string(&fixture.config_path).unwrap();
    fs::write(&fixture.config_path, format!("{config}ths = 4.75\n")).unwrap();
    let mut simulator = FakeSimulator::new(duration(100.0));
    simulator.string_reads.push_back(Ok("A20N".to_owned()));
    simulator.queue_reads("L:A32NX_IS_READY", [0.0]);
    simulator.queue_reads(ARMED_VARIABLE, [1.0; 4]);
    simulator.queue_reads("L:A32NX_AIRFRAME_ZFW", [60000.0; 4]);
    simulator.queue_reads("L:A32NX_AIRFRAME_GW", [65000.0; 4]);
    simulator.queue_reads("L:A32NX_AIRFRAME_GW_CG_PERCENT_MAC", [25.0; 4]);
    simulator.queue_reads(TRIM_POSITION, [0.0, 0.0, 25.0, 50.0]);
    let simulator = Rc::new(RefCell::new(simulator));
    let runtime = Runtime::new(
        fixture.config_path.clone(),
        SharedSimulator(Rc::clone(&simulator)),
    )
    .unwrap();
    (fixture, runtime, simulator)
}

fn assert_no_telemetry(fixture: &Fixture) {
    assert!(!fs::read_dir(&fixture.directory).unwrap().any(|entry| {
        entry
            .unwrap()
            .file_name()
            .to_string_lossy()
            .starts_with("telemetry_")
    }));
}

fn assert_no_replay_writes(simulator: &FakeSimulator) {
    assert!(
        !simulator
            .operations
            .iter()
            .any(|operation| matches!(operation,
        Operation::Write { variable, .. } if variable != ARMED_VARIABLE && variable != AIRCRAFT_READY))
    );
}

/// Builds a run with only lever setup and no telemetry read dependencies.
fn lever_runtime(settings: &str) -> (Fixture, Runtime, SimulatorHandle) {
    let (input, _) = CONFIG.split_once("[record.0]").unwrap();
    let fixture = Fixture::new(&format!("{input}\n[initialisation]\n{settings}\n"));

    let mut simulator = lever_simulator();
    simulator
        .string_reads
        .extend((0..2).map(|_| Ok("A20N".to_owned())));
    simulator.queue_reads(AIRCRAFT_READY, [0.0, 1.0]);
    simulator.queue_reads(ARMED_VARIABLE, [1.0, 1.0]);
    let simulator = Rc::new(RefCell::new(simulator));
    let runtime = Runtime::new(
        fixture.config_path.clone(),
        SharedSimulator(simulator.clone()),
    )
    .unwrap();
    (fixture, runtime, simulator)
}
const FLIGHT_CONDITION_SETTINGS: &str = "pressure_altitude = 10000.0\ncalibrated_airspeed = 250.0";

/// Builds a supported run whose default observations keep both targets waiting.
fn flight_runtime(settings: &str) -> (Fixture, Runtime, SimulatorHandle) {
    let (fixture, runtime, simulator) = lever_runtime(settings);

    flight_observations(&mut simulator.borrow_mut());
    (fixture, runtime, simulator)
}

/// Advance an armed run through payload submission, confirmation and start.
/// The next callback will observe actual mass for the first time.
fn start_loading(runtime: &mut Runtime, simulator: &SimulatorHandle, zfw: f64, zfw_cg: f64) {
    runtime.pre_update().unwrap();
    payload_observations(&mut simulator.borrow_mut(), zfw, zfw_cg);
    for start in [false, true] {
        simulator.borrow_mut().time += duration(0.01);
        runtime.pre_update().unwrap();
        for flag in [
            "L:A32NX_BOARDING_STARTED_BY_USR",
            "L:A32NX_REFUEL_STARTED_BY_USR",
        ] {
            assert_eq!(writes_to(simulator, flag), start);
        }
    }
}

/// Submit the initial setpoint, then supply two later samples 250 ms apart.
fn complete_speed_dwell(runtime: &mut Runtime, simulator: &SimulatorHandle) {
    for time in [100.0, 100.25, 100.5] {
        simulator.borrow_mut().time = duration(time);
        runtime.pre_update().unwrap();
        assert_eq!(
            last_write(&simulator.borrow(), AIRCRAFT_READY),
            if time < 100.5 { 0.0 } else { 1.0 }
        );
    }
}

fn settle_250_knots(
    fixture: &Fixture,
    runtime: &mut Runtime,
    simulator: &SimulatorHandle,
    first_time: f64,
) {
    let targets = testpilot_config::open(&fixture.config_path)
        .unwrap()
        .initialisation
        .unwrap();
    let pressure = match targets.altitude {
        Some(Altitude::Pressure(v)) => v,
        _ => 10000.0,
    };
    let vs = match targets.longitudinal {
        Some(Longitudinal::VerticalSpeed(v)) => v,
        _ => 0.0,
    };
    for step in 0..64 {
        observations(simulator, PRESSURE_ALTITUDE, [pressure]);
        observations(simulator, PLANE_ALTITUDE, [pressure + 500.0]);
        observations(
            simulator,
            CALIBRATED_AIRSPEED,
            [targets.calibrated_airspeed.unwrap_or(250.0)],
        );
        observations(simulator, VERTICAL_SPEED, [vs]);
        observations(simulator, SIM_ON_GROUND, [0.0; 2]);
        observations(simulator, "A:PLANE PITCH DEGREES", [-3.0]);
        observations(
            simulator,
            "A:PLANE BANK DEGREES",
            [-targets.roll.unwrap_or(0.0)],
        );
        for variable in [PITCH_RATE, ROLL_RATE] {
            observations(simulator, variable, [0.0]);
        }
        for variable in MOVEMENT_VARIABLES {
            observations(simulator, variable, [0.0]);
        }
        if let Some(gear) = targets.landing_gear {
            for variable in GEAR_VARIABLES {
                observations(
                    simulator,
                    variable,
                    [packed(if gear == LandingGear::Down { DOWN } else { 0 }, 3)],
                );
            }
        }
        for (variable, value) in [
            (
                "L:A32NX_AIRFRAME_ZFW",
                targets.mass_balance.map(|mass| mass.zfw),
            ),
            (
                "L:A32NX_AIRFRAME_GW",
                targets.mass_balance.map(|mass| mass.gw),
            ),
            (
                "L:A32NX_AIRFRAME_GW_CG_PERCENT_MAC",
                targets.mass_balance.map(|mass| mass.gwcg),
            ),
        ] {
            if let Some(value) = value {
                observations(simulator, variable, [value]);
            }
        }
        simulator.borrow_mut().time = duration(first_time + f64::from(step) * 0.5);
        runtime.pre_update().unwrap();
        if fixture.directory.read_dir().unwrap().any(|entry| {
            entry
                .unwrap()
                .file_name()
                .to_string_lossy()
                .starts_with("telemetry_")
        }) {
            return;
        }
    }
    panic!("flight conditions did not settle");
}

fn assert_no_pressure_altitude_io(simulator: &SimulatorHandle) {
    assert!(
        !simulator
            .borrow()
            .operations
            .iter()
            .any(|operation| matches!(
                operation,
                Operation::Read { variable, .. }
                    | Operation::Write { variable, .. } if variable == PRESSURE_ALTITUDE
            ))
    );
}
