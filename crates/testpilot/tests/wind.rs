use std::cell::Cell;
use std::fs;
use std::path::PathBuf;
use std::rc::Rc;
use std::sync::atomic::{AtomicU64, Ordering};
use std::time::Duration;
use testpilot_config::{ConfigError, InputError};
use testpilot_core::{AdapterError, InjectionError, Simulator};

type Runtime = testpilot::Runtime<WindSimulator>;

const CONFIG: &str = r#"format_version = 1
input_file = "scenario.csv"

[inject.0]
name = "x"
variable = "WIND:X"
source_range = [-100.0, 100.0]
simulator_range = [-100.0, 100.0]

[inject.1]
name = "y"
variable = "WIND:Y"
source_range = [-100.0, 100.0]
simulator_range = [-100.0, 100.0]

[inject.2]
name = "z"
variable = "WIND:Z"
source_range = [-100.0, 100.0]
simulator_range = [-100.0, 100.0]
"#;

const SCENARIO: &str = "x.time,x.value,y.time,y.value,z.time,z.value
0,0,0,5,0,-5
0.25,20,1.75,5,1.75,-5
1.75,-10,,,,
";

#[derive(Default)]
struct Io {
    time: Cell<f64>,
    clock_reads: Cell<usize>,
    armed: Cell<f64>,
    clock_failure: Cell<bool>,
    reset_failure: Cell<bool>,
    write_failure: Cell<bool>,
    wind_failure: Cell<bool>,
    rejected_vector: Cell<Option<[f32; 3]>>,
    aircraft_lookups: Cell<usize>,
    wind: Cell<[f32; 3]>,
    wind_writes: Cell<usize>,
    control_writes: Cell<usize>,
    wind_seen_on_write: Cell<[f32; 3]>,
}

struct WindSimulator(Rc<Io>);

impl Simulator for WindSimulator {
    fn simulation_time(&self) -> Result<Duration, AdapterError> {
        self.0.clock_reads.set(self.0.clock_reads.get() + 1);
        if self.0.clock_failure.get() {
            return Err(AdapterError::SimulationTimeUnavailable);
        }
        Ok(Duration::from_secs_f64(self.0.time.get()))
    }
    fn validate_wind(&self, wind: [f32; 3]) -> Result<(), AdapterError> {
        if self.0.rejected_vector.get() == Some(wind) {
            return Err(AdapterError::Backend(
                std::io::Error::other("wind conversion overflow").into(),
            ));
        }
        Ok(())
    }
    fn write_wind(&mut self, wind: [f32; 3]) -> Result<(), AdapterError> {
        self.validate_wind(wind)?;
        if self.0.wind_failure.get() && wind != [0.0; 3] {
            return Err(AdapterError::Backend(
                std::io::Error::other("wind write failed").into(),
            ));
        }
        self.0.wind.set(wind);
        self.0.wind_writes.update(|count| count + 1);
        Ok(())
    }
    fn read_string(&mut self, _: &str) -> Result<String, AdapterError> {
        self.0
            .aircraft_lookups
            .set(self.0.aircraft_lookups.get() + 1);
        Ok(String::new())
    }
    fn read(&mut self, variable: &str, _: Option<&str>) -> Result<f64, AdapterError> {
        assert_eq!(variable, "L:REPLAYER_ARMED");
        Ok(self.0.armed.get())
    }
    fn write(
        &mut self,
        variable: &str,
        value: f64,
        _unit: Option<&str>,
    ) -> Result<(), AdapterError> {
        let failed = match variable {
            "L:REPLAYER_ARMED" => self.0.reset_failure.get(),
            "K:AXIS_ELEVATOR_SET" | "L:CONTROL" => {
                self.0.control_writes.update(|count| count + 1);
                self.0.wind_seen_on_write.set(self.0.wind.get());
                self.0.write_failure.get()
            }
            _ => panic!("unexpected write: {variable}"),
        };
        if failed {
            return Err(AdapterError::WriteFailed {
                variable: variable.to_owned(),
                value,
            });
        }
        if variable == "L:REPLAYER_ARMED" {
            self.0.armed.set(value);
        }
        Ok(())
    }
}

struct Fixture {
    directory: PathBuf,
    runtime: Runtime,
    io: Rc<Io>,
}

impl Fixture {
    fn new() -> Self {
        Self::with_config(CONFIG)
    }

    fn with_config(config: &str) -> Self {
        static NEXT: AtomicU64 = AtomicU64::new(0);
        let directory = std::env::temp_dir().join(format!(
            "testpilot-wind-{}-{}",
            std::process::id(),
            NEXT.fetch_add(1, Ordering::Relaxed)
        ));
        fs::create_dir(&directory).unwrap();
        fs::write(directory.join("replayer_config.toml"), config).unwrap();
        fs::write(directory.join("scenario.csv"), SCENARIO).unwrap();
        let io = Rc::new(Io::default());
        io.wind.set([1.0; 3]); // Startup must clear an outstanding command.
        let simulator = WindSimulator(io.clone());
        let runtime = Runtime::new(directory.join("replayer_config.toml"), simulator).unwrap();
        Self {
            directory,
            runtime,
            io,
        }
    }

    fn telemetry_path(&self) -> Option<PathBuf> {
        fs::read_dir(&self.directory)
            .unwrap()
            .map(|entry| entry.unwrap().path())
            .find(|path| {
                path.file_name()
                    .and_then(|name| name.to_str())
                    .is_some_and(|name| name.starts_with("telemetry_") && name.ends_with(".csv"))
            })
    }

    fn telemetry(&self) -> String {
        fs::read_to_string(self.telemetry_path().expect("missing telemetry file")).unwrap()
    }

    fn frame(&mut self, time: f64) {
        self.io.time.set(time);
        let reads = self.io.clock_reads.get();
        self.runtime.pre_update().unwrap();
        assert_eq!(self.io.clock_reads.get(), reads + 1);
    }

    fn arm(&mut self, initial_wind: [f32; 3]) {
        assert_eq!(self.io.wind_writes.get(), 1);
        assert_eq!(self.io.wind.get(), [0.0; 3]);
        self.io.armed.set(1.0);
        self.frame(100.0); // Idle -> Initialising
        assert_eq!(self.io.wind.get(), initial_wind);
        assert_eq!(self.io.wind_writes.get(), 2);
        assert!(self.telemetry_path().is_none());
        self.frame(101.0); // Initialising -> Running, no playback yet
        assert_eq!(self.io.wind.get(), initial_wind);
        assert_eq!(self.io.wind_writes.get(), 2);
        assert_eq!(self.io.control_writes.get(), 0);
    }

    fn start(&mut self) {
        self.arm([0.0, 5.0, -5.0]);
        self.frame(102.0); // t = 0
        assert_eq!(self.io.wind.get(), [0.0, 5.0, -5.0]);
        self.frame(102.125); // interpolate between irregular samples
        assert_eq!(self.io.wind.get(), [10.0, 5.0, -5.0]);
    }
}

impl Drop for Fixture {
    fn drop(&mut self) {
        let _ = self.runtime.stop();
        let _ = fs::remove_dir_all(&self.directory);
    }
}

#[test]
fn irregular_wind_holds_the_first_sample_until_replay_and_clears_on_completion() {
    let mut fixture = Fixture::new();
    fixture.start();
    fixture.io.armed.set(0.0); // active runs still ignore arming changes
    fixture.frame(103.0);
    assert_eq!(fixture.io.wind.get(), [5.0, 5.0, -5.0]);
    fixture.frame(103.75);
    assert_eq!(fixture.io.wind.get(), [-10.0, 5.0, -5.0]);
    fixture.frame(104.0);
    assert_eq!(fixture.io.wind.get(), [0.0; 3]);
    assert_eq!(fixture.io.armed.get(), 0.0);
    let csv = fixture.telemetry();
    assert!(csv.starts_with("x.time,x.value,y.time,y.value,z.time,z.value"));
    assert_eq!(csv.lines().count(), 5);
    let first: Vec<f64> = csv
        .lines()
        .nth(1)
        .unwrap()
        .split(',')
        .map(|value| value.parse().unwrap())
        .collect();
    assert_eq!(first, [0.0, 0.0, 0.0, 5.0, 0.0, -5.0]);
}

#[test]
fn stopping_during_initialisation_clears_scaled_wind_without_playing_controls() {
    let mut fixture = Fixture::with_config(
        r#"format_version = 1
input_file = "scenario.csv"

[inject.0]
name = "x"
variable = "L:CONTROL"

[inject.1]
name = "y"
variable = "WIND:Z"
source_range = [0, 10]
simulator_range = [-8, 4]
"#,
    );
    fixture.io.armed.set(1.0);
    fixture.frame(100.0);
    // The first y sample is 5, halfway between the configured endpoints.
    assert_eq!(fixture.io.wind.get(), [0.0, 0.0, -2.0]);
    fixture.runtime.stop().unwrap();
    assert_eq!(fixture.io.wind.get(), [0.0; 3]);
    assert_eq!(fixture.io.armed.get(), 0.0);
    assert_eq!(fixture.io.control_writes.get(), 0);
    assert!(fixture.telemetry_path().is_none());
}

#[test]
fn runs_without_wind_issue_no_wind_commands_during_setup_or_playback() {
    let mut fixture = Fixture::with_config(
        r#"format_version = 1
input_file = "scenario.csv"
[inject.0]
name = "x"
variable = "L:CONTROL"
"#,
    );
    fixture.io.armed.set(1.0);
    for time in [100.0, 101.0, 102.0] {
        fixture.frame(time);
        assert_eq!(fixture.io.wind_writes.get(), 1); // Startup only.
        assert_eq!(fixture.io.wind.get(), [0.0; 3]);
    }
    assert_eq!(fixture.io.control_writes.get(), 1);
}

#[test]
fn direct_wind_and_scaled_controls_interpolate_and_record_in_simulator_units() {
    let config = r#"format_version = 1
input_file = "scenario.csv"

[inject.0]
name = "x"
variable = "WIND:X"

[inject.1]
name = "y"
variable = "L:CONTROL"
source_range = [-10, 10]
simulator_range = [-100, 100]

[inject.2]
name = "z"
variable = "WIND:Z"
"#;
    let mut fixture = Fixture::with_config(config);
    fixture.arm([0.0, 0.0, -5.0]);
    fixture.frame(102.0);
    fixture.frame(102.125);
    assert_eq!(fixture.io.wind.get(), [10.0, 0.0, -5.0]);
    assert_eq!(fixture.io.control_writes.get(), 2);
    fixture.runtime.stop().unwrap();
    assert_eq!(
        fixture.telemetry(),
        "x.time,x.value,y.time,y.value,z.time,z.value\n\
         0,0,0,50,0,-5\n\
         0.125,10,0.125,50,0.125,-5\n"
    );
}

#[test]
fn telemetry_and_wind_commands_share_the_same_f32_values() {
    let config = CONFIG.replace("WIND:Y", "K:AXIS_ELEVATOR_SET");
    let mut fixture = Fixture::with_config(&config);
    fs::write(
        fixture.directory.join("scenario.csv"),
        SCENARIO.replace(
            "0,0,0,5,0,-5",
            "0,0.1000000001,0,0.1000000001,0,-0.1000000001",
        ),
    )
    .unwrap();
    fixture.arm([0.1, 0.0, -0.1]);
    fixture.frame(102.0);
    assert_eq!(fixture.io.wind.get(), [0.1, 0.0, -0.1]);
    fixture.runtime.stop().unwrap();
    assert_eq!(
        fixture.telemetry().lines().nth(1),
        Some("0,0.1,0,0.1,0,-0.1")
    );
}

#[test]
fn unrepresentable_wind_range_is_rejected_before_setup() {
    let config = CONFIG.replacen(
        "simulator_range = [-100.0, 100.0]",
        "simulator_range = [1e39, 2e39]",
        1,
    );
    let mut fixture = Fixture::with_config(&config);
    fixture.io.armed.set(1.0);
    let error = fixture.runtime.pre_update().unwrap_err();
    assert!(matches!(
        error.downcast_ref::<InputError>(),
        Some(InputError::Parse { source, .. }) if matches!(source.as_ref(),
            ConfigError::InvalidInjectionRange { index: 0, field: "simulator_range", .. })
    ));
    assert_eq!(fixture.io.wind_writes.get(), 2); // Startup and cleanup only.
    assert_eq!(fixture.io.armed.get(), 0.0);
    assert!(fixture.telemetry_path().is_none());
}

#[test]
fn invalid_wind_prevents_all_control_writes_in_any_configuration_position() {
    for (axis, destinations) in [
        ["WIND:X", "K:AXIS_ELEVATOR_SET", "L:CONTROL"],
        ["K:AXIS_ELEVATOR_SET", "WIND:Y", "L:CONTROL"],
        ["K:AXIS_ELEVATOR_SET", "L:CONTROL", "WIND:Z"],
    ]
    .into_iter()
    .enumerate()
    {
        let config = CONFIG
            .replace("WIND:X", destinations[0])
            .replace("WIND:Y", destinations[1])
            .replace("WIND:Z", destinations[2])
            .replace("[-100.0, 100.0]", "[0.0, 2e38]");
        let mut fixture = Fixture::with_config(&config);
        let mut second = ["1,1"; 3];
        second[axis] = "1,2e38";
        fs::write(
            fixture.directory.join("scenario.csv"),
            format!(
                "x.time,x.value,y.time,y.value,z.time,z.value\n0,1,0,1,0,1\n{}\n",
                second.join(",")
            ),
        )
        .unwrap();
        let mut rejected = [0.; 3];
        rejected[axis] = 2e38;
        fixture.io.rejected_vector.set(Some(rejected));
        let mut initial = [0.0; 3];
        initial[axis] = 1.0;
        fixture.arm(initial);
        fixture.frame(102.0);
        assert_eq!(fixture.io.control_writes.get(), 2);
        fixture.io.time.set(103.0);
        let error = fixture.runtime.pre_update().unwrap_err();
        assert!(matches!(
            error.downcast_ref::<InjectionError>(),
            Some(InjectionError::Wind(_))
        ));
        assert_eq!(fixture.io.control_writes.get(), 2);
        assert_eq!(fixture.io.wind_writes.get(), 4); // Startup, setup, first frame and cleanup.
        assert_eq!(fixture.io.wind.get(), [0.0; 3]);
        assert_eq!(fixture.io.armed.get(), 0.0);
        assert_eq!(fixture.telemetry().lines().count(), 2);
    }
}

#[test]
fn stop_and_failures_clear_wind_even_when_arming_reset_fails() {
    enum Failure {
        Stop,
        Clock,
        ArmingReset,
    }
    for (failure, expected_armed) in [
        (Failure::Stop, 0.0),
        (Failure::Clock, 0.0),
        (Failure::ArmingReset, 1.0),
    ] {
        let mut fixture = Fixture::new();
        fixture.start();
        match failure {
            Failure::Stop => fixture.runtime.stop().unwrap(),
            Failure::Clock => {
                fixture.io.clock_failure.set(true);
                assert!(fixture.runtime.pre_update().is_err());
                fixture.io.clock_failure.set(false);
            }
            Failure::ArmingReset => {
                fixture.io.reset_failure.set(true);
                assert!(fixture.runtime.stop().is_err());
                assert_eq!(fixture.io.wind.get(), [0.0; 3]);
                fixture.io.reset_failure.set(false);
                fixture.frame(103.0);
            }
        }
        assert_eq!(fixture.io.wind.get(), [0.0; 3]);
        assert_eq!(fixture.io.armed.get(), expected_armed);
        fixture.runtime.stop().unwrap();
        assert_eq!(fixture.io.armed.get(), 0.0);
        assert_eq!(fixture.io.wind.get(), [0.0; 3]);
    }
}

#[test]
fn rearming_the_same_runtime_reloads_config_and_does_not_retain_unconfigured_axes() {
    let mut fixture = Fixture::new();
    fixture.start();
    fixture.runtime.stop().unwrap();
    let telemetry = fixture.telemetry_path().unwrap();
    // Keep the completed capture while allowing another same-wall-second run.
    fs::rename(telemetry, fixture.directory.join("completed.csv")).unwrap();
    let config = fixture.directory.join("replayer_config.toml");
    let text = fs::read_to_string(&config).unwrap();
    fs::write(config, text.split("[inject.1]").next().unwrap()).unwrap();
    fs::write(
        fixture.directory.join("scenario.csv"),
        "x.time,x.value\n0,8\n0.25,20\n",
    )
    .unwrap();
    fixture.io.armed.set(1.0);
    fixture.frame(200.0);
    assert_eq!(fixture.io.wind.get(), [8.0, 0.0, 0.0]);
    fixture.frame(201.0);
    assert_eq!(fixture.io.wind.get(), [8.0, 0.0, 0.0]);
    fixture.frame(202.0);
    fixture.frame(202.125);
    assert_eq!(fixture.io.wind.get(), [14.0, 0.0, 0.0]);
    assert!(fixture.directory.join("completed.csv").is_file());
}

#[test]
fn malformed_later_scenario_sample_clears_previous_wind_and_retains_partial_capture() {
    let mut fixture = Fixture::new();
    let scenario = fixture.directory.join("scenario.csv");
    let text = fs::read_to_string(&scenario)
        .unwrap()
        .replace("1.75,-10", "1.75,999");
    fs::write(scenario, text).unwrap();
    fixture.start();
    fixture.io.time.set(103.0);
    assert!(fixture.runtime.pre_update().is_err());
    assert_eq!(fixture.io.wind.get(), [0.0; 3]);
    assert_eq!(fixture.telemetry().lines().count(), 3);
}

#[test]
fn a_rejected_initial_wind_command_disarms_before_controls_or_telemetry() {
    let mut fixture = Fixture::with_config(&CONFIG.replace("WIND:X", "L:CONTROL"));
    fixture.io.wind_failure.set(true);
    fixture.io.armed.set(1.0);
    let error = fixture.runtime.pre_update().unwrap_err();
    assert!(matches!(
        error.downcast_ref::<InjectionError>(),
        Some(InjectionError::Wind(_))
    ));
    assert_eq!(fixture.io.armed.get(), 0.0);
    assert_eq!(fixture.io.wind.get(), [0.0; 3]);
    assert_eq!(fixture.io.control_writes.get(), 0);
    assert!(fixture.telemetry_path().is_none());
}

#[test]
fn a_rejected_first_replay_frame_clears_held_wind_and_allows_rearming() {
    let mut fixture = Fixture::new();
    fixture.arm([0.0, 5.0, -5.0]);
    fixture.io.wind_failure.set(true);
    fixture.io.time.set(102.0);
    let error = fixture.runtime.pre_update().unwrap_err();
    assert!(matches!(
        error.downcast_ref::<InjectionError>(),
        Some(InjectionError::Wind(_))
    ));
    assert_eq!(fixture.io.wind.get(), [0.0; 3]);
    assert_eq!(fixture.io.armed.get(), 0.0);
    assert_eq!(fixture.telemetry().lines().count(), 1);
    fs::rename(
        fixture.telemetry_path().unwrap(),
        fixture.directory.join("failed.csv"),
    )
    .unwrap();

    fixture.io.wind_failure.set(false);
    fixture.io.armed.set(1.0);
    fixture.frame(200.0);
    fixture.frame(201.0);
    fixture.frame(202.0);
    assert_eq!(fixture.io.wind.get(), [0.0, 5.0, -5.0]);
    fixture.runtime.stop().unwrap();
    assert_eq!(fixture.telemetry().lines().count(), 2);
}

#[test]
fn mixed_wind_and_event_failures_clear_wind_without_recording_the_failed_frame() {
    #[derive(Debug)]
    enum Failure {
        Event,
        Wind,
    }
    for failure in [Failure::Event, Failure::Wind] {
        let config = CONFIG.replace("WIND:Z", "K:AXIS_ELEVATOR_SET");
        let mut fixture = Fixture::with_config(&config);
        fixture.arm([0.0, 5.0, 0.0]);
        fixture.frame(102.0);
        fixture.frame(102.125);
        let previous = fixture.io.wind.get();
        assert_eq!(previous, [10.0, 5.0, 0.0]);
        match failure {
            Failure::Event => fixture.io.write_failure.set(true),
            Failure::Wind => fixture.io.wind_failure.set(true),
        }
        fixture.io.time.set(103.0);
        let error = fixture.runtime.pre_update().unwrap_err();
        match failure {
            Failure::Event => assert!(matches!(error.downcast_ref::<InjectionError>(),
                    Some(InjectionError::Write { signal, .. }) if signal == "z")),
            Failure::Wind => assert!(matches!(
                error.downcast_ref::<InjectionError>(),
                Some(InjectionError::Wind(_))
            )),
        }
        assert_eq!(fixture.io.wind_seen_on_write.get(), previous, "{failure:?}");
        assert_eq!(fixture.io.wind.get(), [0.0; 3]);
        assert_eq!(fixture.io.armed.get(), 0.0);
        assert_eq!(fixture.telemetry().lines().count(), 3);
    }
}

#[test]
fn duplicate_wind_components_are_rejected_before_setup_or_recording() {
    for (from, to, first, second) in [
        ("WIND:Y", "WIND:X", "x", "y"),
        ("WIND:Z", "WIND:Y", "y", "z"),
        ("WIND:X", "WIND:Z", "x", "z"),
    ] {
        let config = format!(
            "{}\n[initialisation]\nflaps = 1\n",
            CONFIG.replace(from, to)
        );
        let mut fixture = Fixture::with_config(&config);
        fixture.io.armed.set(1.0);
        let error = fixture.runtime.pre_update().unwrap_err();
        assert!(matches!(error.downcast_ref::<InputError>(),
            Some(InputError::Parse { source, .. }) if matches!(source.as_ref(),
                ConfigError::DuplicateWind { variable, first: a, second: b }
                if variable == to && a == first && b == second)));
        assert_eq!(fixture.io.aircraft_lookups.get(), 0);
        assert!(fixture.telemetry_path().is_none());
        assert_eq!(fixture.io.armed.get(), 0.0);
        assert_eq!(fixture.io.wind.get(), [0.0; 3]);
    }
}

#[test]
fn frozen_time_keeps_the_last_wind_without_republishing_or_recording() {
    let mut fixture = Fixture::new();
    fixture.start();
    let writes = fixture.io.wind_writes.get();
    fixture.frame(102.125);
    assert_eq!(fixture.io.wind.get(), [10.0, 5.0, -5.0]);
    assert_eq!(fixture.io.wind_writes.get(), writes);
    fixture.runtime.stop().unwrap();
    assert_eq!(fixture.telemetry().lines().count(), 3);
}
