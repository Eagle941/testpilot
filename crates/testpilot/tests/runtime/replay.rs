use super::*;
use testpilot_config::{ConfigError, InputError, ScenarioError};
use testpilot_core::{InjectionError, PlaybackError, RecordingError, TelemetryError};

fn runtime(fixture: &Fixture, simulator: FakeSimulator) -> (Runtime, SimulatorHandle) {
    let simulator = Rc::new(RefCell::new(simulator));
    (
        Runtime::new(&fixture.config_path, SharedSimulator(simulator.clone())).unwrap(),
        simulator,
    )
}
const RATE_LIMITED_CONFIG: &str = r#"format_version = 1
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
max_sampling_rate = 1.0

[record.1]
name = "elevator_position"
variable = "L:ELEVATOR_POSITION"
max_sampling_rate = 1.0
"#;

const INJECTED_VALUES_ONLY_CONFIG: &str = r#"format_version = 1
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
"#;

#[test]
fn absent_or_empty_initialisation_advances_through_each_phase_without_detection() {
    let (input_config, _) = CONFIG.split_once("[record.0]").unwrap();
    for suffix in ["", "\n[initialisation]\n"] {
        let fixture = Fixture::new(&format!("{input_config}{suffix}"));
        let mut simulator = FakeSimulator::new(duration(100.0));
        simulator.queue_reads(ARMED_VARIABLE, [1.0]);
        let (mut runtime, simulator) = runtime(&fixture, simulator);

        runtime.pre_update().unwrap();
        assert_no_replay_writes(&simulator.borrow());
        assert_no_telemetry(&fixture);

        // No aircraft setup means no initialisation deadline or arming read.
        simulator.borrow_mut().time = duration(135.0);
        simulator
            .borrow_mut()
            .failures
            .push(Failure::Read(ARMED_VARIABLE.to_owned()));
        simulator.borrow_mut().clear_operations();
        runtime.pre_update().unwrap();
        assert!(simulator.borrow().operations.is_empty());
        assert_eq!(fixture.telemetry_contents().lines().count(), 1);

        // Even a late first playback update must begin at scenario time zero.
        simulator.borrow_mut().time = duration(140.0);
        runtime.pre_update().unwrap();
        assert_eq!(
            simulator.borrow().operations,
            vec![Operation::Write {
                variable: "K:AXIS_ELEVATOR_SET".to_owned(),
                value: 0.0,
            }]
        );
        runtime.stop().unwrap();
        assert!(fixture.telemetry_contents().ends_with("\n0,0\n"));
    }
}

#[test]
fn construction_resets_arming_and_propagates_reset_failures() {
    let fixture = Fixture::new(CONFIG);
    let (_runtime, simulator) = runtime(&fixture, FakeSimulator::new(Duration::ZERO));
    assert_eq!(
        simulator.borrow().operations,
        vec![Operation::Write {
            variable: ARMED_VARIABLE.to_owned(),
            value: 0.0,
        }]
    );

    let mut simulator = FakeSimulator::new(Duration::ZERO);
    simulator
        .failures
        .push(Failure::Write(ARMED_VARIABLE.to_owned()));
    let simulator = Rc::new(RefCell::new(simulator));
    let result = Runtime::new(fixture.config_path.clone(), SharedSimulator(simulator));
    match result {
        Err(AdapterError::WriteFailed { variable, value })
            if variable == ARMED_VARIABLE && value == 0.0 => {}
        _ => panic!("expected arming write failure"),
    }
}

#[test]
fn idle_frames_only_read_time_and_arming_state() {
    let fixture = Fixture::new(CONFIG);
    let mut simulator = FakeSimulator::new(duration(42.0));
    simulator.queue_reads(ARMED_VARIABLE, [0.0]);
    let (mut runtime, simulator) = runtime(&fixture, simulator);
    simulator.borrow_mut().clear_operations();

    runtime
        .pre_update()
        .unwrap_or_else(|error| panic!("idle update failed: {error:#}"));

    assert_eq!(
        simulator.borrow().operations,
        [Operation::Read {
            variable: ARMED_VARIABLE.to_owned(),
            unit: None,
        }]
    );
}

#[test]
fn idle_frames_preserve_arming_history_until_a_zero_to_one_transition() {
    let fixture = Fixture::new(CONFIG);
    let mut simulator = FakeSimulator::new(duration(42.0));
    simulator.queue_reads(ARMED_VARIABLE, [2.0, 1.0, 0.0, 1.0]);
    let (mut runtime, simulator) = runtime(&fixture, simulator);
    simulator.borrow_mut().clear_operations();

    for _ in 0..3 {
        runtime.pre_update().unwrap();
    }
    assert_no_telemetry(&fixture);
    assert_eq!(
        simulator.borrow().operations,
        vec![
            Operation::Read {
                variable: ARMED_VARIABLE.to_owned(),
                unit: None,
            };
            3
        ]
    );

    runtime.pre_update().unwrap();
    assert_no_telemetry(&fixture);
    runtime.pre_update().unwrap();
    assert_eq!(fixture.telemetry_contents().lines().count(), 1);
    runtime.stop().unwrap();
}

#[test]
fn recordings_are_first_sampled_after_injection() {
    let fixture = Fixture::new(CONFIG);
    let mut simulator = FakeSimulator::new(duration(100.0));
    simulator.queue_reads(ARMED_VARIABLE, [1.0]);
    simulator.queue_reads("A:PLANE PITCH DEGREES", [0.25, 0.5]);
    simulator.queue_reads("L:ELEVATOR_POSITION", [0.75, 1.0]);
    let (mut runtime, simulator) = runtime(&fixture, simulator);
    simulator.borrow_mut().clear_operations();

    runtime.pre_update().unwrap();
    assert_no_telemetry(&fixture);
    assert_no_replay_writes(&simulator.borrow());
    assert_eq!(
        simulator.borrow().operations,
        [Operation::Read {
            variable: ARMED_VARIABLE.to_owned(),
            unit: None,
        }]
    );
    simulator.borrow_mut().clear_operations();
    runtime.pre_update().unwrap();
    assert!(simulator.borrow().operations.is_empty());
    assert_eq!(fixture.telemetry_contents().lines().count(), 1);

    for (now, value) in [(101.0, 0.0), (101.5, 0.5)] {
        simulator.borrow_mut().clear_operations();
        simulator.borrow_mut().time = duration(now);
        runtime.pre_update().unwrap();
        assert_eq!(
            simulator.borrow().operations,
            vec![
                Operation::Write {
                    variable: "K:AXIS_ELEVATOR_SET".to_owned(),
                    value,
                },
                Operation::Read {
                    variable: "A:PLANE PITCH DEGREES".to_owned(),
                    unit: Some("radians".to_owned()),
                },
                Operation::Read {
                    variable: "L:ELEVATOR_POSITION".to_owned(),
                    unit: None,
                },
            ]
        );
    }

    runtime.stop().unwrap();
    assert_eq!(
        fixture.telemetry_contents(),
        "pitch.time,pitch.value,elevator_position.time,elevator_position.value,sidestick_pitch_position.time,sidestick_pitch_position.value\n\
             0,0.25,0,0.75,0,0\n\
             0.5,0.5,0.5,1,0.5,0.5\n"
    );
}

#[test]
fn f32_injection_preserves_clock_and_readback_precision_until_a_late_overflow() {
    let fixture =
        Fixture::new(&INJECTED_VALUES_ONLY_CONFIG.replace("[-100.0, 100.0]", "[-1.0, 1.0]"));
    fs::write(
        fixture.directory.join("scenario.csv"),
        "sidestick_pitch_position.time,sidestick_pitch_position.value\n\
         0,1.00000001\n86400,0.1000000001\n86400.002,0.3000000001\n86401,1e39\n",
    )
    .unwrap();
    let mut fake = FakeSimulator::new(Duration::ZERO);
    fake.queue_reads(ARMED_VARIABLE, [1.]);
    fake.queue_reads(
        "A:PLANE PITCH DEGREES",
        [1.00000001, 0.1000000001, 0.2000000001],
    );
    let (mut runtime, simulator) = runtime(&fixture, fake);
    runtime.pre_update().unwrap();
    runtime.pre_update().unwrap();
    for (millis, expected) in [(0, 1.0_f32), (86_400_000, 0.1), (86_400_001, 0.2)] {
        simulator.borrow_mut().time = Duration::from_millis(millis);
        runtime.pre_update().unwrap();
        assert_eq!(
            last_write(&simulator.borrow(), "K:AXIS_ELEVATOR_SET"),
            f64::from(expected)
        );
    }
    simulator.borrow_mut().time = Duration::from_millis(86_400_003);
    simulator.borrow_mut().clear_operations();
    let error = runtime.pre_update().unwrap_err();
    assert!(matches!(
        error.downcast_ref::<PlaybackError>(),
        Some(PlaybackError::Input(InputError::Scenario {
            source: ScenarioError::NonFiniteValue { line: Some(5), .. },
            ..
        }))
    ));
    assert_no_replay_writes(&simulator.borrow());
    assert_eq!(
        fixture.telemetry_contents(),
        "pitch.time,pitch.value,sidestick_pitch_position.time,sidestick_pitch_position.value\n\
         0,1.00000001,0,1\n86400,0.1000000001,86400,0.1\n86400.001,0.2000000001,86400.001,0.2\n"
    );
}

#[test]
fn reordered_columns_keep_each_signals_range_destination_and_telemetry_position() {
    let (input, _) = CONFIG.split_once("[record.0]").unwrap();
    let fixture = Fixture::new(&format!(
        r#"{input}
[inject.1]
name = "roll"
variable = "L:ROLL"
source_range = [0, 10]
simulator_range = [100, 200]
"#
    ));
    fs::write(
        fixture.directory.join("scenario.csv"),
        "roll.time,roll.value,sidestick_pitch_position.time,sidestick_pitch_position.value\n\
         0,5,0,-50\n1,10,1,100\n",
    )
    .unwrap();
    let mut fake = FakeSimulator::new(duration(10.0));
    fake.queue_reads(ARMED_VARIABLE, [1.0]);
    let (mut runtime, simulator) = runtime(&fixture, fake);
    runtime.pre_update().unwrap();
    runtime.pre_update().unwrap();
    simulator.borrow_mut().clear_operations();
    runtime.pre_update().unwrap();
    assert_eq!(
        simulator.borrow().operations,
        [
            Operation::Write {
                variable: "K:AXIS_ELEVATOR_SET".into(),
                value: -0.5
            },
            Operation::Write {
                variable: "L:ROLL".into(),
                value: 150.0
            },
        ]
    );
    runtime.stop().unwrap();
    assert_eq!(
        fixture.telemetry_contents(),
        "sidestick_pitch_position.time,sidestick_pitch_position.value,roll.time,roll.value\n0,-0.5,0,150\n"
    );
}

#[test]
fn replays_without_recordings_and_logs_injected_values() {
    let (injections_only, _) = CONFIG.split_once("[record.0]").unwrap();
    for suffix in ["", "[record]\n"] {
        let fixture = Fixture::new(&format!("{injections_only}{suffix}"));
        let mut simulator = FakeSimulator::new(duration(100.0));
        simulator.queue_reads(ARMED_VARIABLE, [1.0, 0.0]);
        let (mut runtime, simulator) = runtime(&fixture, simulator);

        runtime.pre_update().unwrap();
        runtime.pre_update().unwrap();
        assert_no_replay_writes(&simulator.borrow());

        for (elapsed, value) in [(0.0, 0.0), (0.5, 0.5), (1.0, 1.0), (1.5, 0.5)] {
            simulator.borrow_mut().clear_operations();
            simulator.borrow_mut().time = duration(100.0 + elapsed);
            runtime.pre_update().unwrap();
            assert_eq!(
                simulator.borrow().operations,
                vec![Operation::Write {
                    variable: "K:AXIS_ELEVATOR_SET".to_owned(),
                    value,
                }]
            );
        }

        simulator.borrow_mut().clear_operations();
        simulator.borrow_mut().time = duration(102.1);
        runtime.pre_update().unwrap();
        assert_eq!(
            simulator.borrow().operations,
            vec![Operation::Write {
                variable: ARMED_VARIABLE.to_owned(),
                value: 0.0,
            },]
        );
        let contents = fixture.telemetry_contents();
        assert_eq!(
            contents,
            "sidestick_pitch_position.time,sidestick_pitch_position.value\n\
                 0,0\n0.5,0.5\n1,1\n1.5,0.5\n"
        );

        simulator.borrow_mut().clear_operations();
        simulator.borrow_mut().time = duration(103.0);
        runtime.pre_update().unwrap();
        assert_eq!(
            simulator.borrow().operations,
            vec![Operation::Read {
                variable: ARMED_VARIABLE.to_owned(),
                unit: None,
            }]
        );
        assert_eq!(fixture.telemetry_contents(), contents);
    }
}

#[test]
fn rate_limited_frames_skip_sampling_and_empty_rows() {
    let fixture = Fixture::new(RATE_LIMITED_CONFIG);
    let mut simulator = FakeSimulator::new(duration(10.0));
    simulator.queue_reads(ARMED_VARIABLE, [1.0]);
    simulator.queue_reads("A:PLANE PITCH DEGREES", [0.1, 0.2]);
    simulator.queue_reads("L:ELEVATOR_POSITION", [0.3, 0.4]);
    let (mut runtime, simulator) = runtime(&fixture, simulator);

    runtime.pre_update().unwrap();
    runtime.pre_update().unwrap();
    runtime.pre_update().unwrap();
    simulator.borrow_mut().clear_operations();
    simulator.borrow_mut().time = duration(10.5);
    runtime.pre_update().unwrap();
    assert_eq!(
        simulator.borrow().operations,
        vec![Operation::Write {
            variable: "K:AXIS_ELEVATOR_SET".to_owned(),
            value: 0.5,
        },]
    );

    simulator.borrow_mut().time = duration(11.0);
    runtime.pre_update().unwrap();
    runtime.stop().unwrap();
    assert_eq!(
        fixture.telemetry_contents(),
        "pitch.time,pitch.value,elevator_position.time,elevator_position.value,sidestick_pitch_position.time,sidestick_pitch_position.value\n\
             0,0.1,0,0.3,0,0\n\
             1,0.2,1,0.4,1,1\n"
    );
}

#[test]
fn injected_values_are_written_to_telemetry() {
    let fixture = Fixture::new(INJECTED_VALUES_ONLY_CONFIG);
    let mut simulator = FakeSimulator::new(duration(100.0));
    simulator.queue_reads(ARMED_VARIABLE, [1.0]);
    simulator.queue_reads("A:PLANE PITCH DEGREES", [0.25]);
    let (mut runtime, simulator) = runtime(&fixture, simulator);
    simulator.borrow_mut().clear_operations();

    runtime
        .pre_update()
        .unwrap_or_else(|error| panic!("arming update failed: {error:#}"));
    runtime.pre_update().unwrap();
    runtime.pre_update().unwrap();

    assert_eq!(
        simulator.borrow().operations,
        vec![
            Operation::Read {
                variable: ARMED_VARIABLE.to_owned(),
                unit: None,
            },
            Operation::Write {
                variable: "K:AXIS_ELEVATOR_SET".to_owned(),
                value: 0.0,
            },
            Operation::Read {
                variable: "A:PLANE PITCH DEGREES".to_owned(),
                unit: Some("radians".to_owned()),
            },
        ]
    );

    runtime.stop().unwrap();
    assert_eq!(
        fixture.telemetry_contents(),
        "pitch.time,pitch.value,sidestick_pitch_position.time,sidestick_pitch_position.value\n\
             0,0.25,0,0\n"
    );
}

#[test]
fn completion_stops_and_repeated_stop_calls_remain_safe() {
    let fixture = Fixture::new(CONFIG);
    let mut simulator = FakeSimulator::new(duration(20.0));
    simulator.queue_reads(ARMED_VARIABLE, [1.0]);
    simulator.queue_reads("A:PLANE PITCH DEGREES", [0.1]);
    simulator.queue_reads("L:ELEVATOR_POSITION", [0.2]);
    let (mut runtime, simulator) = runtime(&fixture, simulator);
    runtime.pre_update().unwrap();
    runtime.pre_update().unwrap();
    runtime.pre_update().unwrap();
    simulator.borrow_mut().clear_operations();

    simulator.borrow_mut().time = duration(22.1);
    runtime.pre_update().unwrap();

    assert_eq!(
        simulator.borrow().operations,
        vec![Operation::Write {
            variable: ARMED_VARIABLE.to_owned(),
            value: 0.0,
        },]
    );
    runtime.stop().unwrap();
    assert_eq!(
        simulator.borrow().operations.last(),
        Some(&Operation::Write {
            variable: ARMED_VARIABLE.to_owned(),
            value: 0.0,
        })
    );
    assert_eq!(
        fixture.telemetry_contents(),
        "pitch.time,pitch.value,elevator_position.time,elevator_position.value,sidestick_pitch_position.time,sidestick_pitch_position.value\n\
             0,0.1,0,0.2,0,0\n"
    );
}

#[test]
fn running_ignores_arming_changes_until_completion_and_requires_a_fresh_start() {
    let fixture = Fixture::new(CONFIG);
    let mut simulator = FakeSimulator::new(duration(30.0));
    simulator.queue_reads(ARMED_VARIABLE, [1.0]);
    simulator.queue_reads("A:PLANE PITCH DEGREES", [0.1, 0.2, 0.3]);
    simulator.queue_reads("L:ELEVATOR_POSITION", [0.3, 0.4, 0.5]);
    let (mut runtime, simulator) = runtime(&fixture, simulator);
    runtime.pre_update().unwrap();
    runtime.pre_update().unwrap();
    runtime.pre_update().unwrap();

    simulator
        .borrow_mut()
        .failures
        .push(Failure::Read(ARMED_VARIABLE.to_owned()));
    for (elapsed, armed) in [(0.25, 0.0), (0.5, 1.0)] {
        simulator.borrow_mut().time = duration(30.0 + elapsed);
        simulator
            .borrow_mut()
            .reads
            .insert(ARMED_VARIABLE.to_owned(), VecDeque::from([armed]));
        simulator.borrow_mut().clear_operations();

        runtime.pre_update().unwrap();

        assert_eq!(
            simulator.borrow().operations,
            vec![
                Operation::Write {
                    variable: "K:AXIS_ELEVATOR_SET".to_owned(),
                    value: elapsed,
                },
                Operation::Read {
                    variable: "A:PLANE PITCH DEGREES".to_owned(),
                    unit: Some("radians".to_owned()),
                },
                Operation::Read {
                    variable: "L:ELEVATOR_POSITION".to_owned(),
                    unit: None,
                },
            ]
        );
    }

    simulator.borrow_mut().time = duration(32.1);
    simulator.borrow_mut().clear_operations();
    runtime.pre_update().unwrap();
    assert_eq!(
        simulator.borrow().operations,
        vec![Operation::Write {
            variable: ARMED_VARIABLE.to_owned(),
            value: 0.0,
        }]
    );
    let completed_telemetry = fixture.telemetry_contents();
    assert!(
        completed_telemetry
            .ends_with("\n0,0.1,0,0.3,0,0\n0.25,0.2,0.25,0.4,0.25,0.25\n0.5,0.3,0.5,0.5,0.5,0.5\n")
    );

    // Reflect the successful reset in the fake's read queue.
    simulator.borrow_mut().failures.clear();
    simulator
        .borrow_mut()
        .reads
        .insert(ARMED_VARIABLE.to_owned(), VecDeque::from([0.0]));
    simulator.borrow_mut().time = duration(33.0);
    runtime.pre_update().unwrap();
    assert_eq!(fixture.telemetry_contents(), completed_telemetry);

    let archived = fixture.archive_telemetry();
    simulator.borrow_mut().queue_reads(ARMED_VARIABLE, [1.0]);
    simulator
        .borrow_mut()
        .queue_reads("A:PLANE PITCH DEGREES", [0.6]);
    simulator
        .borrow_mut()
        .queue_reads("L:ELEVATOR_POSITION", [0.7]);
    simulator.borrow_mut().time = duration(34.0);
    runtime.pre_update().unwrap();
    assert_no_telemetry(&fixture);
    runtime.pre_update().unwrap();
    assert_eq!(fixture.telemetry_contents().lines().count(), 1);
    runtime.pre_update().unwrap();
    runtime.stop().unwrap();
    assert!(
        fixture
            .telemetry_contents()
            .ends_with("\n0,0.6,0,0.7,0,0\n")
    );
    assert_eq!(fs::read_to_string(archived).unwrap(), completed_telemetry);
}

#[test]
fn scenario_restart_reloads_the_updated_config() {
    let fixture = Fixture::new(CONFIG);
    let mut simulator = FakeSimulator::new(duration(10.0));
    simulator.queue_reads(
        ARMED_VARIABLE,
        [
            1.0, // first start
            0.0, // clear previous edge
            1.0, // second start after stop
        ],
    );
    simulator.queue_reads("A:PLANE PITCH DEGREES", [0.25, 0.35, 0.45, 0.55]);
    simulator.queue_reads("L:ELEVATOR_POSITION", [0.5, 0.6, 0.7, 0.8]);
    let (mut runtime, simulator) = runtime(&fixture, simulator);

    runtime
        .pre_update()
        .unwrap_or_else(|error| panic!("first start failed: {error:#}"));
    runtime.pre_update().unwrap();
    runtime.pre_update().unwrap();
    assert_eq!(
            simulator.borrow()
                .operations
                .iter()
                .filter(|operation| matches!(operation, Operation::Write { variable, .. } if variable == "K:AXIS_ELEVATOR_SET"))
                .count(),
            1
        );

    runtime.stop().unwrap();
    simulator.borrow_mut().clear_operations();
    fixture.clear_telemetry_files();

    fs::write(
        &fixture.config_path,
        r#"format_version = 1
input_file = "scenario.csv"

[inject.0]
name = "sidestick_pitch_position"
variable = "K:AXIS_ELEVATOR_SET"
source_range = [-100.0, 100.0]
simulator_range = [-1.0, 1.0]

[inject.1]
name = "sidestick_roll_position"
variable = "K:AXIS_AILERONS_SET"
source_range = [-100.0, 100.0]
simulator_range = [-1.0, 1.0]

[record.0]
name = "pitch"
variable = "A:PLANE PITCH DEGREES"
unit = "radians"

[record.1]
name = "elevator_position"
variable = "L:ELEVATOR_POSITION"
"#,
    )
    .unwrap_or_else(|error| panic!("failed to rewrite fixture config: {error}"));
    fs::write(
            fixture.directory.join("scenario.csv"),
            "sidestick_pitch_position.time,sidestick_pitch_position.value,sidestick_roll_position.time,sidestick_roll_position.value\n0,0,0,0\n1,10,0.2,20\n",
        )
        .unwrap_or_else(|error| panic!("failed to rewrite fixture scenario: {error}"));

    runtime
        .pre_update()
        .unwrap_or_else(|error| panic!("first disarmed transition failed: {error:#}"));
    assert!(
        simulator
            .borrow_mut()
            .operations
            .iter()
            .all(|operation| !matches!(operation, Operation::Write { .. }))
    );

    runtime
        .pre_update()
        .unwrap_or_else(|error| panic!("second start failed: {error:#}"));
    runtime.pre_update().unwrap();
    runtime.pre_update().unwrap();
    assert!(
            simulator.borrow()
                .operations
                .iter()
                .any(|operation| matches!(operation, Operation::Write { variable, .. } if variable == "K:AXIS_ELEVATOR_SET"))
        );
    assert!(
            simulator.borrow()
                .operations
                .iter()
                .any(|operation| matches!(operation, Operation::Write { variable, .. } if variable == "K:AXIS_AILERONS_SET"))
        );
    runtime.stop().unwrap();
}

#[test]
fn telemetry_creation_failure_during_conversion_resets_arming_and_allows_rearming() {
    let (input_config, _) = CONFIG.split_once("[record.0]").unwrap();
    let fixture = Fixture::new(input_config);
    let mut simulator = FakeSimulator::new(duration(100.0));
    simulator.queue_reads(ARMED_VARIABLE, [1.0]);
    let (mut runtime, simulator) = runtime(&fixture, simulator);
    let output = fixture.directory.join("output");
    runtime = runtime.with_output(&output);
    runtime.pre_update().unwrap();
    simulator.borrow_mut().clear_operations();

    let error = runtime.pre_update().unwrap_err();

    assert!(matches!(
        error.downcast_ref::<RecordingError>(),
        Some(RecordingError::CreateFile { .. })
    ));
    assert_no_telemetry(&fixture);
    assert_eq!(
        simulator.borrow().operations,
        vec![Operation::Write {
            variable: ARMED_VARIABLE.to_owned(),
            value: 0.0,
        }]
    );

    fs::create_dir(&output).unwrap();
    simulator
        .borrow_mut()
        .queue_reads(ARMED_VARIABLE, [0.0, 1.0]);
    runtime.pre_update().unwrap();
    runtime.pre_update().unwrap();
    assert_eq!(fs::read_dir(&output).unwrap().count(), 0);
    runtime.pre_update().unwrap();
    assert!(telemetry_path(&output).exists());
    runtime.pre_update().unwrap();
    runtime.stop().unwrap();
    assert!(
        fs::read_to_string(telemetry_path(&output))
            .unwrap()
            .ends_with("\n0,0\n")
    );
}

#[test]
fn recording_validation_failures_include_the_signal_and_prevent_injection() {
    let config = CONFIG.replace("A:PLANE PITCH DEGREES", "A:BAD)NAME");
    let fixture = Fixture::new(&format!("{config}\n[initialisation]\nflaps = 1\n"));
    let mut simulator = FakeSimulator::new(duration(40.0));
    simulator.queue_reads(ARMED_VARIABLE, [1.0]);
    let (mut runtime, simulator) = runtime(&fixture, simulator);
    simulator.borrow_mut().clear_operations();

    let error = runtime
        .pre_update()
        .expect_err("recording validation should fail");

    assert!(matches!(error.downcast_ref::<InputError>(),
        Some(InputError::Parse { source, .. }) if matches!(source.as_ref(),
            ConfigError::InvalidVariable { signal, .. } if signal == "pitch")
    ));
    assert_eq!(
        simulator.borrow().operations,
        vec![
            Operation::Read {
                variable: ARMED_VARIABLE.to_owned(),
                unit: None,
            },
            Operation::Write {
                variable: ARMED_VARIABLE.to_owned(),
                value: 0.0
            },
        ]
    );
    runtime.stop().unwrap();
    assert_no_telemetry(&fixture);
}

#[test]
fn injection_failures_include_the_signal_and_prevent_sampling() {
    let fixture = Fixture::new(CONFIG);
    let mut simulator = FakeSimulator::new(duration(50.0));
    simulator.queue_reads(ARMED_VARIABLE, [1.0]);
    simulator
        .failures
        .push(Failure::Write("K:AXIS_ELEVATOR_SET".to_owned()));
    let (mut runtime, simulator) = runtime(&fixture, simulator);
    simulator.borrow_mut().clear_operations();

    runtime.pre_update().unwrap();
    runtime.pre_update().unwrap();
    let error = runtime
        .pre_update()
        .expect_err("input injection should fail");

    match error.downcast_ref::<InjectionError>() {
        Some(InjectionError::Write { signal, .. }) if signal == "sidestick_pitch_position" => {}
        unexpected => {
            panic!("expected injection error for sidestick_pitch_position, got: {unexpected:?}")
        }
    }
    assert!(simulator.borrow().operations.iter().all(|operation| {
        if let Operation::Read { variable, .. } = operation {
            !(variable == "A:PLANE PITCH DEGREES" || variable == "L:ELEVATOR_POSITION")
        } else {
            true
        }
    }));
    simulator.borrow_mut().failures.clear();
    runtime.stop().unwrap();
}

#[test]
fn sampling_failures_include_the_signal_after_input_injection() {
    let fixture = Fixture::new(CONFIG);
    let mut simulator = FakeSimulator::new(duration(60.0));
    simulator.queue_reads(ARMED_VARIABLE, [1.0]);
    simulator
        .failures
        .push(Failure::Read("A:PLANE PITCH DEGREES".to_owned()));
    let (mut runtime, simulator) = runtime(&fixture, simulator);
    simulator.borrow_mut().clear_operations();

    runtime.pre_update().unwrap();
    runtime.pre_update().unwrap();
    let error = runtime
        .pre_update()
        .expect_err("telemetry sampling should fail");

    match error.downcast_ref::<TelemetryError>() {
        Some(TelemetryError::SampleSignal { signal, .. }) if signal == "pitch" => {}
        unexpected => panic!("expected sample error for pitch, got: {unexpected:?}"),
    }
    let injection_index = simulator
        .borrow_mut()
        .operations
        .iter()
        .position(|operation| {
            if let Operation::Write { variable, .. } = operation {
                variable == "K:AXIS_ELEVATOR_SET"
            } else {
                false
            }
        })
        .expect("input was not injected");
    let sampling_index = simulator
        .borrow_mut()
        .operations
        .iter()
        .position(|operation| {
            if let Operation::Read { variable, .. } = operation {
                variable == "A:PLANE PITCH DEGREES"
            } else {
                false
            }
        })
        .expect("recording was not sampled");
    assert!(injection_index < sampling_index);
    simulator.borrow_mut().failures.clear();
    runtime.stop().unwrap();
}

#[test]
fn invalid_config_or_initial_input_can_be_corrected_and_rearmed() {
    for invalid_config in [true, false] {
        let fixture = initialisation_fixture();
        let valid_config = fs::read_to_string(&fixture.config_path).unwrap();
        if invalid_config {
            fs::write(&fixture.config_path, "format_version =").unwrap();
        } else {
            fs::write(
                fixture.directory.join("scenario.csv"),
                "sidestick_pitch_position.time,sidestick_pitch_position.value\n0,invalid\n1,1\n",
            )
            .unwrap();
        }
        let mut simulator = FakeSimulator::new(duration(100.0));
        simulator.queue_reads(ARMED_VARIABLE, [1.0]);
        let (mut runtime, simulator) = runtime(&fixture, simulator);
        simulator.borrow_mut().clear_operations();
        let error = runtime.pre_update().unwrap_err();
        assert!(format!("{error:#}").contains(if invalid_config {
            "replayer_config.toml"
        } else {
            "scenario.csv"
        }));
        assert!(simulator.borrow().operations.iter().all(|op| matches!(
            op,
            Operation::Read { variable, .. } | Operation::Write { variable, .. }
                if variable == ARMED_VARIABLE
        )));
        assert_eq!(
            simulator.borrow().operations.last(),
            Some(&Operation::Write {
                variable: ARMED_VARIABLE.to_owned(),
                value: 0.0,
            })
        );
        assert_no_telemetry(&fixture);
        fs::write(&fixture.config_path, valid_config).unwrap();
        fs::write(fixture.directory.join("scenario.csv"), SCENARIO).unwrap();

        simulator
            .borrow_mut()
            .queue_reads(ARMED_VARIABLE, [0.0, 1.0]);
        runtime.pre_update().unwrap();
        runtime.pre_update().unwrap();
        assert_no_telemetry(&fixture);
        runtime.pre_update().unwrap();
        assert_eq!(fixture.telemetry_contents().lines().count(), 1);
        runtime.pre_update().unwrap();
        runtime.stop().unwrap();
        assert!(fixture.telemetry_contents().ends_with("\n0,0\n"));
    }
}

#[test]
fn stopping_initialisation_allows_a_fresh_run() {
    let fixture = initialisation_fixture();
    let mut simulator = FakeSimulator::new(duration(100.0));
    simulator.queue_reads(ARMED_VARIABLE, [1.0, 1.0]);
    simulator.string_reads.push_back(Ok("A20N".to_owned()));
    simulator.queue_reads(AIRCRAFT_READY, [1.0]);
    simulator.queue_reads("L:A32NX_AIRFRAME_ZFW", [59000.0]);
    simulator.queue_reads("L:A32NX_AIRFRAME_GW", [64000.0]);
    simulator.queue_reads("L:A32NX_AIRFRAME_GW_CG_PERCENT_MAC", [25.0]);
    let (mut runtime, simulator) = runtime(&fixture, simulator);
    runtime.pre_update().unwrap();
    runtime.pre_update().unwrap();
    runtime.stop().unwrap();
    assert_no_telemetry(&fixture);
    simulator.borrow_mut().time = duration(150.0);
    runtime.pre_update().unwrap();
    assert_no_telemetry(&fixture);
    runtime.pre_update().unwrap();
    assert_eq!(fixture.telemetry_contents().lines().count(), 1);
    runtime.pre_update().unwrap();
    runtime.stop().unwrap();
    assert!(fixture.telemetry_contents().ends_with("\n0,0\n"));
}

#[test]
fn backwards_playback_clock_preserves_output_and_allows_rearming() {
    let fixture = Fixture::new(INJECTED_VALUES_ONLY_CONFIG);
    let mut simulator = FakeSimulator::new(duration(100.0));
    simulator.queue_reads(ARMED_VARIABLE, [1.0]);
    simulator.queue_reads("A:PLANE PITCH DEGREES", [0.25]);
    let (mut runtime, simulator) = runtime(&fixture, simulator);
    runtime.pre_update().unwrap();
    runtime.pre_update().unwrap();
    runtime.pre_update().unwrap();
    simulator.borrow_mut().time = duration(99.0);
    let error = runtime.pre_update().unwrap_err();
    assert!(matches!(error.downcast_ref::<PlaybackError>(),
        Some(PlaybackError::Backwards {previous, current})
            if *previous == duration(100.0) && *current == duration(99.0)));
    assert!(fixture.telemetry_contents().ends_with("\n0,0.25,0,0\n"));
    let partial_telemetry = fixture.telemetry_contents();
    let archived = fixture.archive_telemetry();
    simulator.borrow_mut().time = duration(150.0);
    simulator
        .borrow_mut()
        .queue_reads(ARMED_VARIABLE, [0.0, 1.0]);
    simulator
        .borrow_mut()
        .queue_reads("A:PLANE PITCH DEGREES", [0.75, 1.0]);
    simulator.borrow_mut().clear_operations();
    runtime.pre_update().unwrap();
    assert_no_replay_writes(&simulator.borrow());
    runtime.pre_update().unwrap();
    assert_no_telemetry(&fixture);
    runtime.pre_update().unwrap();
    assert_eq!(fixture.telemetry_contents().lines().count(), 1);
    runtime.pre_update().unwrap();
    simulator.borrow_mut().time = duration(150.5);
    runtime.pre_update().unwrap();
    runtime.stop().unwrap();
    assert!(
        fixture
            .telemetry_contents()
            .ends_with("\n0,0.75,0,0\n0.5,1,0.5,0.5\n")
    );
    assert_eq!(fs::read_to_string(archived).unwrap(), partial_telemetry);
}

#[test]
fn clock_failure_retains_output_and_failed_reset_requires_a_manual_edge() {
    let (input_config, _) = CONFIG.split_once("[record.0]").unwrap();
    let fixture = Fixture::new(input_config);
    let mut simulator = FakeSimulator::new(duration(100.0));
    simulator.queue_reads(ARMED_VARIABLE, [1.0]);
    let (mut runtime, simulator) = runtime(&fixture, simulator);
    runtime.pre_update().unwrap();
    runtime.pre_update().unwrap();
    runtime.pre_update().unwrap();
    simulator.borrow_mut().time = duration(100.5);
    runtime.pre_update().unwrap();
    simulator
        .borrow_mut()
        .failures
        .push(Failure::SimulationTime);
    simulator
        .borrow_mut()
        .failures
        .push(Failure::Write(ARMED_VARIABLE.to_owned()));
    simulator.borrow_mut().clear_operations();
    let error = runtime.pre_update().unwrap_err();
    assert!(matches!(
        error.downcast_ref::<AdapterError>(),
        Some(AdapterError::SimulationTimeUnavailable)
    ));
    assert_eq!(
        simulator.borrow().operations,
        vec![Operation::Write {
            variable: ARMED_VARIABLE.to_owned(),
            value: 0.0,
        }]
    );
    assert!(fixture.telemetry_contents().ends_with("\n0.5,0.5\n"));
    let partial_telemetry = fixture.telemetry_contents();
    simulator
        .borrow_mut()
        .failures
        .retain(|f| *f != Failure::SimulationTime);
    // The stale high value must neither start a run nor trigger another reset.
    observations(&simulator, ARMED_VARIABLE, [1.0, 0.0, 1.0]);
    simulator.borrow_mut().clear_operations();
    runtime.pre_update().unwrap();
    assert_eq!(
        simulator.borrow().operations,
        [Operation::Read {
            variable: ARMED_VARIABLE.to_owned(),
            unit: None,
        }]
    );
    let archived = fixture.archive_telemetry();
    runtime.pre_update().unwrap();
    runtime.pre_update().unwrap();
    assert_no_telemetry(&fixture);
    runtime.pre_update().unwrap();
    assert_eq!(fixture.telemetry_contents().lines().count(), 1);
    runtime.pre_update().unwrap();
    simulator.borrow_mut().time = duration(101.0);
    runtime.pre_update().unwrap();
    simulator.borrow_mut().failures.clear();
    runtime.stop().unwrap();
    assert!(fixture.telemetry_contents().ends_with("\n0,0\n0.5,0.5\n"));
    assert_eq!(fs::read_to_string(archived).unwrap(), partial_telemetry);
}

#[test]
fn a_single_sample_is_applied_at_zero_only() {
    let (config, _) = CONFIG.split_once("[record.0]").unwrap();
    let fixture = Fixture::new(config);
    fs::write(
        fixture.directory.join("scenario.csv"),
        "sidestick_pitch_position.time,sidestick_pitch_position.value\n0,50\n",
    )
    .unwrap();
    let mut fake = FakeSimulator::new(duration(10.));
    fake.queue_reads(ARMED_VARIABLE, [1.]);
    let (mut runtime, simulator) = runtime(&fixture, fake);
    runtime.pre_update().unwrap();
    runtime.pre_update().unwrap();
    runtime.pre_update().unwrap();
    simulator.borrow_mut().time = duration(10.1);
    runtime.pre_update().unwrap();
    assert_eq!(
        fixture.telemetry_contents(),
        "sidestick_pitch_position.time,sidestick_pitch_position.value\n0,0.5\n"
    );
}

#[test]
fn replay_applies_the_configured_axis_range_without_clamping() {
    let (input, _) = CONFIG.split_once("[record.0]").unwrap();
    let fixture = Fixture::new(&input.replace("[-1.0, 1.0]", "[-20000, 20000]"));
    fs::write(
        fixture.directory.join("scenario.csv"),
        SCENARIO.replace("0,0\n", "0,-100\n"),
    )
    .unwrap();
    let mut fake = FakeSimulator::new(duration(10.));
    fake.queue_reads(ARMED_VARIABLE, [1.]);
    let (mut runtime, simulator) = runtime(&fixture, fake);
    runtime.pre_update().unwrap();
    runtime.pre_update().unwrap();
    for (time, expected) in [(10., -20_000.), (10.5, 0.), (11., 20_000.)] {
        simulator.borrow_mut().time = duration(time);
        runtime.pre_update().unwrap();
        assert_eq!(
            last_write(&simulator.borrow(), "K:AXIS_ELEVATOR_SET"),
            expected
        );
    }
    runtime.stop().unwrap();
    assert!(
        fixture
            .telemetry_contents()
            .ends_with("\n0,-20000\n0.5,0\n1,20000\n")
    );
}

#[test]
fn invalid_destinations_are_rejected_before_detection_on_each_arm() {
    let fixture = initialisation_fixture();
    let config = fs::read_to_string(&fixture.config_path).unwrap();
    let mut fake = FakeSimulator::new(duration(10.));
    fake.queue_reads(ARMED_VARIABLE, [1., 1.]);
    let (mut runtime, simulator) = runtime(&fixture, fake);
    for invalid in ["UNKNOWN:INPUT", "A:PLANE ALTITUDE"] {
        fs::write(
            &fixture.config_path,
            config.replace("K:AXIS_ELEVATOR_SET", invalid),
        )
        .unwrap();
        let error = runtime.pre_update().unwrap_err();
        assert!(
            matches!(error.downcast_ref::<InputError>(),
                Some(InputError::Parse { source, .. }) if matches!(source.as_ref(),
                    ConfigError::InvalidVariable { signal, .. } if signal == "sidestick_pitch_position")),
            "{error:#}"
        );
        assert!(
            !simulator
                .borrow()
                .operations
                .iter()
                .any(|op| matches!(op, Operation::ReadString(_)))
        );
        assert_no_telemetry(&fixture);
    }
}

#[test]
fn late_parse_error_identifies_file_line_and_signal_before_any_frame_writes() {
    let (config, _) = CONFIG.split_once("[record.0]").unwrap();
    let fixture = Fixture::new(config);
    let path = fixture.directory.join("scenario.csv");
    fs::write(&path, SCENARIO.replace("2,0", "2,invalid")).unwrap();
    let mut fake = FakeSimulator::new(duration(10.));
    fake.queue_reads(ARMED_VARIABLE, [1.]);
    let (mut runtime, simulator) = runtime(&fixture, fake);
    runtime.pre_update().unwrap();
    runtime.pre_update().unwrap();
    runtime.pre_update().unwrap();
    simulator.borrow_mut().time = duration(11.1);
    simulator.borrow_mut().clear_operations();
    let error = runtime.pre_update().unwrap_err().to_string();
    for context in [
        "scenario.csv",
        "CSV line 4",
        "sidestick_pitch_position",
        "value",
    ] {
        assert!(error.contains(context), "{error}");
    }
    assert_no_replay_writes(&simulator.borrow());
    assert!(fixture.telemetry_contents().ends_with("\n0,0\n"));
}

#[test]
fn repeated_timestamps_skip_injection_and_sampling_but_allow_stop() {
    let fixture = Fixture::new(CONFIG);
    let mut fake = FakeSimulator::new(duration(100.0));
    fake.queue_reads(ARMED_VARIABLE, [1.0]);
    fake.queue_reads("A:PLANE PITCH DEGREES", [1.0, 2.0]);
    fake.queue_reads("L:ELEVATOR_POSITION", [3.0, 4.0]);
    let (mut runtime, simulator) = runtime(&fixture, fake);
    runtime.pre_update().unwrap(); // Arm
    runtime.pre_update().unwrap(); // Initialise at the same timestamp
    for now in [100.0, 100.5] {
        simulator.borrow_mut().time = duration(now);
        simulator.borrow_mut().clear_operations();
        runtime.pre_update().unwrap();
        assert_eq!(simulator.borrow().operations.len(), 3);
        simulator.borrow_mut().clear_operations();
        for _ in 0..3 {
            runtime.pre_update().unwrap();
        }
        assert!(simulator.borrow().operations.is_empty());
    }
    runtime.stop().unwrap();
    assert_eq!(
        simulator.borrow().operations,
        [Operation::Write {
            variable: ARMED_VARIABLE.into(),
            value: 0.0,
        }]
    );
    let csv = fixture.telemetry_contents();
    assert_eq!(csv.lines().count(), 3);
    assert!(csv.ends_with("\n0,1,0,3,0,0\n0.5,2,0.5,4,0.5,0.5\n"));
}
