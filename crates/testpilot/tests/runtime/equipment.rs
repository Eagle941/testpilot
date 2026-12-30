use super::*;

#[test]
fn ths_only_initialisation_does_not_load_or_read_mass_balance() {
    let (fixture, mut runtime, simulator) = trim_runtime();
    let config = fs::read_to_string(&fixture.config_path).unwrap();
    fs::write(
        &fixture.config_path,
        config.replace("zfw = 60000\ngw = 65000\ngwcg = 25\n", ""),
    )
    .unwrap();
    for variable in [
        "L:A32NX_AIRFRAME_ZFW",
        "L:A32NX_AIRFRAME_GW",
        "L:A32NX_AIRFRAME_GW_CG_PERCENT_MAC",
        DEVELOPER_STATE,
    ] {
        simulator.borrow_mut().reads.remove(variable);
    }
    runtime.pre_update().unwrap();
    for now in [100.5, 101.0] {
        simulator.borrow_mut().time = duration(now);
        runtime.pre_update().unwrap();
        assert_no_telemetry(&fixture);
    }
    assert!(simulator.borrow().operations.iter().all(|op| match op {
        Operation::Write { variable, .. } =>
            variable == ARMED_VARIABLE
                || variable == AIRCRAFT_READY
                || variable == "K:AXIS_ELEV_TRIM_SET",
        Operation::Read { variable, .. } => !variable.starts_with("L:A32NX_AIRFRAME_"),
        _ => true,
    }));
    simulator.borrow_mut().time = duration(102.0);
    runtime.pre_update().unwrap();
    simulator.borrow_mut().time = duration(102.5);
    runtime.pre_update().unwrap();
    runtime.stop().unwrap();
    assert!(fixture.telemetry_contents().ends_with("\n0,0\n"));
}

#[test]
fn loading_finishes_before_trim_setup_and_is_not_restarted_during_trim_verification() {
    let (fixture, mut runtime, simulator) = trim_runtime();
    runtime.pre_update().unwrap();
    start_loading(&mut runtime, &simulator, 60000.0, 23.94);
    for now in [100.5, 101.0, 102.0] {
        simulator.borrow_mut().time = duration(now);
        runtime.pre_update().unwrap();
        assert_no_telemetry(&fixture);
        assert!(!simulator.borrow().operations.iter().any(|op| matches!(op, Operation::Write { variable, .. } if variable == "K:AXIS_ELEVATOR_SET")));
    }
    assert_eq!(simulator.borrow().operations.iter().filter(|op|
        matches!(op, Operation::Write { variable, value: 1.0 } if variable == "K:AXIS_ELEV_TRIM_SET")
    ).count(), 2);
    // Trim verification must not trigger another boarding request.
    assert_eq!(simulator.borrow().operations.iter().filter(|op|
        matches!(op, Operation::Write { variable, .. } if variable == "L:A32NX_BOARDING_STARTED_BY_USR")
    ).count(), 1);
    simulator.borrow_mut().clear_operations();
    simulator.borrow_mut().time = duration(102.5);
    runtime.pre_update().unwrap();
    simulator.borrow_mut().clear_operations();
    simulator.borrow_mut().time = duration(103.0);
    runtime.pre_update().unwrap();
    runtime.stop().unwrap();
    assert!(fixture.telemetry_contents().contains("\n0,0\n"));
    assert!(!simulator.borrow().operations.iter().any(|op|
        matches!(op, Operation::Write { variable, .. } if variable == "K:AXIS_ELEV_TRIM_SET" || variable.starts_with("L:A32NX_"))));
}

#[test]
fn trim_failures_and_timeout_stop_without_telemetry() {
    for failure in [
        Some(Failure::Read("L:A32NX_HYD_TRIM_WHEEL_PERCENT".to_owned())),
        Some(Failure::Write("K:AXIS_ELEV_TRIM_SET".to_owned())),
        Some(Failure::Write("L:A32NX_PAX_A_DESIRED".to_owned())),
        None,
    ] {
        let (fixture, mut runtime, simulator) = trim_runtime();
        runtime.pre_update().unwrap();
        if matches!(&failure, Some(Failure::Read(variable)) if variable == "L:A32NX_HYD_TRIM_WHEEL_PERCENT")
            || matches!(&failure, Some(Failure::Write(variable)) if variable == "K:AXIS_ELEV_TRIM_SET")
        {
            start_loading(&mut runtime, &simulator, 60000.0, 23.94);
            runtime.pre_update().unwrap();
        }
        let timeout = failure.is_none();
        simulator.borrow_mut().failures.extend(failure);
        simulator.borrow_mut().time = duration(if timeout { 160.0 } else { 101.0 });
        simulator.borrow_mut().clear_operations();
        let error = runtime.pre_update().unwrap_err();
        assert!(error.downcast_ref::<InitialisationError>().is_some());
        if timeout {
            assert!(matches!(
                error.downcast_ref::<InitialisationError>(),
                Some(InitialisationError::Timeout { .. })
            ));
            assert!(
                !simulator
                    .borrow()
                    .operations
                    .iter()
                    .any(|op| matches!(op, Operation::Write { variable, .. } if variable != ARMED_VARIABLE)),
                "timeout must precede all loading and trim submissions"
            );
        }
        runtime.stop().unwrap();
        assert_no_telemetry(&fixture);
        assert!(!simulator.borrow().operations.iter().any(|op| matches!(op, Operation::Write { variable, .. } if variable == "K:AXIS_ELEVATOR_SET")));
        assert_eq!(
            simulator.borrow().operations.last(),
            Some(&Operation::Write {
                variable: ARMED_VARIABLE.to_owned(),
                value: 0.0
            })
        );
    }
}

#[test]
fn missing_trim_interface_fails_before_loading_writes() {
    let (fixture, mut runtime, simulator) = trim_runtime();
    runtime.pre_update().unwrap();
    simulator
        .borrow_mut()
        .reads
        .remove("L:A32NX_HYD_TRIM_WHEEL_PERCENT");
    simulator.borrow_mut().clear_operations();
    let error = runtime.pre_update().unwrap_err();
    assert!(matches!(
        error.downcast_ref::<InitialisationError>(),
        Some(InitialisationError::MissingInterface {
            variable: TRIM_POSITION
        })
    ));
    assert!(
        !simulator.borrow().operations.iter().any(
            |op| matches!(op, Operation::Write { variable, .. } if variable != ARMED_VARIABLE)
        )
    );
    runtime.stop().unwrap();
    assert_no_telemetry(&fixture);
}

#[test]
fn unsupported_aircraft_skip_trim() {
    let (fixture, mut runtime, simulator) = trim_runtime();
    simulator.borrow_mut().string_reads = VecDeque::from([Ok("C172".to_owned())]);
    simulator.borrow_mut().clear_operations();
    runtime.pre_update().unwrap();
    runtime.pre_update().unwrap();
    runtime.pre_update().unwrap();
    assert!(!simulator.borrow().operations.iter().any(|op| match op {
        Operation::Read { variable, .. } | Operation::Write { variable, .. } =>
            variable.contains("TRIM"),
        _ => false,
    }));
    runtime.stop().unwrap();
    assert!(fixture.telemetry_contents().ends_with("\n0,0\n"));
}

#[test]
fn invalid_readiness_aborts_detection_without_starting_replay() {
    for fail in [false, true] {
        let (fixture, mut runtime, simulator) = lever_runtime("flaps = 1");
        observations(&simulator, AIRCRAFT_READY, [f64::NAN, 1.0]);
        if fail {
            simulator
                .borrow_mut()
                .failures
                .push(Failure::Read(AIRCRAFT_READY.to_owned()));
        }
        simulator.borrow_mut().clear_operations();
        let error = runtime.pre_update().unwrap_err();
        match error.downcast_ref::<AdapterError>().unwrap() {
            AdapterError::ReadFailed { variable } if fail => assert_eq!(variable, AIRCRAFT_READY),
            AdapterError::NonFiniteRead { variable, .. } if !fail => {
                assert_eq!(variable, AIRCRAFT_READY)
            }
            other => panic!("unexpected detection error: {other}"),
        }
        assert_eq!(
            write_operations(&simulator.borrow()),
            [Operation::Write {
                variable: ARMED_VARIABLE.to_owned(),
                value: 0.0
            }]
        );
        assert_no_telemetry(&fixture);
    }
}

#[test]
fn unsupported_or_unidentified_aircraft_enter_running_through_initialising() {
    for model in [Some("C172"), Some("A20N"), Some(""), None] {
        let fixture = initialisation_fixture();
        let mut simulator = FakeSimulator::new(duration(100.0));
        simulator.queue_reads(ARMED_VARIABLE, [1.0, 1.0]);
        if let Some(model) = model {
            simulator.string_reads.push_back(Ok(model.to_owned()));
        }
        let config_path = fixture.config_path.clone();
        let simulator = Rc::new(RefCell::new(simulator));
        let mut runtime =
            Runtime::new(config_path, SharedSimulator(Rc::clone(&simulator))).unwrap();
        runtime.pre_update().unwrap(); // Unsupported aircraft must skip loading operations.
        assert_no_replay_writes(&simulator.borrow());
        assert_no_telemetry(&fixture);
        simulator.borrow_mut().time = duration(100.25);
        simulator
            .borrow_mut()
            .failures
            .push(Failure::Read(ARMED_VARIABLE.to_owned()));
        runtime.pre_update().unwrap();
        assert_no_replay_writes(&simulator.borrow());
        assert_eq!(fixture.telemetry_contents().lines().count(), 1);
        simulator.borrow_mut().time = duration(100.75);
        runtime.pre_update().unwrap();
        simulator.borrow_mut().time = duration(101.25);
        runtime.pre_update().unwrap();
        assert_eq!(
            simulator
                .borrow_mut()
                .operations
                .iter()
                .filter(|op| matches!(op, Operation::ReadString(_)))
                .count(),
            1
        );
        assert!(!simulator.borrow().operations.iter().any(|operation| matches!(
            operation,
            Operation::Write { variable, .. } if variable != "K:AXIS_ELEVATOR_SET" && variable != ARMED_VARIABLE
        )));
        runtime.stop().unwrap();
        assert_eq!(
            fixture.telemetry_contents(),
            "sidestick_pitch_position.time,sidestick_pitch_position.value\n0,0\n0.5,0.5\n"
        );
    }
}

#[test]
fn support_is_checked_again_when_a_new_run_is_armed() {
    let fixture = initialisation_fixture();
    let mut simulator = FakeSimulator::new(duration(100.0));
    simulator.queue_reads(ARMED_VARIABLE, [1.0, 0.0, 1.0]);
    simulator
        .string_reads
        .extend([Ok("unknown".to_owned()), Ok("A20N".to_owned())]);
    simulator.queue_reads("L:A32NX_IS_READY", [0.0]);
    simulator.queue_reads("L:A32NX_AIRFRAME_ZFW", [59000.0]);
    simulator.queue_reads("L:A32NX_AIRFRAME_GW", [64000.0]);
    simulator.queue_reads("L:A32NX_AIRFRAME_GW_CG_PERCENT_MAC", [25.0]);
    let config_path = fixture.config_path.clone();
    let simulator = Rc::new(RefCell::new(simulator));
    let mut runtime = Runtime::new(config_path, SharedSimulator(Rc::clone(&simulator))).unwrap();
    runtime.pre_update().unwrap();
    runtime.stop().unwrap();
    fixture.clear_telemetry_files();
    runtime.pre_update().unwrap();
    runtime.pre_update().unwrap();
    assert_eq!(
        simulator
            .borrow_mut()
            .operations
            .iter()
            .filter(|op| matches!(op, Operation::ReadString(_)))
            .count(),
        2
    );
    runtime.stop().unwrap();
    assert_no_telemetry(&fixture);
}

#[test]
fn unreachable_a32nx_loading_fails_safely_without_replay_or_telemetry() {
    let fixture = Fixture::new(&format!(
        "{CONFIG}\n[initialisation]\nzfw = 60000.0\ngw = 65000.0\ngwcg = 99.0\n"
    ));
    let mut simulator = FakeSimulator::new(duration(100.0));
    simulator.queue_reads(ARMED_VARIABLE, [1.0]);
    simulator
        .string_reads
        .push_back(Ok("TT:ATCCOM.AC_MODEL_A20N.0.text".to_owned()));
    simulator.queue_reads("L:A32NX_IS_READY", [1.0]);
    let config_path = fixture.config_path.clone();
    let simulator = Rc::new(RefCell::new(simulator));
    let mut runtime = Runtime::new(config_path, SharedSimulator(Rc::clone(&simulator))).unwrap();
    runtime.pre_update().unwrap();
    let error = runtime.pre_update().unwrap_err();
    assert!(matches!(
        error.downcast_ref::<InitialisationError>(),
        Some(InitialisationError::UnreachableLoading { .. })
    ));
    runtime.stop().unwrap();
    assert_no_replay_writes(&simulator.borrow());
    assert_no_telemetry(&fixture);
}

#[test]
fn each_lever_commands_only_its_group_and_stopped_flaps_are_immediately_ready() {
    for (settings, event, variables) in [
        ("flaps = 0", "K:FLAPS_UP", MOVEMENT_VARIABLES),
        ("flaps = 1", "K:FLAPS_1", MOVEMENT_VARIABLES),
        ("flaps = 2", "K:FLAPS_2", MOVEMENT_VARIABLES),
        ("flaps = 3", "K:FLAPS_3", MOVEMENT_VARIABLES),
        ("flaps = 4", "K:FLAPS_DOWN", MOVEMENT_VARIABLES),
        ("landing_gear = 'down'", "K:GEAR_DOWN", GEAR_VARIABLES),
        ("landing_gear = 'up'", "K:GEAR_UP", GEAR_VARIABLES),
    ] {
        let (fixture, mut runtime, simulator) = lever_runtime(settings);
        if event == "K:GEAR_UP" {
            for variable in GEAR_VARIABLES {
                observations(&simulator, variable, [packed(0, 3); 2]);
            }
        }
        runtime.pre_update().unwrap();
        assert_no_telemetry(&fixture);
        simulator.borrow_mut().clear_operations();
        runtime.pre_update().unwrap(); // Same timestamp; there is no submission-time gate.
        assert_eq!(fixture.telemetry_contents().lines().count(), 1);
        let operations = simulator.borrow().operations.clone();
        assert!(operations.iter().any(
            |op| matches!(op, Operation::Write { variable, value: 0.0 } if variable == event)
        ));
        assert!(operations.iter().all(|op| match op {
            Operation::Write { variable, .. } if variable == AIRCRAFT_READY => true,
            Operation::Write { variable, value } => variable == event && *value == 0.0,
            Operation::Read { variable, unit } => {
                if variable == SIM_ON_GROUND {
                    event == "K:GEAR_UP" && unit.as_deref() == Some("bool")
                } else if variable == CALIBRATED_AIRSPEED || variable == AIRSPEED_MACH {
                    event.starts_with("K:GEAR_")
                        && unit.as_deref()
                            == Some(if variable == CALIBRATED_AIRSPEED {
                                "knots"
                            } else {
                                "mach"
                            })
                } else {
                    variables.contains(&variable.as_str()) && unit.is_none()
                }
            }
            _ => false,
        }));
        simulator.borrow_mut().clear_operations();
        runtime.pre_update().unwrap();
        assert!(simulator.borrow().operations.iter().all(|op| matches!(op, Operation::Write { variable, .. } if variable == "K:AXIS_ELEVATOR_SET")));
        runtime.stop().unwrap();
        assert_eq!(fixture.telemetry_contents().lines().count(), 2);
    }
}

#[test]
fn already_retracted_gear_can_be_ready_above_the_retraction_operating_limit() {
    let (fixture, mut runtime, simulator) = lever_runtime("landing_gear = 'up'");
    observations(&simulator, CALIBRATED_AIRSPEED, [287.0]);
    observations(&simulator, AIRSPEED_MACH, [0.7]);
    for variable in GEAR_VARIABLES {
        observations(&simulator, variable, [packed(0, 3); 2]);
    }
    runtime.pre_update().unwrap();
    simulator.borrow_mut().clear_operations();
    runtime.pre_update().unwrap();
    assert!(!writes_to(&simulator, "K:GEAR_UP"));
    assert_eq!(fixture.telemetry_contents().lines().count(), 1);
    runtime.stop().unwrap();
}

#[test]
fn gear_down_target_above_the_extended_speed_limit_fails_before_commands() {
    let (fixture, mut runtime, simulator) =
        flight_runtime("calibrated_airspeed = 280.001\nlanding_gear = 'down'");
    runtime.pre_update().unwrap();
    simulator.borrow_mut().clear_operations();
    let error = runtime.pre_update().unwrap_err();
    assert!(matches!(
        error.downcast_ref::<InitialisationError>(),
        Some(InitialisationError::GearExtendedSpeedLimit {
            target: 280.001,
            maximum: 280.0
        })
    ));
    assert_no_replay_writes(&simulator.borrow());
    assert_no_telemetry(&fixture);
    runtime.stop().unwrap();
}

#[test]
fn gear_up_waits_for_airborne_readback_while_altitude_reposition_continues() {
    let (fixture, mut runtime, simulator) =
        flight_runtime("pressure_altitude = 10000.0\nlanding_gear = 'up'");
    observations(&simulator, CALIBRATED_AIRSPEED, [200.0; 2]);
    observations(&simulator, PRESSURE_ALTITUDE, [10000.0; 2]);
    observations(&simulator, SIM_ON_GROUND, [1.0, 0.0, 0.0]);
    runtime.pre_update().unwrap();
    simulator.borrow_mut().clear_operations();
    runtime.pre_update().unwrap();
    assert!(writes_to(&simulator, PLANE_ALTITUDE));
    assert!(!writes_to(&simulator, "K:GEAR_UP"));
    assert_no_telemetry(&fixture);

    observations(&simulator, PRESSURE_ALTITUDE, [10000.0]);
    for variable in GEAR_VARIABLES {
        observations(&simulator, variable, [packed(0, 3)]);
    }
    simulator.borrow_mut().time = duration(100.5);
    simulator.borrow_mut().clear_operations();
    runtime.pre_update().unwrap();
    let writes: Vec<_> = simulator
        .borrow()
        .operations
        .iter()
        .filter_map(|operation| match operation {
            Operation::Write { variable, .. } => Some(variable.clone()),
            _ => None,
        })
        .collect();
    assert_eq!(writes, ["K:GEAR_UP", STICK_EVENTS[0], STICK_EVENTS[1]]);
    settle_250_knots(&fixture, &mut runtime, &simulator, 101.0);
    assert_eq!(fixture.telemetry_contents().lines().count(), 1);
    runtime.stop().unwrap();
}

#[test]
fn invalid_ground_state_fails_before_any_aircraft_commands() {
    for value in [-1.0, 0.5, 2.0, f64::NAN] {
        let (fixture, mut runtime, simulator) =
            flight_runtime("pressure_altitude = 10000.0\nlanding_gear = 'up'");
        observations(&simulator, SIM_ON_GROUND, [value]);
        runtime.pre_update().unwrap();
        simulator.borrow_mut().clear_operations();
        let error = runtime.pre_update().unwrap_err();
        assert!(matches!(
            error.downcast_ref::<InitialisationError>(),
            Some(InitialisationError::InvalidReadback {
                variable: SIM_ON_GROUND,
                ..
            }) | Some(InitialisationError::Readback(
                AdapterError::NonFiniteRead { .. }
            ))
        ));
        assert!(!writes_to(&simulator, PLANE_ALTITUDE));
        assert!(!writes_to(&simulator, "K:GEAR_UP"));
        assert_no_replay_writes(&simulator.borrow());
        assert_no_telemetry(&fixture);
    }
}

#[test]
fn both_motion_flags_and_all_gear_locks_gate_playback_and_commands_are_repeated() {
    let (fixture, mut runtime, simulator) = lever_runtime("flaps = 2\nlanding_gear = 'down'");
    observations(&simulator, MOVEMENT_VARIABLES[0], [0.0, 1.0, 0.0, 0.0, 0.0]);
    observations(&simulator, MOVEMENT_VARIABLES[1], [0.0, 0.0, 1.0, 0.0, 0.0]);
    for variable in GEAR_VARIABLES {
        observations(
            &simulator,
            variable,
            [
                packed(DOWN, 3),
                packed(DOWN, 3),
                packed(DOWN, 3),
                packed(DOWN | (1 << 16), 3),
                packed(DOWN, 3),
            ],
        );
    }
    runtime.pre_update().unwrap();
    for now in [100.5, 101.0, 101.5] {
        simulator.borrow_mut().time = duration(now);
        runtime.pre_update().unwrap();
        assert_no_telemetry(&fixture);
        assert!(!simulator.borrow().operations.iter().any(|op| matches!(op, Operation::Write { variable, .. } if variable == "K:AXIS_ELEVATOR_SET")));
    }
    simulator.borrow_mut().time = duration(102.0);
    runtime.pre_update().unwrap();
    for event in ["K:FLAPS_2", "K:GEAR_DOWN"] {
        assert_eq!(simulator.borrow().operations.iter().filter(|op| matches!(op, Operation::Write { variable, value: 0.0 } if variable == event)).count(), 4);
    }
    assert_eq!(fixture.telemetry_contents().lines().count(), 1);
    simulator.borrow_mut().clear_operations();
    runtime.pre_update().unwrap();
    runtime.stop().unwrap();
    assert_eq!(fixture.telemetry_contents().lines().count(), 2);
}

#[test]
fn missing_lever_interfaces_prevent_all_setup_writes() {
    for variable in MOVEMENT_VARIABLES.into_iter().chain(GEAR_VARIABLES) {
        let (fixture, mut runtime, simulator) =
            lever_runtime("flaps = 2\nlanding_gear = 'down'\nths = 1.0");
        simulator
            .borrow_mut()
            .queue_reads("L:A32NX_HYD_TRIM_WHEEL_PERCENT", [0.0]);
        simulator.borrow_mut().reads.remove(variable);
        runtime.pre_update().unwrap();
        simulator.borrow_mut().clear_operations();
        let error = runtime.pre_update().unwrap_err();
        assert!(
            matches!(error.downcast_ref::<InitialisationError>(), Some(InitialisationError::MissingInterface { variable: actual }) if *actual == variable)
        );
        assert_no_replay_writes(&simulator.borrow());
        assert_no_telemetry(&fixture);
        assert!(
            matches!(simulator.borrow().operations.last(), Some(Operation::Write { variable, value: 0.0 }) if variable == ARMED_VARIABLE)
        );
    }
}

#[test]
fn lever_failures_clean_up_and_allow_a_subsequent_run() {
    for failure in [
        Failure::Write("K:FLAPS_2".to_owned()),
        Failure::Write("K:GEAR_DOWN".to_owned()),
        Failure::Read(MOVEMENT_VARIABLES[0].to_owned()),
        Failure::Read(MOVEMENT_VARIABLES[1].to_owned()),
        Failure::Read(GEAR_VARIABLES[0].to_owned()),
        Failure::Read(GEAR_VARIABLES[1].to_owned()),
    ] {
        let (fixture, mut runtime, simulator) = lever_runtime("flaps = 2\nlanding_gear = 'down'");
        runtime.pre_update().unwrap();
        simulator.borrow_mut().failures.push(failure);
        let error = runtime.pre_update().unwrap_err();
        assert!(error.downcast_ref::<InitialisationError>().is_some());
        assert_no_telemetry(&fixture);
        assert!(
            matches!(simulator.borrow().operations.last(), Some(Operation::Write { variable, value: 0.0 }) if variable == ARMED_VARIABLE)
        );
        simulator.borrow_mut().failures.clear();
        runtime.pre_update().unwrap(); // Arming is reset internally; a new edge starts another run.
        runtime.pre_update().unwrap();
        assert_eq!(fixture.telemetry_contents().lines().count(), 1);
        runtime.stop().unwrap();
    }
}

#[test]
fn invalid_motion_or_packed_gear_values_fail_instead_of_becoming_ready() {
    for (variable, value) in [
        (MOVEMENT_VARIABLES[0], 2.0),
        (MOVEMENT_VARIABLES[1], -1.0),
        (GEAR_VARIABLES[0], 0.5),
        (GEAR_VARIABLES[1], -1.0),
    ] {
        let (fixture, mut runtime, simulator) = lever_runtime("flaps = 2\nlanding_gear = 'down'");
        observations(&simulator, variable, [0.0, value]);
        runtime.pre_update().unwrap();
        let error = runtime.pre_update().unwrap_err();
        assert!(
            matches!(error.downcast_ref::<InitialisationError>(), Some(InitialisationError::InvalidReadback { variable: actual, .. }) if *actual == variable)
        );
        assert_no_telemetry(&fixture);
        runtime.stop().unwrap();
    }
}

#[test]
fn stalled_movement_times_out_before_more_commands_and_reports_targets() {
    let (fixture, mut runtime, simulator) = lever_runtime("flaps = 2\nlanding_gear = 'down'");
    observations(&simulator, MOVEMENT_VARIABLES[1], [1.0; 2]);
    observations(&simulator, GEAR_VARIABLES[0], [packed(DOWN, 0); 2]);
    runtime.pre_update().unwrap();
    runtime.pre_update().unwrap();
    simulator.borrow_mut().clear_operations();
    simulator.borrow_mut().time = duration(160.0);
    let error = runtime.pre_update().unwrap_err();
    assert!(matches!(
        error.downcast_ref::<InitialisationError>(),
        Some(InitialisationError::Timeout { targets, .. })
            if targets.flaps == Some(2) && targets.landing_gear == Some(LandingGear::Down)
    ));
    assert!(simulator.borrow().operations.iter().all(|operation|
        matches!(operation, Operation::Write { variable, value: 0.0 } if variable == ARMED_VARIABLE)));
    assert_no_replay_writes(&simulator.borrow());
    assert_no_telemetry(&fixture);
    runtime.stop().unwrap();
}

#[test]
fn invalid_physical_targets_fail_at_the_aircraft_boundary_before_any_command() {
    for setting in [
        "flaps = 5",
        "ths = 13.6",
        "ths = -4.1",
        "pitch = 90.1",
        "roll = -180.1",
    ] {
        let (fixture, mut runtime, simulator) = flight_runtime(setting);
        runtime.pre_update().unwrap();
        simulator.borrow_mut().clear_operations();
        let error = runtime.pre_update().unwrap_err();
        assert!(
            matches!(
                error.downcast_ref::<InitialisationError>(),
                Some(
                    InitialisationError::InvalidFlapsTarget { .. }
                        | InitialisationError::InvalidThsTarget { .. }
                        | InitialisationError::InvalidAttitudeTarget { .. }
                )
            ),
            "{setting}: {error:#}"
        );
        assert_eq!(
            write_operations(&simulator.borrow()),
            [Operation::Write {
                variable: ARMED_VARIABLE.into(),
                value: 0.
            }]
        );
        assert_no_telemetry(&fixture);
    }
}

#[test]
fn clock_reversal_during_setup_releases_controls_before_another_command() {
    let (fixture, mut runtime, simulator) = flight_runtime(FLIGHT_CONDITION_SETTINGS);
    runtime.pre_update().unwrap();
    simulator.borrow_mut().time = duration(101.);
    runtime.pre_update().unwrap();
    simulator.borrow_mut().clear_operations();
    simulator.borrow_mut().time = duration(100.75);
    let error = runtime.pre_update().unwrap_err();
    assert!(matches!(
        error.downcast_ref::<InitialisationError>(),
        Some(InitialisationError::ClockMovedBackwards { .. })
    ));
    assert_eq!(
        write_operations(&simulator.borrow()),
        [
            Operation::Write {
                variable: AIRCRAFT_READY.into(),
                value: 1.
            },
            Operation::Write {
                variable: ARMED_VARIABLE.into(),
                value: 0.
            },
        ]
    );
    assert_no_telemetry(&fixture);
}
