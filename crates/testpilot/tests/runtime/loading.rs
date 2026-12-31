use super::*;

const REPORTED_LOAD: &str =
    "zfw = 52814.0\ngw = 55347.0\ngwcg = 40.0\nflaps = 1\nlanding_gear = 'down'";

#[test]
fn delayed_payload_and_a_changed_station_hold_both_starts_until_reconfirmed() {
    let (fixture, mut runtime, simulator) = lever_runtime(REPORTED_LOAD);
    runtime.pre_update().unwrap();
    runtime.pre_update().unwrap();
    let submitted = write_operations(&simulator.borrow());
    assert!(!writes_to(&simulator, "L:A32NX_FUEL_TOTAL_DESIRED"));
    assert!(!writes_to(&simulator, "L:A32NX_BOARDING_STARTED_BY_USR"));
    assert!(!writes_to(&simulator, "L:A32NX_REFUEL_STARTED_BY_USR"));

    // Actual mass already agrees. Neither it nor an echo of the station
    // writes is sufficient while the aircraft's desired ZFW is stale.
    for (variable, value) in [
        ("L:A32NX_AIRFRAME_ZFW", 52814.0),
        ("L:A32NX_AIRFRAME_GW", 55347.0),
        ("L:A32NX_AIRFRAME_GW_CG_PERCENT_MAC", 40.0),
    ] {
        observations(&simulator, variable, [value; 2]);
    }
    payload_observations(&mut simulator.borrow_mut(), 52814.0, 39.25);
    observations(
        &simulator,
        "L:A32NX_AIRFRAME_ZFW_DESIRED",
        [44498.0, 52814.0, 52814.0],
    );
    for now in [100.1, 101.25, 101.26] {
        if now == 101.26 {
            // A valid confirmation on the previous frame must not authorise a stale start.
            observations(&simulator, "L:A32NX_PAX_D_DESIRED", [0.0]);
        }
        simulator.borrow_mut().time = duration(now);
        runtime.pre_update().unwrap();
        assert_eq!(write_operations(&simulator.borrow()), submitted);
        assert_no_telemetry(&fixture);
    }

    payload_observations(&mut simulator.borrow_mut(), 52814.0, 39.25);
    simulator.borrow_mut().time = duration(120.0);
    runtime.pre_update().unwrap();
    assert_eq!(write_operations(&simulator.borrow()), submitted);
    simulator.borrow_mut().time = duration(120.1);
    runtime.pre_update().unwrap();
    let started = write_operations(&simulator.borrow());
    assert_eq!(started.len(), submitted.len() + 11);
    for flag in [
        "L:A32NX_BOARDING_STARTED_BY_USR",
        "L:A32NX_REFUEL_STARTED_BY_USR",
    ] {
        assert_eq!(last_write(&simulator.borrow(), flag), 1.0);
    }
    simulator.borrow_mut().time = duration(120.2);
    runtime.pre_update().unwrap();
    assert_eq!(write_operations(&simulator.borrow()), started);
    assert_no_telemetry(&fixture);
    simulator.borrow_mut().time = duration(120.3);
    runtime.pre_update().unwrap();
    assert!(writes_to(&simulator, "K:FLAPS_1"));
    assert!(writes_to(&simulator, "K:GEAR_DOWN"));
    assert_eq!(fixture.telemetry_contents().lines().count(), 1);
    runtime.stop().unwrap();
}

#[test]
fn missing_passenger_targets_time_out_without_boarding_or_refuelling() {
    let (fixture, mut runtime, simulator) = lever_runtime(REPORTED_LOAD);
    runtime.pre_update().unwrap();
    runtime.pre_update().unwrap();
    payload_observations(&mut simulator.borrow_mut(), 44498.0, 40.05);
    for cabin in ["A", "B", "C", "D"] {
        observations(&simulator, &format!("L:A32NX_PAX_{cabin}_DESIRED"), [0.0]);
    }
    observations(&simulator, "L:A32NX_AIRFRAME_ZFW", [42500.0]);
    simulator.borrow_mut().time = duration(159.99);
    runtime.pre_update().unwrap();
    simulator.borrow_mut().time = duration(160.0);
    let error = runtime.pre_update().unwrap_err();
    let Some(InitialisationError::Timeout {
        details, pending, ..
    }) = error.downcast_ref()
    else {
        panic!("{error}");
    };
    assert_eq!(pending, &["zfw", "gw", "gwcg", "flaps", "landing_gear"]);
    assert!(details.contains("Waiting for payload confirmation"));
    assert!(details.contains("A32NX_AIRFRAME_ZFW_DESIRED: expected=52814, observed=44498"));
    assert!(
        details
            .contains("A32NX_AIRFRAME_ZFW_CG_PERCENT_MAC_DESIRED: expected=39.25, observed=40.05")
    );
    assert!(details.contains("A32NX_PAX_D_DESIRED: expected=268435455, observed=0"));
    assert!(!details.contains("CARGO_"));
    assert!(!writes_to(&simulator, "L:A32NX_FUEL_TOTAL_DESIRED"));
    assert!(!writes_to(&simulator, "L:A32NX_BOARDING_STARTED_BY_USR"));
    assert!(!writes_to(&simulator, "L:A32NX_REFUEL_STARTED_BY_USR"));
    assert!(!writes_to(&simulator, "K:FLAPS_1"));
    assert!(!writes_to(&simulator, "K:GEAR_DOWN"));
    assert_eq!(last_write(&simulator.borrow(), AIRCRAFT_READY), 1.0);
    assert_eq!(last_write(&simulator.borrow(), DEVELOPER_STATE), 0.0);
    assert_eq!(last_write(&simulator.borrow(), ARMED_VARIABLE), 0.0);
    assert_no_telemetry(&fixture);
}

#[test]
fn deadline_precedes_start_even_after_successful_payload_confirmation() {
    let (fixture, mut runtime, simulator) = lever_runtime(REPORTED_LOAD);
    runtime.pre_update().unwrap();
    runtime.pre_update().unwrap();
    payload_observations(&mut simulator.borrow_mut(), 52814.0, 39.25);
    simulator.borrow_mut().time = duration(159.99);
    runtime.pre_update().unwrap();
    simulator.borrow_mut().time = duration(160.0);
    let error = runtime.pre_update().unwrap_err();
    assert!(
        error
            .to_string()
            .contains("Payload confirmed on the previous update")
    );
    assert!(!writes_to(&simulator, "L:A32NX_FUEL_TOTAL_DESIRED"));
    assert!(!writes_to(&simulator, "L:A32NX_BOARDING_STARTED_BY_USR"));
    assert!(!writes_to(&simulator, "L:A32NX_REFUEL_STARTED_BY_USR"));
    assert_no_telemetry(&fixture);
}

#[test]
fn confirmation_read_failure_and_start_write_failure_both_release_inhibits() {
    for failure in [
        Failure::Read("L:A32NX_AIRFRAME_ZFW_CG_PERCENT_MAC_DESIRED".to_owned()),
        Failure::Write("L:A32NX_FUEL_TOTAL_DESIRED".to_owned()),
    ] {
        let (fixture, mut runtime, simulator) = lever_runtime(REPORTED_LOAD);
        runtime.pre_update().unwrap();
        runtime.pre_update().unwrap();
        payload_observations(&mut simulator.borrow_mut(), 52814.0, 39.25);
        if matches!(failure, Failure::Write(_)) {
            runtime.pre_update().unwrap();
        }
        simulator.borrow_mut().failures.push(failure);
        let error = runtime.pre_update().unwrap_err();
        assert!(matches!(
            error.downcast_ref::<InitialisationError>(),
            Some(InitialisationError::Readback(_) | InitialisationError::Submit(_))
        ));
        assert!(!writes_to(&simulator, "L:A32NX_BOARDING_STARTED_BY_USR"));
        assert!(!writes_to(&simulator, "L:A32NX_REFUEL_STARTED_BY_USR"));
        assert_eq!(last_write(&simulator.borrow(), AIRCRAFT_READY), 1.0);
        assert_eq!(last_write(&simulator.borrow(), DEVELOPER_STATE), 0.0);
        assert_eq!(last_write(&simulator.borrow(), ARMED_VARIABLE), 0.0);
        assert_no_telemetry(&fixture);
    }
}

#[test]
fn loading_finishes_before_any_reposition_commands_and_ramps_start_from_fresh_observations() {
    let (fixture, mut runtime, simulator) = flight_runtime(&format!(
        "{FLIGHT_CONDITION_SETTINGS}\nzfw = 60000.0\ngw = 65000.0\ngwcg = 25.0\nths = 1.0\nflaps = 2\nlanding_gear = 'up'\nroll = 15.0"
    ));
    observations(&simulator, "L:A32NX_HYD_TRIM_WHEEL_PERCENT", [0.0; 4]);
    runtime.pre_update().unwrap();
    start_loading(&mut runtime, &simulator, 60000.0, 23.94);
    for (now, zfw, gw, gwcg) in [
        (100.1, 59000.0, 65000.0, 25.0),
        (110.0, 60000.0, 64800.0, 25.0),
        (120.0, 60000.0, 65000.0, 26.0),
        (130.0, 60000.0, 65000.0, 25.0),
    ] {
        for (variable, value) in [
            ("L:A32NX_AIRFRAME_ZFW", zfw),
            ("L:A32NX_AIRFRAME_GW", gw),
            ("L:A32NX_AIRFRAME_GW_CG_PERCENT_MAC", gwcg),
        ] {
            observations(&simulator, variable, [value]);
        }
        observations(&simulator, PRESSURE_ALTITUDE, [9000.0]);
        observations(&simulator, PLANE_ALTITUDE, [9500.0]);
        observations(&simulator, CALIBRATED_AIRSPEED, [190.0; 2]);
        simulator.borrow_mut().time = duration(now);
        simulator.borrow_mut().clear_operations();
        runtime.pre_update().unwrap();
        assert!(
            write_operations(&simulator.borrow()).is_empty(),
            "unexpected command while loading at {now}"
        );
        assert_no_telemetry(&fixture);
    }
    for now in [135.0, 135.5] {
        for (variable, value) in [
            ("L:A32NX_AIRFRAME_ZFW", 60000.0),
            ("L:A32NX_AIRFRAME_GW", 65000.0),
            ("L:A32NX_AIRFRAME_GW_CG_PERCENT_MAC", 25.0),
        ] {
            observations(&simulator, variable, [value]);
        }
        observations(&simulator, PRESSURE_ALTITUDE, [9200.0]);
        observations(&simulator, PLANE_ALTITUDE, [9700.0]);
        observations(&simulator, CALIBRATED_AIRSPEED, [210.0; 2]);
        simulator.borrow_mut().time = duration(now);
        simulator.borrow_mut().clear_operations();
        runtime.pre_update().unwrap();
        assert!(!writes_to(&simulator, "L:A32NX_BOARDING_STARTED_BY_USR"));
        assert!(!writes_to(&simulator, "L:A32NX_REFUEL_STARTED_BY_USR"));
        assert!(!writes_to(&simulator, "L:A32NX_FUEL_TOTAL_DESIRED"));
        let expected = if now == 135.0 {
            9700.0
        } else {
            10500.0 - 62.5 * (12.8_f64.sqrt() - 0.5).powi(2)
        };
        assert!((last_write(&simulator.borrow(), PLANE_ALTITUDE) - expected).abs() < 1e-8);
        assert_eq!(
            last_write(&simulator.borrow(), "A:PLANE PITCH DEGREES"),
            0.0
        );
        assert_eq!(
            last_write(&simulator.borrow(), "A:PLANE BANK DEGREES"),
            -15.0
        );
        for event in ["K:AXIS_ELEV_TRIM_SET", "K:FLAPS_2", "K:GEAR_UP"] {
            assert!(writes_to(&simulator, event));
        }
        if now == 135.0 {
            assert!((last_write(&simulator.borrow(), TRUE_AIRSPEED) - 210.0).abs() < 1e-9);
            assert_eq!(
                last_write(&simulator.borrow(), THROTTLE_EVENTS[0]),
                IDLE_AXIS
            );
        }
        assert_no_telemetry(&fixture);
    }
    runtime.stop().unwrap();
    assert_eq!(last_write(&simulator.borrow(), AIRCRAFT_READY), 1.0);
}

#[test]
fn loading_without_reposition_enters_playback_when_the_actual_masses_are_ready() {
    let (fixture, mut runtime, simulator) =
        flight_runtime("zfw = 60000.0\ngw = 65000.0\ngwcg = 25.0");
    for variable in [
        PRESSURE_ALTITUDE,
        PLANE_ALTITUDE,
        CALIBRATED_AIRSPEED,
        VERTICAL_SPEED,
    ]
    .into_iter()
    .chain(ATTITUDE_VARIABLES)
    {
        simulator.borrow_mut().reads.remove(variable);
    }
    observations(&simulator, "L:A32NX_AIRFRAME_ZFW", [59700.0, 60000.0]);
    observations(&simulator, "L:A32NX_AIRFRAME_GW", [65000.0; 2]);
    observations(&simulator, "L:A32NX_AIRFRAME_GW_CG_PERCENT_MAC", [25.0; 2]);
    runtime.pre_update().unwrap();
    simulator.borrow_mut().clear_operations();
    start_loading(&mut runtime, &simulator, 60000.0, 23.94);
    runtime.pre_update().unwrap();
    assert_no_telemetry(&fixture);
    assert_eq!(last_write(&simulator.borrow(), AIRCRAFT_READY), 0.0);
    simulator.borrow_mut().time = duration(100.5);
    simulator.borrow_mut().clear_operations();
    runtime.pre_update().unwrap();
    assert_eq!(fixture.telemetry_contents().lines().count(), 1);
    assert_eq!(last_write(&simulator.borrow(), AIRCRAFT_READY), 1.0);
    assert_eq!(last_write(&simulator.borrow(), DEVELOPER_STATE), 0.0);
    assert_eq!(
        simulator
            .borrow()
            .operations
            .iter()
            .filter(|op| matches!(op, Operation::Write { .. }))
            .count(),
        2
    );
    assert!(simulator.borrow().operations.iter().all(|op| match op {
        Operation::Read { variable, .. } | Operation::Write { variable, .. } =>
            variable.starts_with("L:"),
        _ => false,
    }));
    simulator.borrow_mut().clear_operations();
    runtime.pre_update().unwrap();
    assert!(writes_to(&simulator, "K:AXIS_ELEVATOR_SET"));
    runtime.stop().unwrap();
    assert_eq!(fixture.telemetry_contents().lines().count(), 2);
}

#[test]
fn loading_timeout_restores_ready_and_reports_the_unstarted_reposition_targets() {
    let (fixture, mut runtime, simulator) = flight_runtime(
        "zfw = 60000.0\ngw = 65000.0\ngwcg = 25.0\npressure_altitude = 30000.0\ncalibrated_airspeed = 250.0",
    );
    for (variable, value) in [
        ("L:A32NX_AIRFRAME_ZFW", 59000.0),
        ("L:A32NX_AIRFRAME_GW", 65000.0),
        ("L:A32NX_AIRFRAME_GW_CG_PERCENT_MAC", 25.0),
        (PRESSURE_ALTITUDE, 0.0),
        (PLANE_ALTITUDE, 0.0),
        (CALIBRATED_AIRSPEED, 0.0),
    ] {
        observations(&simulator, variable, [value; 2]);
    }
    runtime.pre_update().unwrap();
    start_loading(&mut runtime, &simulator, 60000.0, 23.94);
    for now in [100.1, 170.0] {
        simulator.borrow_mut().time = duration(now);
        simulator.borrow_mut().clear_operations();
        runtime.pre_update().unwrap();
        assert!(!writes_to(&simulator, "L:A32NX_BOARDING_STARTED_BY_USR"));
        assert!(!writes_to(&simulator, PLANE_ALTITUDE));
        assert!(!writes_to(&simulator, TRUE_AIRSPEED));
        assert_no_telemetry(&fixture);
    }
    simulator.borrow_mut().time = duration(222.0);
    simulator.borrow_mut().clear_operations();
    let error = runtime.pre_update().unwrap_err();
    assert!(
        error
            .to_string()
            .contains("Waiting for actual mass and balance")
    );
    assert!(matches!(error.downcast_ref::<InitialisationError>(),
        Some(InitialisationError::Timeout { timeout, pending, .. })
        if *timeout == duration(122.0) && pending == &["zfw", "pressure_altitude", "calibrated_airspeed"]));
    assert_eq!(
        write_operations(&simulator.borrow()),
        [
            Operation::Write {
                variable: AIRCRAFT_READY.to_owned(),
                value: 1.0
            },
            Operation::Write {
                variable: DEVELOPER_STATE.to_owned(),
                value: 0.0
            },
            Operation::Write {
                variable: ARMED_VARIABLE.to_owned(),
                value: 0.0
            },
        ]
    );
    simulator.borrow_mut().clear_operations();
    runtime.stop().unwrap();
    assert!(!writes_to(&simulator, AIRCRAFT_READY));
    assert_no_telemetry(&fixture);
}

#[test]
fn fuel_burn_is_inhibited_once_through_stabilisation_and_restored_before_playback() {
    for previous in [0.0, 1.0, 2.0] {
        let (fixture, mut runtime, simulator) =
            flight_runtime("zfw = 60000.0\ngw = 65000.0\ngwcg = 25.0\ncalibrated_airspeed = 250.0");
        observations(&simulator, DEVELOPER_STATE, [previous]);
        runtime.pre_update().unwrap();
        let mut state = previous;
        let mut state_writes = Vec::new();
        let mut stabilising = false;
        let mut entered_playback = false;
        for tick in 0..=50 {
            observations(
                &simulator,
                "L:A32NX_AIRFRAME_ZFW",
                [if tick == 0 { 59700.0 } else { 60000.0 }],
            );
            observations(&simulator, "L:A32NX_AIRFRAME_GW", [65000.0]);
            observations(&simulator, "L:A32NX_AIRFRAME_GW_CG_PERCENT_MAC", [25.0]);
            observations(
                &simulator,
                CALIBRATED_AIRSPEED,
                [(240.0 + f64::from(tick) * 2.5).min(250.0)],
            );
            simulator.borrow_mut().time = duration(100.0 + f64::from(tick) * 0.5);
            simulator.borrow_mut().clear_operations();
            runtime.pre_update().unwrap();
            if tick == 0 {
                payload_observations(&mut simulator.borrow_mut(), 60000.0, 23.94);
            }
            let ops = &simulator.borrow().operations;
            if tick == 0 {
                let freeze = ops
                    .iter()
                    .position(|op| {
                        matches!(op,
                    Operation::Write { variable, value: 2.0 } if variable == DEVELOPER_STATE)
                    })
                    .unwrap();
                let loading = ops
                    .iter()
                    .position(|op| {
                        matches!(op,
                    Operation::Write { variable, .. } if variable == "L:A32NX_PAX_A_DESIRED")
                    })
                    .unwrap();
                assert!(freeze < loading);
            }
            for op in ops {
                if let Operation::Write { variable, value } = op {
                    if variable == DEVELOPER_STATE {
                        state = *value;
                        state_writes.push(*value);
                    }
                    if variable == AIRCRAFT_READY && *value == 1.0 {
                        stabilising = true;
                    }
                }
            }
            if fixture.directory.read_dir().unwrap().any(|entry| {
                entry
                    .unwrap()
                    .file_name()
                    .to_string_lossy()
                    .starts_with("telemetry_")
            }) {
                entered_playback = true;
                break;
            }
            assert_eq!(state, 2.0);
            assert_eq!(state_writes, [2.0]);
        }
        assert!(stabilising && entered_playback);
        assert_eq!(state, previous);
        assert_eq!(state_writes, [2.0, previous]);
        assert_eq!(fixture.telemetry_contents().lines().count(), 1);
        simulator.borrow_mut().clear_operations();
        runtime.pre_update().unwrap();
        runtime.stop().unwrap();
        assert!(!writes_to(&simulator, DEVELOPER_STATE));
    }
}

#[test]
fn setup_failure_timeout_and_shutdown_restore_fuel_burn() {
    for exit in ["setup", "timeout", "shutdown"] {
        let (fixture, mut runtime, simulator) =
            flight_runtime("zfw = 60000.0\ngw = 65000.0\ngwcg = 25.0");
        observations(&simulator, DEVELOPER_STATE, [1.0]);
        observations(&simulator, "L:A32NX_AIRFRAME_ZFW", [59000.0]);
        observations(&simulator, "L:A32NX_AIRFRAME_GW", [65000.0]);
        observations(&simulator, "L:A32NX_AIRFRAME_GW_CG_PERCENT_MAC", [25.0]);
        runtime.pre_update().unwrap();
        if exit == "setup" {
            simulator
                .borrow_mut()
                .failures
                .push(Failure::Write("L:A32NX_PAX_A_DESIRED".to_owned()));
            assert!(runtime.pre_update().is_err());
        } else {
            runtime.pre_update().unwrap();
            assert_eq!(last_write(&simulator.borrow(), DEVELOPER_STATE), 2.0);
            if exit == "timeout" {
                simulator.borrow_mut().time = duration(160.0);
                assert!(matches!(
                    runtime
                        .pre_update()
                        .unwrap_err()
                        .downcast_ref::<InitialisationError>(),
                    Some(InitialisationError::Timeout { .. })
                ));
            } else {
                runtime.stop().unwrap();
            }
        }
        assert_eq!(last_write(&simulator.borrow(), DEVELOPER_STATE), 1.0);
        assert_eq!(last_write(&simulator.borrow(), AIRCRAFT_READY), 1.0);
        assert_no_telemetry(&fixture);
        simulator.borrow_mut().clear_operations();
        runtime.stop().unwrap();
        assert!(!writes_to(&simulator, DEVELOPER_STATE));
        assert!(!writes_to(&simulator, AIRCRAFT_READY));
    }
}

#[test]
fn failed_fuel_or_ready_release_attempts_both_and_retries_only_the_failed_write() {
    for failed in [DEVELOPER_STATE, AIRCRAFT_READY] {
        let (_fixture, mut runtime, simulator) =
            flight_runtime("zfw = 60000.0\ngw = 65000.0\ngwcg = 25.0");
        observations(&simulator, "L:A32NX_AIRFRAME_ZFW", [59000.0]);
        observations(&simulator, "L:A32NX_AIRFRAME_GW", [65000.0]);
        observations(&simulator, "L:A32NX_AIRFRAME_GW_CG_PERCENT_MAC", [25.0]);
        runtime.pre_update().unwrap();
        runtime.pre_update().unwrap();
        simulator
            .borrow_mut()
            .failures
            .push(Failure::Write(failed.to_owned()));
        simulator.borrow_mut().clear_operations();
        assert!(
            matches!(runtime.stop().unwrap_err().downcast_ref::<AdapterError>(), Some(AdapterError::WriteFailed {variable,..}) if variable==failed)
        );
        assert!(writes_to(&simulator, AIRCRAFT_READY));
        assert!(writes_to(&simulator, DEVELOPER_STATE));
        simulator.borrow_mut().clear_operations();
        assert!(runtime.pre_update().is_err());
        assert_eq!(simulator.borrow().operations.len(), 1);
        assert!(writes_to(&simulator, failed));
        simulator.borrow_mut().failures.clear();
        observations(&simulator, ARMED_VARIABLE, [0.0]);
        simulator.borrow_mut().clear_operations();
        runtime.pre_update().unwrap();
        assert!(writes_to(&simulator, failed));
        assert!(!writes_to(
            &simulator,
            if failed == DEVELOPER_STATE {
                AIRCRAFT_READY
            } else {
                DEVELOPER_STATE
            }
        ));
        simulator.borrow_mut().clear_operations();
        runtime.stop().unwrap();
        assert!(!writes_to(&simulator, DEVELOPER_STATE));
        assert!(!writes_to(&simulator, AIRCRAFT_READY));
    }
}

#[test]
fn unavailable_fuel_inhibit_state_fails_before_setup_writes() {
    for unavailable in ["missing", "read", "nonfinite"] {
        let (_fixture, mut runtime, simulator) =
            flight_runtime("zfw = 60000.0\ngw = 65000.0\ngwcg = 25.0");
        match unavailable {
            "missing" => {
                simulator.borrow_mut().reads.remove(DEVELOPER_STATE);
            }
            "read" => {
                simulator
                    .borrow_mut()
                    .failures
                    .push(Failure::Read(DEVELOPER_STATE.to_owned()));
            }
            _ => observations(&simulator, DEVELOPER_STATE, [f64::NAN]),
        }
        runtime.pre_update().unwrap();
        simulator.borrow_mut().clear_operations();
        let error = runtime.pre_update().unwrap_err();
        assert!(matches!(
            error.downcast_ref::<InitialisationError>(),
            Some(InitialisationError::MissingInterface {
                variable: DEVELOPER_STATE
            }) | Some(InitialisationError::Readback(
                AdapterError::ReadFailed { .. } | AdapterError::NonFiniteRead { .. }
            ))
        ));
        assert!(simulator.borrow().operations.iter().all(
            |op| !matches!(op, Operation::Write { variable, .. } if variable != ARMED_VARIABLE)
        ));
    }
}
