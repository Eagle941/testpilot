use super::*;

#[test]
fn pitch_setup_releases_only_after_attitude_readback_then_verifies_natural_pitch() {
    let (fixture, mut runtime, simulator) =
        flight_runtime("calibrated_airspeed = 133.0\npitch = 2.1");
    observations(&simulator, CALIBRATED_AIRSPEED, [133.0; 3]);
    observations(&simulator, VERTICAL_SPEED, [-656.0; 16]);
    runtime.pre_update().unwrap();
    runtime.pre_update().unwrap();
    assert_eq!(last_write(&simulator.borrow(), PITCH), -2.1);
    assert_eq!(last_write(&simulator.borrow(), PITCH_RATE), 0.0);
    assert_eq!(last_write(&simulator.borrow(), AIRCRAFT_READY), 0.0);
    assert_no_vertical_speed_io(&simulator);

    simulator.borrow_mut().time = duration(100.25);
    runtime.pre_update().unwrap();
    observations(&simulator, PITCH, [-2.1]);
    simulator.borrow_mut().time = duration(100.5);
    runtime.pre_update().unwrap();
    assert_eq!(last_write(&simulator.borrow(), AIRCRAFT_READY), 1.0);

    for (now, pitch, rate) in [
        (101.0, 1.0, 0.0),
        (102.0, 1.0, 0.0),
        (103.0, 2.1, 0.2),
        (104.0, 2.1, 0.2),
        (105.0, 2.1, 0.2),
        (106.0, 2.1, 0.2),
        (107.0, 2.1, 0.0),
        (108.0, 2.1, 0.0),
        (109.0, 2.1, 0.0),
        (110.0, 2.1, 0.0),
    ] {
        observations(&simulator, PITCH, [-pitch]);
        observations(&simulator, PITCH_RATE, [-rate]);
        observations(&simulator, CALIBRATED_AIRSPEED, [133.0]);
        simulator.borrow_mut().time = duration(now);
        simulator.borrow_mut().clear_operations();
        runtime.pre_update().unwrap();
        assert_no_vertical_speed_io(&simulator);
        for variable in [PITCH, PITCH_RATE, PLANE_ALTITUDE, TRUE_AIRSPEED] {
            assert!(!writes_to(&simulator, variable));
        }
        if now == 102.0 {
            assert!(last_write(&simulator.borrow(), STICK_EVENTS[0]) < 0.0);
        }
        if now < 110.0 {
            assert_no_telemetry(&fixture);
        }
    }
    assert_eq!(fixture.telemetry_contents().lines().count(), 1);
    runtime.stop().unwrap();
}

fn assert_no_vertical_speed_io(simulator: &SimulatorHandle) {
    assert!(
        !simulator
            .borrow()
            .operations
            .iter()
            .any(|operation| matches!(
                operation,
                Operation::Read { variable, .. }
                    | Operation::Write { variable, .. } if variable == VERTICAL_SPEED
            ))
    );
}

fn observe_pitch_approach(simulator: &SimulatorHandle, time: f64, height: f64) {
    observations(simulator, PLANE_ALT_ABOVE_GROUND, [height]);
    observations(simulator, PLANE_ALTITUDE, [height + 494.0]);
    simulator.borrow_mut().time = duration(time);
    simulator.borrow_mut().clear_operations();
}

fn pitch_approach_fixture(rate: f64) -> (Fixture, Runtime, SimulatorHandle) {
    let (fixture, mut runtime, simulator) = flight_runtime(
        "zfw = 50388.0\ngw = 58022.0\ngwcg = 37.4\nflaps = 4\nlanding_gear = 'down'\n\
         geometric_height = 505.0\ncalibrated_airspeed = 133.0\npitch = 0.2",
    );
    for (variable, target) in [
        ("L:A32NX_AIRFRAME_ZFW", 50388.0),
        ("L:A32NX_AIRFRAME_GW", 58022.0),
        ("L:A32NX_AIRFRAME_GW_CG_PERCENT_MAC", 37.4),
    ] {
        observations(&simulator, variable, [target; 24]);
    }
    for variable in MOVEMENT_VARIABLES {
        observations(&simulator, variable, [0.0; 24]);
    }
    for variable in GEAR_VARIABLES {
        observations(&simulator, variable, [packed(DOWN, 3); 24]);
    }
    let probe_altitude = 505.0 + 1800.0;
    observe_pitch_approach(&simulator, 100.0, probe_altitude);
    observations(&simulator, CALIBRATED_AIRSPEED, [133.0; 48]);
    observations(&simulator, PITCH, [-0.2; 24]);
    runtime.pre_update().unwrap();
    start_loading(&mut runtime, &simulator, 50388.0, 38.30);
    runtime.pre_update().unwrap();
    assert!(!writes_to(&simulator, PLANE_ALTITUDE));

    for now in [100.5, 100.75] {
        observe_pitch_approach(&simulator, now, probe_altitude);
        runtime.pre_update().unwrap();
        assert!(!writes_to(&simulator, AIRCRAFT_READY));
    }
    observe_pitch_approach(&simulator, 101.0, probe_altitude);
    runtime.pre_update().unwrap();
    assert_eq!(
        last_write(&simulator.borrow(), PLANE_ALTITUDE),
        probe_altitude + 494.0
    );
    assert_eq!(last_write(&simulator.borrow(), AIRCRAFT_READY), 1.0);

    for time in 102..=109 {
        let time = f64::from(time);
        observe_pitch_approach(&simulator, time, probe_altitude + rate * (time - 101.0));
        runtime.pre_update().unwrap();
        assert!(!writes_to(&simulator, PLANE_ALTITUDE));
        assert_no_vertical_speed_io(&simulator);
        assert_no_telemetry(&fixture);
    }
    observe_pitch_approach(&simulator, 110.0, probe_altitude + rate * 9.0);
    runtime.pre_update().unwrap();
    assert_eq!(last_write(&simulator.borrow(), AIRCRAFT_READY), 0.0);
    assert!(!writes_to(&simulator, PLANE_ALTITUDE));

    observe_pitch_approach(&simulator, 111.0, probe_altitude + rate * 9.0);
    runtime.pre_update().unwrap();
    assert!(writes_to(&simulator, PLANE_ALTITUDE));
    assert!(!writes_to(&simulator, TRUE_AIRSPEED));
    for event in THROTTLE_EVENTS {
        assert!(!writes_to(&simulator, event));
    }
    // Five seconds to verify stability plus a five-second margin.
    let seed = 505.0 - rate * 10.0;
    observe_pitch_approach(&simulator, 122.0, seed);
    runtime.pre_update().unwrap();
    assert_eq!(
        last_write(&simulator.borrow(), PLANE_ALTITUDE),
        seed + 494.0
    );
    assert_eq!(last_write(&simulator.borrow(), AIRCRAFT_READY), 1.0);
    assert_no_telemetry(&fixture);
    (fixture, runtime, simulator)
}

#[test]
fn timeout_immediately_after_second_pitch_release_cleans_up_and_allows_rearming() {
    let (fixture, mut runtime, simulator) = pitch_approach_fixture(-16.0);
    // No intervening natural-flight sample after the second release.
    observe_pitch_approach(&simulator, 280.0, 665.0);
    let error = runtime.pre_update().unwrap_err();
    assert!(matches!(error.downcast_ref::<InitialisationError>(),
        Some(InitialisationError::Timeout { details, .. }) if details.contains("sample_age=0.000 s")));
    assert_no_telemetry(&fixture);
    assert_eq!(last_write(&simulator.borrow(), DEVELOPER_STATE), 0.0);
    assert_eq!(last_write(&simulator.borrow(), ARMED_VARIABLE), 0.0);
    for event in STICK_EVENTS {
        assert_eq!(last_write(&simulator.borrow(), event), 0.0);
    }

    fs::write(&fixture.config_path, CONFIG).unwrap();
    observations(&simulator, ARMED_VARIABLE, [1.0]);
    runtime.pre_update().unwrap();
    runtime.pre_update().unwrap();
    assert_eq!(fixture.telemetry_contents().lines().count(), 1);
    runtime.stop().unwrap();
}

#[test]
fn unavailable_vertical_speed_stops_setup_before_any_aircraft_write() {
    for settings in [
        "vertical_speed = 100.0",
        "pressure_altitude = 10000.0",
        "geometric_height = 1000.0\nzfw = 60000.0\ngw = 65000.0\ngwcg = 25.0",
    ] {
        let (fixture, mut runtime, simulator) = flight_runtime(settings);
        observations(&simulator, PLANE_ALT_ABOVE_GROUND, [1000.0]);
        simulator
            .borrow_mut()
            .failures
            .push(Failure::Read(VERTICAL_SPEED.to_owned()));
        runtime.pre_update().unwrap();
        simulator.borrow_mut().clear_operations();
        let error = runtime.pre_update().unwrap_err();
        assert!(matches!(error.downcast_ref::<InitialisationError>(),
            Some(InitialisationError::Readback(AdapterError::ReadFailed { variable })) if variable == VERTICAL_SPEED));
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
fn measured_pitch_approach_crosses_the_target_after_stabilising() {
    for rate in [-16.0_f64, 10.0] {
        let (fixture, mut runtime, simulator) = pitch_approach_fixture(rate);
        for time in 123..=130 {
            let time = f64::from(time);
            observe_pitch_approach(&simulator, time, 505.0 + rate * (time - 132.0));
            runtime.pre_update().unwrap();
            assert!(!writes_to(&simulator, PLANE_ALTITUDE));
            assert_no_vertical_speed_io(&simulator);
            assert_no_telemetry(&fixture);
        }
        observe_pitch_approach(&simulator, 133.5, 505.0 + rate * 1.5);
        runtime.pre_update().unwrap();
        assert_eq!(fixture.telemetry_contents().lines().count(), 1);
        runtime.stop().unwrap();
    }
}

#[test]
fn pitch_descent_reports_a_missed_altitude_if_stability_is_late() {
    let (fixture, mut runtime, simulator) = pitch_approach_fixture(-16.0);
    for (now, height) in [(123.0, 520.0), (124.0, 494.0)] {
        observe_pitch_approach(&simulator, now, height);
        runtime.pre_update().unwrap();
        assert_no_telemetry(&fixture);
    }

    observe_pitch_approach(&simulator, 125.0, 480.0);
    let error = runtime.pre_update().unwrap_err();
    assert!(matches!(
        error.downcast_ref::<InitialisationError>(),
        Some(InitialisationError::MissedPitchPlaybackAltitude {
            field: "geometric_height",
            target: 505.0,
            current: 480.0,
            pitch: 0.2,
        })
    ));
    assert_eq!(last_write(&simulator.borrow(), ARMED_VARIABLE), 0.0);
    assert_no_telemetry(&fixture);
}

#[test]
fn pitch_setup_aborts_on_ground_contact_before_issuing_more_thrust() {
    let (fixture, mut runtime, simulator) =
        flight_runtime("pitch = 0.2\ncalibrated_airspeed = 133.0");
    observations(&simulator, PITCH, [-0.2; 4]);
    observations(&simulator, CALIBRATED_AIRSPEED, [133.0; 4]);
    runtime.pre_update().unwrap();
    complete_speed_dwell(&mut runtime, &simulator);
    simulator.borrow_mut().time = duration(101.0);
    runtime.pre_update().unwrap();
    assert!(writes_to(&simulator, STICK_EVENTS[0]));

    observations(&simulator, SIM_ON_GROUND, [1.0]);
    simulator.borrow_mut().time = duration(102.0);
    simulator.borrow_mut().clear_operations();
    let error = runtime.pre_update().unwrap_err();
    assert!(matches!(
        error.downcast_ref::<InitialisationError>(),
        Some(InitialisationError::GroundContactDuringPitchSetup)
    ));
    for event in THROTTLE_EVENTS {
        assert!(!writes_to(&simulator, event));
    }
    for event in STICK_EVENTS {
        assert_eq!(last_write(&simulator.borrow(), event), 0.0);
    }
    assert_eq!(last_write(&simulator.borrow(), ARMED_VARIABLE), 0.0);
    assert_no_telemetry(&fixture);
}

#[test]
fn pitch_timeout_reports_the_unsettled_attitude_without_a_vertical_speed_check() {
    let (fixture, mut runtime, simulator) = flight_runtime("pitch = -2.0");
    observations(&simulator, PITCH, [2.0]);
    runtime.pre_update().unwrap();
    runtime.pre_update().unwrap();
    assert_eq!(last_write(&simulator.borrow(), PITCH), 2.0);
    assert_eq!(last_write(&simulator.borrow(), AIRCRAFT_READY), 1.0);
    for now in [101.0, 102.0] {
        observations(&simulator, PITCH, [0.0]);
        simulator.borrow_mut().time = duration(now);
        runtime.pre_update().unwrap();
    }
    observations(&simulator, PITCH, [1.0]);
    simulator.borrow_mut().time = duration(160.0);
    let error = runtime.pre_update().unwrap_err();
    assert!(matches!(
        error.downcast_ref::<InitialisationError>(),
        Some(InitialisationError::Timeout { pending, details, .. })
            if pending == &["pitch"]
                && details.contains("pitch: target=-2.0000 deg, current=-1.0000 deg")
                && !details.contains("vertical_speed")
    ));
    assert_no_vertical_speed_io(&simulator);
    assert_eq!(last_write(&simulator.borrow(), STICK_EVENTS[0]), 0.0);
    assert_eq!(last_write(&simulator.borrow(), ARMED_VARIABLE), 0.0);
    assert_no_telemetry(&fixture);
}

#[test]
fn level_climb_and_descent_settle_naturally_and_start_playback_at_requested_altitude() {
    assert_playback_at_requested_altitude("pressure_altitude", 500.0);
    assert_playback_at_requested_altitude("geometric_height", 1500.0);
}

fn assert_playback_at_requested_altitude(field: &str, plane_offset: f64) {
    for vertical_speed in [0.0, 1000.0, -1000.0] {
        let (fixture, mut runtime, simulator) = flight_runtime(&format!(
            "{field} = 10000.0\ncalibrated_airspeed = 250.0\nvertical_speed = {vertical_speed}\nths = 1.0"
        ));
        let seed = 10000.0 - vertical_speed;
        observations(
            &simulator,
            PRESSURE_ALTITUDE,
            [seed + plane_offset - 500.0; 3],
        );
        observations(&simulator, PLANE_ALTITUDE, [seed + plane_offset; 3]);
        observations(
            &simulator,
            PLANE_ALT_ABOVE_GROUND,
            [seed + plane_offset - 1500.0; 3],
        );
        observations(&simulator, CALIBRATED_AIRSPEED, [250.0; 3]);
        runtime.pre_update().unwrap();
        complete_speed_dwell(&mut runtime, &simulator);
        assert_eq!(
            last_write(&simulator.borrow(), PLANE_ALTITUDE),
            seed + plane_offset
        );
        if field == "geometric_height" {
            assert_no_pressure_altitude_io(&simulator);
        }
        let mut playback = false;
        for tick in 1..=130 {
            let elapsed = f64::from(tick) * 0.5;
            let height = seed + vertical_speed * elapsed / 60.0;
            observations(
                &simulator,
                PRESSURE_ALTITUDE,
                [height + plane_offset - 500.0],
            );
            observations(&simulator, PLANE_ALTITUDE, [height + plane_offset]);
            observations(
                &simulator,
                PLANE_ALT_ABOVE_GROUND,
                [height + plane_offset - 1500.0],
            );
            observations(&simulator, CALIBRATED_AIRSPEED, [250.0]);
            observations(&simulator, VERTICAL_SPEED, [vertical_speed]);
            // Natural pitch and trim differ from their repositioning seeds.
            observations(&simulator, "A:PLANE PITCH DEGREES", [-3.0]);
            observations(&simulator, TRIM_POSITION, [44.0]);
            simulator.borrow_mut().time = duration(100.5 + elapsed);
            simulator.borrow_mut().clear_operations();
            runtime.pre_update().unwrap();
            if field == "geometric_height" {
                assert_no_pressure_altitude_io(&simulator);
            }
            assert_eq!(simulator.borrow().operations.iter().filter(|operation|
                matches!(operation, Operation::Read { variable, .. } if variable == VERTICAL_SPEED)
            ).count(), 1);
            for variable in ATTITUDE_VARIABLES.into_iter().chain([
                PLANE_ALTITUDE,
                TRUE_AIRSPEED,
                "K:AXIS_ELEV_TRIM_SET",
            ]) {
                assert!(
                    !writes_to(&simulator, variable),
                    "{variable} forced during natural flight"
                );
            }
            if fixture.directory.read_dir().unwrap().any(|entry| {
                entry
                    .unwrap()
                    .file_name()
                    .to_string_lossy()
                    .starts_with("telemetry_")
            }) {
                assert!((height - 10000.0).abs() <= 10.0);
                assert!(elapsed >= 3.0);
                if vertical_speed != 0.0 {
                    assert!((119..=120).contains(&tick));
                }
                playback = true;
                break;
            }
        }
        assert!(playback);
        assert_eq!(fixture.telemetry_contents().lines().count(), 1);
        simulator.borrow_mut().clear_operations();
        runtime.pre_update().unwrap();
        runtime.stop().unwrap();
        assert!(!writes_to(&simulator, STICK_EVENTS[1]));
        assert!(!writes_to(&simulator, THROTTLE_EVENTS[0]));
        assert_eq!(fixture.telemetry_contents().lines().count(), 2);
    }
}

#[test]
fn geometric_height_ramps_from_readback_and_reports_its_own_timeout() {
    let (fixture, mut runtime, simulator) = flight_runtime("geometric_height = 10000.0");
    // The plane altitude already equals the target, over ground at 2,000 ft.
    observations(&simulator, PLANE_ALT_ABOVE_GROUND, [8000.0; 2]);
    observations(&simulator, PLANE_ALTITUDE, [10000.0; 2]);
    observations(&simulator, PRESSURE_ALTITUDE, [9500.0; 3]);
    runtime.pre_update().unwrap();
    runtime.pre_update().unwrap();
    assert_eq!(last_write(&simulator.borrow(), PLANE_ALTITUDE), 10000.0);

    simulator.borrow_mut().time = duration(101.0);
    runtime.pre_update().unwrap();
    assert_eq!(last_write(&simulator.borrow(), PLANE_ALTITUDE), 10500.0);
    assert!(!writes_to(&simulator, PLANE_ALT_ABOVE_GROUND));
    assert!(
        simulator
            .borrow()
            .write_units
            .iter()
            .any(|(variable, unit)| {
                variable == PLANE_ALTITUDE && unit.as_deref() == Some("feet")
            })
    );
    assert_no_telemetry(&fixture);

    observations(&simulator, PLANE_ALT_ABOVE_GROUND, [8500.0]);
    simulator.borrow_mut().time = duration(166.0);
    let error = runtime.pre_update().unwrap_err();
    assert!(matches!(
        error.downcast_ref::<InitialisationError>(),
        Some(InitialisationError::Timeout { timeout, pending, details, .. })
            if *timeout == duration(66.0)
                && pending == &["geometric_height", "vertical_speed"]
                && details.contains("geometric_height: target=10000.0000 feet, current=8500.0000 feet")
    ));
    assert_no_pressure_altitude_io(&simulator);
    assert_eq!(last_write(&simulator.borrow(), ARMED_VARIABLE), 0.0);
    assert_no_telemetry(&fixture);
}

#[test]
fn sidestick_feedback_converges_with_a_simple_host_plant_and_no_pilot_input() {
    // This exercises feedback, signs and the handoff; it does not model A32NX dynamics.
    for target in [0.0, 1000.0, -1000.0] {
        let (fixture, mut runtime, simulator) =
            flight_runtime(&format!("vertical_speed = {target}"));
        runtime.pre_update().unwrap();
        runtime.pre_update().unwrap();
        let mut speed = target + 1200.0;
        let mut stick = 0.0;
        let mut playback = false;
        for tick in 1..300 {
            let elapsed = f64::from(tick) * 0.2;
            speed += stick * 1000.0 * 0.2;
            observations(&simulator, VERTICAL_SPEED, [speed]);
            observations(&simulator, "A:ROTATION VELOCITY BODY X", [-stick * 5.0]);
            let trim = 2.0 + 1.0 - (-elapsed / 4.0).exp();
            observations(&simulator, TRIM_POSITION, [(trim + 4.0) * 100.0 / 17.5]);
            simulator.borrow_mut().time = duration(100.0 + elapsed);
            simulator.borrow_mut().clear_operations();
            runtime.pre_update().unwrap();
            stick = -last_write(&simulator.borrow(), STICK_EVENTS[0]) / 16384.0;
            assert!(stick.abs() <= 0.2001);
            assert!(
                write_operations(&simulator.borrow())
                    .iter()
                    .all(|op| matches!(op,
                Operation::Write { variable, .. } if STICK_EVENTS.contains(&variable.as_str())))
            );
            if fixture.directory.read_dir().unwrap().any(|entry| {
                entry
                    .unwrap()
                    .file_name()
                    .to_string_lossy()
                    .starts_with("telemetry_")
            }) {
                assert!((speed - target).abs() <= 50.0);
                assert_eq!(stick, 0.0);
                playback = true;
                break;
            }
        }
        assert!(
            playback,
            "vertical speed {target} did not settle automatically"
        );
        runtime.stop().unwrap();
    }
}

#[test]
fn flight_setup_reaches_playback_without_law_or_ground_interfaces() {
    let (fixture, mut runtime, simulator) = flight_runtime("vertical_speed = 1000.0");
    for variable in [
        "L:A32NX_FCDC_1_DISCRETE_WORD_1",
        "L:A32NX_FCDC_2_DISCRETE_WORD_1",
        SIM_ON_GROUND,
    ] {
        simulator.borrow_mut().reads.remove(variable);
    }
    runtime.pre_update().unwrap();
    runtime.pre_update().unwrap();
    for now in [100.0, 100.5] {
        simulator.borrow_mut().time = duration(now);
        runtime.pre_update().unwrap();
    }
    assert!(last_write(&simulator.borrow(), STICK_EVENTS[0]) < 0.0);
    assert_no_telemetry(&fixture);

    for now in [101.0, 103.999, 104.0] {
        observations(&simulator, VERTICAL_SPEED, [1000.0]);
        simulator.borrow_mut().time = duration(now);
        runtime.pre_update().unwrap();
        if now < 104.0 {
            assert_no_telemetry(&fixture);
        }
    }
    assert_eq!(fixture.telemetry_contents().lines().count(), 1);
    for event in STICK_EVENTS {
        assert_eq!(last_write(&simulator.borrow(), event), 0.0);
    }
    simulator.borrow_mut().time = duration(104.1);
    runtime.pre_update().unwrap();
    runtime.stop().unwrap();
    assert_eq!(fixture.telemetry_contents().lines().count(), 2);
    assert!(
        !simulator
            .borrow()
            .operations
            .iter()
            .any(|operation| matches!(
                operation,
                Operation::Read { variable, .. }
                    if variable == SIM_ON_GROUND || variable.starts_with("L:A32NX_FCDC_")
            ))
    );
}

#[test]
fn timeout_and_shutdown_neutralise_active_sidesticks_and_leave_no_setup_commands() {
    for timeout in [false, true] {
        let (fixture, mut runtime, simulator) =
            flight_runtime("vertical_speed = 1000.0\nths = 1.0");
        runtime.pre_update().unwrap();
        runtime.pre_update().unwrap();
        for now in [100.5, 101.0] {
            simulator.borrow_mut().time = duration(now);
            runtime.pre_update().unwrap();
        }
        assert!(last_write(&simulator.borrow(), STICK_EVENTS[0]) < 0.0);
        simulator.borrow_mut().clear_operations();
        if timeout {
            simulator.borrow_mut().time = duration(160.0);
            let error = runtime.pre_update().unwrap_err();
            assert!(matches!(error.downcast_ref::<InitialisationError>(),
                Some(InitialisationError::Timeout { pending, details, .. })
                if pending == &["vertical_speed"]
                    && details.contains("difference(target-current)=+1000.0000 ft/min")
                    && !details.contains("\n  pitch")
                    && !details.contains("\n  ths")));
        } else {
            runtime.stop().unwrap();
        }
        for event in STICK_EVENTS {
            assert_eq!(last_write(&simulator.borrow(), event), 0.0);
        }
        assert_eq!(last_write(&simulator.borrow(), ARMED_VARIABLE), 0.0);
        assert!(write_operations(&simulator.borrow()).iter().all(|op| matches!(op,
            Operation::Write { variable, value }
                if *value == 0.0 && (STICK_EVENTS.contains(&variable.as_str()) || variable == ARMED_VARIABLE))));
        assert_no_telemetry(&fixture);
        simulator.borrow_mut().clear_operations();
        runtime.stop().unwrap();
        for event in STICK_EVENTS {
            assert!(!writes_to(&simulator, event));
        }
    }
}

#[test]
fn partial_sidestick_failure_releases_both_channels_and_retries_failed_release_in_idle() {
    for failed in STICK_EVENTS {
        let (_fixture, mut runtime, simulator) = flight_runtime("vertical_speed = 1000.0");
        runtime.pre_update().unwrap();
        runtime.pre_update().unwrap();
        simulator.borrow_mut().time = duration(100.5);
        simulator
            .borrow_mut()
            .failures
            .push(Failure::Write(failed.to_owned()));
        simulator.borrow_mut().clear_operations();
        let error = runtime.pre_update().unwrap_err();
        assert!(matches!(
            error.downcast_ref::<InitialisationError>(),
            Some(InitialisationError::Submit(_))
        ));
        for event in STICK_EVENTS {
            assert_eq!(last_write(&simulator.borrow(), event), 0.0);
        }
        assert_eq!(last_write(&simulator.borrow(), ARMED_VARIABLE), 0.0);
        simulator.borrow_mut().failures.clear();
        observations(&simulator, ARMED_VARIABLE, [0.0]);
        simulator.borrow_mut().clear_operations();
        runtime.pre_update().unwrap();
        assert_eq!(last_write(&simulator.borrow(), failed), 0.0);
        assert_eq!(write_operations(&simulator.borrow()).len(), 1);
        simulator.borrow_mut().clear_operations();
        runtime.stop().unwrap();
        assert!(
            write_operations(&simulator.borrow())
                .iter()
                .all(|op| matches!(op,
            Operation::Write { variable, .. } if variable == ARMED_VARIABLE))
        );
    }
}

#[test]
fn missing_the_playback_altitude_while_unsettled_fails_and_releases_sidesticks() {
    for (field, variable) in [
        ("pressure_altitude", PRESSURE_ALTITUDE),
        ("geometric_height", PLANE_ALT_ABOVE_GROUND),
    ] {
        let (fixture, mut runtime, simulator) =
            flight_runtime(&format!("{field} = 10000.0\nvertical_speed = 1000.0"));
        observations(&simulator, variable, [9000.0]);
        runtime.pre_update().unwrap();
        runtime.pre_update().unwrap();
        observations(&simulator, variable, [10050.0]);
        observations(&simulator, VERTICAL_SPEED, [500.0]);
        simulator.borrow_mut().time = duration(101.0);
        let error = runtime.pre_update().unwrap_err();
        assert!(matches!(
            error.downcast_ref::<InitialisationError>(),
            Some(InitialisationError::MissedPlaybackAltitude { field: actual, .. })
                if *actual == field
        ));
        if field == "geometric_height" {
            assert_no_pressure_altitude_io(&simulator);
        }
        for event in STICK_EVENTS {
            assert_eq!(last_write(&simulator.borrow(), event), 0.0);
        }
        assert_no_telemetry(&fixture);
    }
}

#[test]
fn altitude_setup_accesses_only_its_group_and_stops_writing_during_playback() {
    let (fixture, mut runtime, simulator) = flight_runtime("pressure_altitude = 10000.0");
    runtime.pre_update().unwrap();
    simulator.borrow_mut().clear_operations();
    runtime.pre_update().unwrap();
    assert_no_telemetry(&fixture);
    assert!(writes_to(&simulator, PLANE_ALTITUDE));
    assert!(
        simulator
            .borrow()
            .write_units
            .iter()
            .any(|(variable, unit)| variable == PLANE_ALTITUDE && unit.as_deref() == Some("feet"))
    );
    for event in THROTTLE_EVENTS {
        assert!(!writes_to(&simulator, event));
    }
    settle_250_knots(&fixture, &mut runtime, &simulator, 101.0);
    simulator.borrow_mut().clear_operations();
    runtime.pre_update().unwrap();
    runtime.stop().unwrap();
    assert!(simulator.borrow().operations.iter().all(|op| matches!(op,
        Operation::Write { variable, .. } if variable == STICK_EVENTS[0] || variable == ARMED_VARIABLE)));
    assert_eq!(fixture.telemetry_contents().lines().count(), 2);
}

#[test]
fn configured_roll_overrides_bank_defaults_with_a_zero_pitch_seed() {
    for (settings, native_roll) in [
        ("roll = -12.0", 12.0),
        ("roll = 15.0", -15.0),
        ("roll = 0.0", 0.0),
    ] {
        let (fixture, mut runtime, simulator) =
            flight_runtime(&format!("pressure_altitude = 10000.0\n{settings}"));
        observations(&simulator, PRESSURE_ALTITUDE, [10000.0; 2]);
        runtime.pre_update().unwrap();
        runtime.pre_update().unwrap();
        assert_eq!(
            last_write(&simulator.borrow(), "A:PLANE PITCH DEGREES"),
            0.0
        );
        assert_eq!(
            last_write(&simulator.borrow(), "A:PLANE BANK DEGREES"),
            native_roll
        );
        assert_no_telemetry(&fixture);
        observations(&simulator, "A:PLANE PITCH DEGREES", [0.0]);
        observations(&simulator, "A:PLANE BANK DEGREES", [native_roll]);
        simulator.borrow_mut().time = duration(100.25);
        runtime.pre_update().unwrap();
        settle_250_knots(&fixture, &mut runtime, &simulator, 100.75);
        assert_eq!(fixture.telemetry_contents().lines().count(), 1);
        simulator.borrow_mut().clear_operations();
        runtime.pre_update().unwrap();
        runtime.stop().unwrap();
        assert!(simulator.borrow().operations.iter().all(|operation| matches!(operation,
            Operation::Write { variable, .. } if variable == "K:AXIS_ELEVATOR_SET" || variable == ARMED_VARIABLE)));
    }
}

#[test]
fn bank_only_setup_commands_bank_and_roll_rate_without_pitch_io() {
    let (fixture, mut runtime, simulator) = flight_runtime("roll = -15.0");
    observations(&simulator, PITCH, [f64::NAN]);
    observations(&simulator, PITCH_RATE, [f64::NAN]);
    runtime.pre_update().unwrap();
    simulator.borrow_mut().clear_operations();
    runtime.pre_update().unwrap();
    assert_eq!(last_write(&simulator.borrow(), BANK), 15.0);
    assert_eq!(last_write(&simulator.borrow(), ROLL_RATE), 0.0);
    assert!(
        simulator
            .borrow()
            .operations
            .iter()
            .all(|operation| match operation {
                Operation::Write { variable, .. } if variable == AIRCRAFT_READY => true,
                Operation::Read { variable, .. } | Operation::Write { variable, .. } =>
                    variable == BANK || variable == ROLL_RATE,
                _ => false,
            })
    );
    assert_no_telemetry(&fixture);
    observations(&simulator, BANK, [15.0]);
    simulator.borrow_mut().time = duration(100.25);
    runtime.pre_update().unwrap();
    assert_eq!(fixture.telemetry_contents().lines().count(), 1);
    runtime.stop().unwrap();
}

#[test]
fn timeout_reports_fresh_signed_deviations_and_preserves_timeout_on_diagnostic_failure() {
    for fail_altitude in [false, true] {
        let (fixture, mut runtime, simulator) =
            flight_runtime("pressure_altitude = 31089.0\ncalibrated_airspeed = 287.0\nroll = 0.77");
        observations(&simulator, "A:PLANE BANK DEGREES", [-0.77]);
        runtime.pre_update().unwrap();
        runtime.pre_update().unwrap();
        // These are different from the previous frame and must be sampled before cleanup.
        observations(&simulator, PRESSURE_ALTITUDE, [31050.0]);
        observations(&simulator, CALIBRATED_AIRSPEED, [283.0]);
        observations(&simulator, "A:PLANE PITCH DEGREES", [-2.7]);
        observations(&simulator, "A:PLANE BANK DEGREES", [-0.77]);
        observations(&simulator, "A:ROTATION VELOCITY BODY X", [0.25]);
        observations(&simulator, "A:ROTATION VELOCITY BODY Z", [0.0]);
        if fail_altitude {
            simulator
                .borrow_mut()
                .failures
                .push(Failure::Read(PRESSURE_ALTITUDE.to_owned()));
        }
        simulator.borrow_mut().time = duration(1000.0);
        simulator.borrow_mut().clear_operations();
        let error = runtime.pre_update().unwrap_err();
        assert!(matches!(error.downcast_ref::<InitialisationError>(),
            Some(InitialisationError::Timeout { pending, .. })
            if pending == &["pressure_altitude", "calibrated_airspeed", "vertical_speed"]));
        let message = error.to_string();
        if fail_altitude {
            assert!(message.contains("pressure_altitude: readback unavailable:"));
        } else {
            assert!(message.contains("pressure_altitude: target=31089.0000 feet, current=31050.0000 feet, difference(target-current)=+39.0000 feet, tolerance=+/-10.0000 feet"));
        }
        assert!(message.contains("calibrated_airspeed: target=287.0000 knots, current=283.0000 knots, difference(target-current)=+4.0000 knots, tolerance=+/-1.0000 knots"));
        assert!(message.contains("pitch: target=0.0000 deg, current=2.7000 deg, difference(target-current)=-2.7000 deg, tolerance=+/-0.5000 deg"));
        assert!(message.contains("pitch_rate: target=0.0000 deg/s, current=-0.2500 deg/s, difference(target-current)=+0.2500 deg/s, tolerance=+/-0.1000 deg/s"));
        assert!(!message.contains("\n  roll"));
        assert!(!message.contains("zfw:"));
        assert_eq!(
            write_operations(&simulator.borrow()),
            [
                Operation::Write {
                    variable: AIRCRAFT_READY.to_owned(),
                    value: 1.0
                },
                Operation::Write {
                    variable: ARMED_VARIABLE.to_owned(),
                    value: 0.0
                },
            ]
        );
        assert_no_telemetry(&fixture);
        runtime.stop().unwrap();
    }
}

#[test]
fn bank_only_timeout_reports_unsettled_roll_and_stops_commands() {
    let (fixture, mut runtime, simulator) = flight_runtime("roll = 15.0");
    runtime.pre_update().unwrap();
    runtime.pre_update().unwrap();
    simulator.borrow_mut().time = duration(160.0);
    simulator.borrow_mut().clear_operations();
    let error = runtime.pre_update().unwrap_err();
    assert!(matches!(error.downcast_ref::<InitialisationError>(),
        Some(InitialisationError::Timeout { pending, .. }) if pending == &["roll"]));
    assert_eq!(
        write_operations(&simulator.borrow()),
        [Operation::Write {
            variable: ARMED_VARIABLE.to_owned(),
            value: 0.0
        }]
    );
    assert_no_telemetry(&fixture);
    runtime.stop().unwrap();
}

#[test]
fn ramp_travel_extends_the_runtime_deadline_and_timeout_stops_all_commands() {
    let (fixture, mut runtime, simulator) = flight_runtime(
        "pressure_altitude = 1000.0\ncalibrated_airspeed = 287.0\nlanding_gear = 'up'",
    );
    observations(&simulator, PRESSURE_ALTITUDE, [0.0; 2]);
    observations(&simulator, PLANE_ALTITUDE, [0.0; 2]);
    observations(&simulator, CALIBRATED_AIRSPEED, [0.0; 4]);
    runtime.pre_update().unwrap();
    runtime.pre_update().unwrap();
    simulator.borrow_mut().time = duration(170.0); // Travel extends the 60-second allowance.
    runtime.pre_update().unwrap();
    assert_no_telemetry(&fixture);
    // 60 s settling + max(4 s eased altitude, 287 kt / 5 kt/s).
    simulator.borrow_mut().time = duration(217.4);
    simulator.borrow_mut().clear_operations();
    let error = runtime.pre_update().unwrap_err();
    assert!(matches!(
        error.downcast_ref::<InitialisationError>(),
        Some(InitialisationError::Timeout { timeout, pending, .. })
            if *timeout == duration(117.4)
                && pending == &["landing_gear", "pressure_altitude", "calibrated_airspeed", "vertical_speed"]
    ));
    assert_eq!(
        write_operations(&simulator.borrow()),
        [
            Operation::Write {
                variable: AIRCRAFT_READY.to_owned(),
                value: 1.0
            },
            Operation::Write {
                variable: ARMED_VARIABLE.to_owned(),
                value: 0.0
            },
        ]
    );
    assert_no_telemetry(&fixture);
    runtime.stop().unwrap();
}

#[test]
fn pressure_altitude_feedback_converges_with_weather_offsets_and_scale_changes() {
    for (offset, scale) in [
        (0.0, 1.0),
        (500.0, 1.0),
        (-500.0, 1.0),
        (500.0, 0.85),
        (-500.0, 1.15),
    ] {
        let (fixture, mut runtime, simulator) = flight_runtime("pressure_altitude = 10000.0");
        runtime.pre_update().unwrap();
        let mut geometric = 1000.0;
        let mut ready = false;
        for step in 1..=400 {
            let pressure = (geometric - offset) * scale;
            observations(&simulator, PRESSURE_ALTITUDE, [pressure]);
            observations(&simulator, PLANE_ALTITUDE, [geometric]);
            simulator.borrow_mut().time = duration(100.0 + f64::from(step));
            simulator.borrow_mut().clear_operations();
            runtime.pre_update().unwrap();
            geometric = last_write(&simulator.borrow(), PLANE_ALTITUDE);
            if (pressure - 10000.0).abs() <= 10.0 {
                ready = true;
                break;
            }
            assert_no_telemetry(&fixture);
        }
        assert!(ready, "did not converge for offset {offset}, scale {scale}");
        let now = simulator.borrow().time.as_secs_f64() + 0.5;
        settle_250_knots(&fixture, &mut runtime, &simulator, now);
        assert_eq!(fixture.telemetry_contents().lines().count(), 1);
        runtime.stop().unwrap();
    }
}

#[test]
fn immediate_command_echo_cannot_satisfy_airspeed_readiness() {
    let (fixture, mut runtime, simulator) = flight_runtime("calibrated_airspeed = 250.0");
    observations(&simulator, CALIBRATED_AIRSPEED, [250.0]);
    runtime.pre_update().unwrap();
    runtime.pre_update().unwrap();
    assert_no_telemetry(&fixture);
    assert!((last_write(&simulator.borrow(), TRUE_AIRSPEED) - 250.0).abs() < 1e-9);
    assert_eq!(last_write(&simulator.borrow(), AIRCRAFT_READY), 0.0);
    observations(&simulator, CALIBRATED_AIRSPEED, [250.0]);
    simulator.borrow_mut().time = duration(100.25);
    runtime.pre_update().unwrap();
    assert_no_telemetry(&fixture);
    assert_eq!(last_write(&simulator.borrow(), AIRCRAFT_READY), 0.0);
    settle_250_knots(&fixture, &mut runtime, &simulator, 100.75);
    assert_eq!(fixture.telemetry_contents().lines().count(), 1);
    runtime.stop().unwrap();
}

#[test]
fn all_groups_must_be_ready_together_and_flight_observations_precede_every_setup_write() {
    let (fixture, mut runtime, simulator) =
        flight_runtime(&format!("{FLIGHT_CONDITION_SETTINGS}\nflaps = 2"));
    observations(&simulator, PRESSURE_ALTITUDE, [10000.0; 4]);
    observations(
        &simulator,
        CALIBRATED_AIRSPEED,
        [250.0, 248.0, 250.0, 250.0],
    );
    observations(&simulator, MOVEMENT_VARIABLES[0], [0.0, 1.0, 0.0, 0.0, 0.0]);
    runtime.pre_update().unwrap();
    for now in [100.25, 100.75, 101.0, 101.25] {
        simulator.borrow_mut().time = duration(now);
        simulator.borrow_mut().clear_operations();
        runtime.pre_update().unwrap();
        let operations = simulator.borrow().operations.clone();
        let first_write = operations
            .iter()
            .position(|op| matches!(op, Operation::Write { .. }))
            .unwrap();
        let observations = operations.iter().enumerate().filter(|(_, op)| matches!(op, Operation::Read { variable, .. } if variable.starts_with("A:"))).map(|(index, _)| index).collect::<Vec<_>>();
        assert!(observations.len() >= 8);
        assert!(observations.iter().all(|index| *index < first_write));
        for event in [PLANE_ALTITUDE, TRUE_AIRSPEED, "K:FLAPS_2"] {
            assert_eq!(
                operations
                    .iter()
                    .filter(
                        |op| matches!(op, Operation::Write { variable, .. } if variable == event)
                    )
                    .count(),
                if (event == TRUE_AIRSPEED || event == PLANE_ALTITUDE) && now > 101.0 {
                    0
                } else {
                    1
                }
            );
        }
        assert_no_telemetry(&fixture);
    }
    settle_250_knots(&fixture, &mut runtime, &simulator, 101.5);
    assert_eq!(fixture.telemetry_contents().lines().count(), 1);
    runtime.stop().unwrap();
}

#[test]
fn malformed_observations_and_non_finite_corrections_fail_before_setup_writes() {
    for (variable, value) in [
        (PRESSURE_ALTITUDE, f64::NAN),
        (PLANE_ALTITUDE, f64::INFINITY),
        ("A:PLANE PITCH DEGREES", f64::NAN),
        ("A:PLANE BANK DEGREES", f64::INFINITY),
        ("A:ROTATION VELOCITY BODY X", f64::NEG_INFINITY),
        ("A:ROTATION VELOCITY BODY Z", f64::NAN),
        (CALIBRATED_AIRSPEED, f64::NEG_INFINITY),
        (CALIBRATED_AIRSPEED, f64::NAN),
        (TRUE_AIRSPEED, f64::NAN),
        (AIRSPEED_MACH, f64::INFINITY),
        ("A:AMBIENT PRESSURE", f64::NAN),
        ("A:AMBIENT TEMPERATURE", f64::NEG_INFINITY),
    ] {
        let (fixture, mut runtime, simulator) =
            flight_runtime(&format!("{FLIGHT_CONDITION_SETTINGS}\nflaps = 2"));
        observations(&simulator, variable, [value]);
        runtime.pre_update().unwrap();
        let error = runtime.pre_update().unwrap_err();
        assert!(matches!(
            error.downcast_ref::<InitialisationError>(),
            Some(InitialisationError::Readback(
                AdapterError::NonFiniteRead { .. }
            ))
        ));
        assert_no_replay_writes(&simulator.borrow());
        assert_no_telemetry(&fixture);
        runtime.stop().unwrap();
    }
    let (fixture, mut runtime, simulator) = flight_runtime("pressure_altitude = 10000.0");
    observations(&simulator, PRESSURE_ALTITUDE, [-f64::MAX]);
    observations(&simulator, PLANE_ALTITUDE, [f64::MAX]);
    runtime.pre_update().unwrap();
    assert!(matches!(
        runtime
            .pre_update()
            .unwrap_err()
            .downcast_ref::<InitialisationError>(),
        Some(InitialisationError::InvalidAltitudeCorrection { value, .. }) if !value.is_finite()
    ));
    assert_no_replay_writes(&simulator.borrow());
    assert_no_telemetry(&fixture);
    runtime.stop().unwrap();
}

#[test]
fn ignored_setters_timeout_before_new_writes_and_a_subsequent_run_uses_fresh_observations() {
    let (fixture, mut runtime, simulator) = flight_runtime(FLIGHT_CONDITION_SETTINGS);
    runtime.pre_update().unwrap();
    runtime.pre_update().unwrap();
    let budget = duration(60.0 + 8.0_f64.sqrt());
    let deadline = duration(100.0) + budget;
    simulator.borrow_mut().time = deadline - Duration::from_millis(1);
    runtime.pre_update().unwrap();
    assert_no_telemetry(&fixture);
    simulator.borrow_mut().clear_operations();
    simulator.borrow_mut().time = deadline;
    let error = runtime.pre_update().unwrap_err();
    assert!(
        matches!(error.downcast_ref::<InitialisationError>(), Some(InitialisationError::Timeout { targets, pending, timeout, .. })
            if targets.altitude == Some(Altitude::Pressure(10000.0)) && targets.calibrated_airspeed == Some(250.0)
                && *timeout == budget
                && pending == &["pressure_altitude", "calibrated_airspeed", "vertical_speed"])
    );
    assert_eq!(
        write_operations(&simulator.borrow()),
        [
            Operation::Write {
                variable: AIRCRAFT_READY.to_owned(),
                value: 1.0
            },
            Operation::Write {
                variable: ARMED_VARIABLE.to_owned(),
                value: 0.0
            },
        ]
    );
    observations(&simulator, ARMED_VARIABLE, [0.0; 3]);
    for now in [163.0, 164.0, 165.0] {
        simulator.borrow_mut().time = duration(now);
        simulator.borrow_mut().clear_operations();
        runtime.pre_update().unwrap();
        assert_eq!(
            simulator.borrow().operations,
            [Operation::Read {
                variable: ARMED_VARIABLE.to_owned(),
                unit: None,
            }]
        );
    }
    observations(&simulator, ARMED_VARIABLE, [0.0, 1.0]);
    observations(&simulator, PRESSURE_ALTITUDE, [10000.0]);
    observations(&simulator, CALIBRATED_AIRSPEED, [250.0]);
    runtime.pre_update().unwrap();
    runtime.pre_update().unwrap();
    assert_no_telemetry(&fixture);
    settle_250_knots(&fixture, &mut runtime, &simulator, 165.25);
    assert_eq!(fixture.telemetry_contents().lines().count(), 1);
    runtime.pre_update().unwrap();
    runtime.stop().unwrap();
    assert_eq!(fixture.telemetry_contents().lines().count(), 2);
}

#[test]
fn flight_condition_io_failures_reset_arming_and_allow_another_run() {
    for failure in [
        Failure::Read(PRESSURE_ALTITUDE.to_owned()),
        Failure::Read(PLANE_ALTITUDE.to_owned()),
        Failure::Read(CALIBRATED_AIRSPEED.to_owned()),
        Failure::Read(TRUE_AIRSPEED.to_owned()),
        Failure::Read(AIRSPEED_MACH.to_owned()),
        Failure::Read("A:AMBIENT PRESSURE".to_owned()),
        Failure::Read("A:AMBIENT TEMPERATURE".to_owned()),
        Failure::Read(VERTICAL_SPEED.to_owned()),
        Failure::Write(PLANE_ALTITUDE.to_owned()),
        Failure::Write(TRUE_AIRSPEED.to_owned()),
        Failure::Read("A:PLANE PITCH DEGREES".to_owned()),
        Failure::Read("A:PLANE BANK DEGREES".to_owned()),
        Failure::Read("A:ROTATION VELOCITY BODY X".to_owned()),
        Failure::Read("A:ROTATION VELOCITY BODY Z".to_owned()),
        Failure::Write("A:PLANE PITCH DEGREES".to_owned()),
        Failure::Write("A:PLANE BANK DEGREES".to_owned()),
        Failure::Write("A:ROTATION VELOCITY BODY X".to_owned()),
        Failure::Write("A:ROTATION VELOCITY BODY Z".to_owned()),
        Failure::Write(THROTTLE_EVENTS[0].to_owned()),
        Failure::Write(THROTTLE_EVENTS[1].to_owned()),
    ] {
        let (fixture, mut runtime, simulator) = flight_runtime(FLIGHT_CONDITION_SETTINGS);
        runtime.pre_update().unwrap();
        // Advance to a frame that refreshes the idle seed and commands the CAS ramp.
        simulator.borrow_mut().time = duration(100.25);
        runtime.pre_update().unwrap();
        simulator.borrow_mut().time = duration(100.75);
        runtime.pre_update().unwrap();
        simulator.borrow_mut().time = duration(101.25);
        simulator.borrow_mut().failures.push(failure);
        let error = runtime.pre_update().unwrap_err();
        assert!(matches!(
            error.downcast_ref::<InitialisationError>(),
            Some(InitialisationError::Submit(_) | InitialisationError::Readback(_))
        ));
        assert_eq!(
            simulator.borrow().operations.last(),
            Some(&Operation::Write {
                variable: ARMED_VARIABLE.to_owned(),
                value: 0.0
            })
        );
        assert_no_telemetry(&fixture);
        simulator.borrow_mut().failures.clear();
        observations(&simulator, ARMED_VARIABLE, [0.0, 1.0]);
        observations(&simulator, PRESSURE_ALTITUDE, [10000.0]);
        observations(&simulator, CALIBRATED_AIRSPEED, [250.0]);
        runtime.pre_update().unwrap();
        runtime.pre_update().unwrap();
        settle_250_knots(&fixture, &mut runtime, &simulator, 101.5);
        runtime.pre_update().unwrap();
        runtime.stop().unwrap();
        assert_eq!(fixture.telemetry_contents().lines().count(), 2);
    }
}

#[test]
fn unsupported_aircraft_skip_flight_condition_interfaces_and_shutdown_does_not_restore_them() {
    let (fixture, mut runtime, simulator) = flight_runtime(FLIGHT_CONDITION_SETTINGS);
    simulator.borrow_mut().string_reads = VecDeque::from([Ok("C172".to_owned())]);
    for variable in [PLANE_ALTITUDE, PRESSURE_ALTITUDE, CALIBRATED_AIRSPEED] {
        simulator.borrow_mut().reads.remove(variable);
    }
    runtime.pre_update().unwrap();
    simulator.borrow_mut().clear_operations();
    runtime.pre_update().unwrap();
    runtime.pre_update().unwrap();
    runtime.stop().unwrap();
    assert!(simulator.borrow().operations.iter().all(|op| matches!(op, Operation::Write { variable, .. } if variable == "K:AXIS_ELEVATOR_SET" || variable == ARMED_VARIABLE)));
    assert_eq!(fixture.telemetry_contents().lines().count(), 2);

    let (fixture, mut runtime, simulator) = flight_runtime(FLIGHT_CONDITION_SETTINGS);
    runtime.pre_update().unwrap();
    runtime.pre_update().unwrap();
    simulator.borrow_mut().clear_operations();
    runtime.stop().unwrap();
    runtime.stop().unwrap();
    assert!(
        simulator.borrow().operations.iter().all(
            |op| matches!(op, Operation::Write { variable, .. } if variable == ARMED_VARIABLE || variable == AIRCRAFT_READY)
        )
    );
    assert_eq!(last_write(&simulator.borrow(), AIRCRAFT_READY), 1.0);
    assert_no_telemetry(&fixture);
}
