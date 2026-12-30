use super::*;
use testpilot_core::Aircraft;

#[test]
fn negative_ias_before_and_after_loading_delays_gear_but_allows_acceleration() {
    let (fixture, mut runtime, simulator) = flight_runtime(
        "zfw = 49106.0\ngw = 61754.0\ngwcg = 28.9\nflaps = 3\nlanding_gear = 'up'\n\
         pressure_altitude = 16050.0\ncalibrated_airspeed = 142.0\nroll = 0.9",
    );
    observations(&simulator, "L:A32NX_AIRFRAME_ZFW", [49106.0; 4]);
    observations(&simulator, "L:A32NX_AIRFRAME_GW", [61754.0; 4]);
    observations(&simulator, "L:A32NX_AIRFRAME_GW_CG_PERCENT_MAC", [28.9; 4]);
    observations(&simulator, SIM_ON_GROUND, [1.0, 1.0, 0.0, 0.0]);
    observations(
        &simulator,
        CALIBRATED_AIRSPEED,
        [-31.31658172607422, -30.0, -0.1, 1.25],
    );
    runtime.pre_update().unwrap(); // Arm.
    start_loading(&mut runtime, &simulator, 49106.0, 29.59);
    runtime.pre_update().unwrap(); // Confirm actual masses.
    assert!(!writes_to(&simulator, TRUE_AIRSPEED));
    for (now, demand, retract) in [
        (100.25, 0.0, false),
        (100.50, 1.25, false),
        (100.75, 2.5, true),
    ] {
        simulator.borrow_mut().time = duration(now);
        simulator.borrow_mut().clear_operations();
        runtime.pre_update().unwrap();
        assert!((last_write(&simulator.borrow(), TRUE_AIRSPEED) - demand).abs() < 1e-9);
        assert_eq!(writes_to(&simulator, "K:GEAR_UP"), retract);
        assert_no_telemetry(&fixture);
    }
    runtime.stop().unwrap();
}

#[test]
fn finished_cas_ramp_tracks_changing_atmosphere_until_altitude_release() {
    let (fixture, mut runtime, simulator) =
        flight_runtime("pressure_altitude = 16050.0\ncalibrated_airspeed = 142.0");
    runtime.pre_update().unwrap();
    let mut altitude = 500.0;
    let mut released_at = None;
    for tick in 0..=80 {
        let now = 100.0 + 0.5 * f64::from(tick);
        // Change the atmosphere after the speed ramp has already finished.
        if tick >= 60 {
            observations(&simulator, "A:AMBIENT PRESSURE", [547.957275]);
            observations(&simulator, "A:AMBIENT TEMPERATURE", [-15.819855]);
            observations(&simulator, AIRSPEED_MACH, [0.290911]);
            observations(&simulator, TRUE_AIRSPEED, [181.799118]);
        }
        let indicated = if tick == 0 {
            36.0
        } else if released_at.is_some() {
            142.0
        } else {
            103.19
        };
        observations(&simulator, CALIBRATED_AIRSPEED, [indicated]);
        observations(&simulator, PRESSURE_ALTITUDE, [altitude]);
        observations(&simulator, PLANE_ALTITUDE, [altitude]);
        simulator.borrow_mut().time = duration(now);
        simulator.borrow_mut().clear_operations();
        runtime.pre_update().unwrap();
        assert!(!writes_to(&simulator, CALIBRATED_AIRSPEED));
        if let Some(release) = released_at {
            assert!(!writes_to(&simulator, TRUE_AIRSPEED));
            if now - release >= 4.5 {
                assert_eq!(fixture.telemetry_contents().lines().count(), 1);
                runtime.stop().unwrap();
                return;
            }
        } else {
            altitude = last_write(&simulator.borrow(), PLANE_ALTITUDE);
            let demand = last_write(&simulator.borrow(), TRUE_AIRSPEED);
            if tick >= 60 {
                assert!((demand - 181.60).abs() < 0.02);
            } else {
                assert!((demand - (36.0 + 2.5 * f64::from(tick)).min(142.0)).abs() < 1e-8);
            }
            if writes_to(&simulator, AIRCRAFT_READY)
                && last_write(&simulator.borrow(), AIRCRAFT_READY) == 1.0
            {
                assert!(tick >= 60);
                released_at = Some(now);
            }
        }
        assert_no_telemetry(&fixture);
    }
    panic!("speed and altitude did not settle");
}

#[test]
fn physical_speed_must_hold_after_terminal_command_despite_conflicting_ias() {
    let (fixture, mut runtime, simulator) = flight_runtime("calibrated_airspeed = 142.0");
    runtime.pre_update().unwrap();
    // First post-release FDR frames in MSFS 2024 and 2020, replayed here
    // as responses to the setter. Only the latter has the required airspeed.
    let slow = (137.9505, 127.255127, 0.203582);
    let correct = (103.188736, 181.799118, 0.290911);
    for (time, (ias, tas, mach)) in [
        (100.0, (137.0, 127.255127, 0.203582)),
        (101.0, correct), // First 142 kt command, pre-write reading cannot count.
        (101.0, correct),
        (101.25, correct),
        (101.49, slow), // Interrupt confirmation before it completes.
        (101.75, correct),
        (101.75, correct),
        (101.999, correct),
        (102.0, correct),
    ] {
        observations(&simulator, CALIBRATED_AIRSPEED, [ias]);
        observations(&simulator, TRUE_AIRSPEED, [tas]);
        observations(&simulator, AIRSPEED_MACH, [mach]);
        observations(&simulator, "A:AMBIENT PRESSURE", [547.968933]);
        observations(&simulator, "A:AMBIENT TEMPERATURE", [-15.8375]);
        simulator.borrow_mut().time = duration(time);
        simulator.borrow_mut().clear_operations();
        runtime.pre_update().unwrap();
        assert!(!writes_to(&simulator, CALIBRATED_AIRSPEED));
        assert!(!writes_to(&simulator, STICK_EVENTS[0]));
        if time == 100.0 || time == 102.0 {
            assert_eq!(
                last_write(&simulator.borrow(), AIRCRAFT_READY),
                if time == 100.0 { 0.0 } else { 1.0 }
            );
        } else {
            assert!(!writes_to(&simulator, AIRCRAFT_READY));
        }
        assert_no_telemetry(&fixture);
    }
    runtime.stop().unwrap();
}

#[test]
fn ignored_tas_setter_times_out_with_physical_discrepancy_and_allows_rearming() {
    let (fixture, mut runtime, simulator) = flight_runtime("calibrated_airspeed = 142.0");
    runtime.pre_update().unwrap();
    for time in [100.0, 100.1, 100.4, 159.99] {
        observations(&simulator, CALIBRATED_AIRSPEED, [142.0]);
        observations(&simulator, AIRSPEED_MACH, [0.203582]);
        observations(&simulator, TRUE_AIRSPEED, [127.255127]);
        observations(&simulator, "A:AMBIENT PRESSURE", [547.968933]);
        observations(&simulator, "A:AMBIENT TEMPERATURE", [-15.8375]);
        simulator.borrow_mut().time = duration(time);
        runtime.pre_update().unwrap();
        assert_eq!(last_write(&simulator.borrow(), AIRCRAFT_READY), 0.0);
        assert!(!writes_to(&simulator, STICK_EVENTS[0]));
    }
    observations(&simulator, CALIBRATED_AIRSPEED, [142.0]);
    simulator.borrow_mut().time = duration(160.0);
    simulator.borrow_mut().clear_operations();
    let error = runtime.pre_update().unwrap_err();
    let message = error.to_string();
    assert!(message.contains("calculated_cas=99.26"), "{message}");
    assert!(
        message.contains("target_minus_calculated_cas=+42.73"),
        "{message}"
    );
    assert!(!writes_to(&simulator, TRUE_AIRSPEED));
    assert_eq!(last_write(&simulator.borrow(), AIRCRAFT_READY), 1.0);
    assert_eq!(last_write(&simulator.borrow(), ARMED_VARIABLE), 0.0);
    assert_no_telemetry(&fixture);

    observations(&simulator, ARMED_VARIABLE, [0.0, 1.0]);
    runtime.pre_update().unwrap();
    runtime.pre_update().unwrap();
    observations(&simulator, AIRSPEED_MACH, [0.290911; 16]);
    observations(&simulator, TRUE_AIRSPEED, [181.799118; 16]);
    observations(&simulator, "A:AMBIENT PRESSURE", [547.957275; 16]);
    observations(&simulator, "A:AMBIENT TEMPERATURE", [-15.819855; 16]);
    settle_250_knots(&fixture, &mut runtime, &simulator, 160.25);
    assert_eq!(fixture.telemetry_contents().lines().count(), 1);
    runtime.stop().unwrap();
}

#[test]
fn speed_setup_verifies_three_unforced_seconds_then_stops_for_playback() {
    let (fixture, mut runtime, simulator) = flight_runtime("calibrated_airspeed = 250.0");
    runtime.pre_update().unwrap();
    for tick in 0..=11 {
        observations(&simulator, CALIBRATED_AIRSPEED, [250.0]);
        simulator.borrow_mut().time = duration(100.0 + f64::from(tick) * 0.5);
        simulator.borrow_mut().clear_operations();
        runtime.pre_update().unwrap();
        assert_eq!(writes_to(&simulator, TRUE_AIRSPEED), tick <= 2);
        for event in THROTTLE_EVENTS {
            assert_eq!(
                writes_to(&simulator, event),
                matches!(tick, 0 | 2 | 5 | 7 | 9 | 11)
            );
        }
        if tick < 11 {
            assert_no_telemetry(&fixture);
        }
    }
    assert_eq!(fixture.telemetry_contents().lines().count(), 1);
    simulator.borrow_mut().clear_operations();
    runtime.pre_update().unwrap();
    for event in [TRUE_AIRSPEED, THROTTLE_EVENTS[0], THROTTLE_EVENTS[1]] {
        assert!(!writes_to(&simulator, event));
    }
    runtime.stop().unwrap();
}

#[test]
fn stable_airspeed_samples_allow_small_readback_steps_between_simulator_frames() {
    for frame_times_ms in [&[17_u64, 16, 17][..], &[13_u64, 29, 11, 23][..]] {
        let (fixture, mut runtime, simulator) =
            flight_runtime("pressure_altitude = 31089.0\ncalibrated_airspeed = 287.0\nroll = 0.77");
        observations(&simulator, PRESSURE_ALTITUDE, [31089.0; 3]);
        observations(&simulator, CALIBRATED_AIRSPEED, [287.0; 3]);
        runtime.pre_update().unwrap();
        complete_speed_dwell(&mut runtime, &simulator);
        let mut elapsed_ms = 0;
        let mut playback = false;
        for frame in 0..600 {
            elapsed_ms += frame_times_ms[frame % frame_times_ms.len()];
            let elapsed = elapsed_ms as f64 / 1000.0;
            // The complete drift samples remain within tolerance, even though
            // a small readback step over one short frame can exceed that rate.
            let noise = if frame % 2 == 0 { 0.004 } else { -0.004 };
            observations(
                &simulator,
                CALIBRATED_AIRSPEED,
                [287.354 - 0.0133 * elapsed + noise],
            );
            observations(&simulator, PRESSURE_ALTITUDE, [31082.4]);
            observations(&simulator, PLANE_ALTITUDE, [31582.4]);
            observations(&simulator, VERTICAL_SPEED, [-10.7]);
            observations(&simulator, "A:PLANE PITCH DEGREES", [-3.0]);
            observations(&simulator, "A:PLANE BANK DEGREES", [-0.794]);
            observations(
                &simulator,
                TRIM_POSITION,
                [(1.006 + 0.002 * elapsed + 4.0) * 100.0 / 17.5],
            );
            simulator.borrow_mut().time = duration(100.5) + Duration::from_millis(elapsed_ms);
            simulator.borrow_mut().clear_operations();
            runtime.pre_update().unwrap();
            assert!(!writes_to(&simulator, TRUE_AIRSPEED));
            for event in THROTTLE_EVENTS {
                if writes_to(&simulator, event) {
                    assert_eq!(last_write(&simulator.borrow(), event), IDLE_AXIS);
                }
            }
            if fixture.directory.read_dir().unwrap().any(|entry| {
                entry
                    .unwrap()
                    .file_name()
                    .to_string_lossy()
                    .starts_with("telemetry_")
            }) {
                assert!((4.5..6.0).contains(&elapsed));
                playback = true;
                break;
            }
        }
        assert!(
            playback,
            "frame cadence {frame_times_ms:?} kept resetting readiness"
        );
        runtime.stop().unwrap();
    }
}

#[test]
fn ready_signal_waits_for_both_ramps_and_speed_verification_starts_after_release() {
    for (initial_altitude, initial_speed, release_tick) in
        [(7500.0, 240.0, 14), (9900.0, 215.0, 16)]
    {
        let (fixture, mut runtime, simulator) = flight_runtime(FLIGHT_CONDITION_SETTINGS);
        runtime.pre_update().unwrap();
        for tick in 0..=release_tick + 9 {
            let elapsed = f64::from(tick) * 0.5;
            let altitude = (initial_altitude + 500.0 * elapsed).min(10000.0);
            let speed = (initial_speed + 5.0 * elapsed).min(250.0);
            observations(&simulator, PRESSURE_ALTITUDE, [altitude]);
            observations(&simulator, PLANE_ALTITUDE, [altitude + 500.0]);
            observations(&simulator, CALIBRATED_AIRSPEED, [speed]);
            simulator.borrow_mut().time = duration(100.0 + elapsed);
            simulator.borrow_mut().clear_operations();
            runtime.pre_update().unwrap();
            let ready_writes: Vec<_> = simulator
                .borrow()
                .operations
                .iter()
                .filter_map(|op| match op {
                    Operation::Write { variable, value } if variable == AIRCRAFT_READY => {
                        Some(*value)
                    }
                    _ => None,
                })
                .collect();
            assert_eq!(
                ready_writes,
                if tick == 0 {
                    vec![0.0]
                } else if tick == release_tick {
                    vec![1.0]
                } else {
                    vec![]
                }
            );
            if tick == 0 {
                assert_eq!(
                    simulator
                        .borrow()
                        .operations
                        .iter()
                        .find(|op| matches!(op, Operation::Write { .. })),
                    Some(&Operation::Write {
                        variable: AIRCRAFT_READY.to_owned(),
                        value: 0.0
                    })
                );
            }
            if tick == release_tick {
                assert_eq!(
                    simulator
                        .borrow()
                        .operations
                        .iter()
                        .rfind(|op| matches!(op, Operation::Write { .. })),
                    Some(&Operation::Write {
                        variable: AIRCRAFT_READY.to_owned(),
                        value: 1.0
                    })
                );
            }
            if tick < release_tick + 9 {
                assert_no_telemetry(&fixture);
            }
        }
        assert_eq!(fixture.telemetry_contents().lines().count(), 1);
        simulator.borrow_mut().clear_operations();
        runtime.pre_update().unwrap();
        runtime.stop().unwrap();
        assert!(!writes_to(&simulator, AIRCRAFT_READY));
    }
}

#[test]
fn setup_failure_and_shutdown_release_the_ready_signal_once() {
    for fail_setup in [false, true] {
        let (fixture, mut runtime, simulator) = flight_runtime(FLIGHT_CONDITION_SETTINGS);
        runtime.pre_update().unwrap();
        if fail_setup {
            simulator
                .borrow_mut()
                .failures
                .push(Failure::Write(PLANE_ALTITUDE.to_owned()));
            assert!(runtime.pre_update().is_err());
        } else {
            runtime.pre_update().unwrap();
            assert_eq!(last_write(&simulator.borrow(), AIRCRAFT_READY), 0.0);
            runtime.stop().unwrap();
        }
        assert_eq!(last_write(&simulator.borrow(), AIRCRAFT_READY), 1.0);
        assert_no_telemetry(&fixture);
        simulator.borrow_mut().clear_operations();
        runtime.stop().unwrap();
        assert!(!writes_to(&simulator, AIRCRAFT_READY));
    }
}

#[test]
fn failed_ready_writes_retain_errors_and_retry_before_accepting_another_arm() {
    for failure_point in ["start", "handoff", "timeout"] {
        let (fixture, mut runtime, simulator) = flight_runtime(FLIGHT_CONDITION_SETTINGS);
        runtime.pre_update().unwrap();
        if failure_point != "start" {
            runtime.pre_update().unwrap();
        }
        if failure_point == "handoff" {
            for now in [100.5, 101.0, 101.5, 102.0, 102.25] {
                simulator.borrow_mut().time = duration(now);
                runtime.pre_update().unwrap();
            }
        }
        if failure_point == "handoff" {
            observations(&simulator, PRESSURE_ALTITUDE, [10000.0]);
        }
        simulator
            .borrow_mut()
            .failures
            .push(Failure::Write(AIRCRAFT_READY.to_owned()));
        simulator
            .borrow_mut()
            .failures
            .push(Failure::Write(ARMED_VARIABLE.to_owned()));
        simulator.borrow_mut().time = duration(match failure_point {
            "start" => 100.0,
            "handoff" => 104.0,
            _ => 163.0,
        });
        simulator.borrow_mut().clear_operations();
        let primary = runtime.pre_update().unwrap_err();
        if failure_point == "start" {
            assert!(
                matches!(primary.downcast_ref::<InitialisationError>(), Some(InitialisationError::Submit(AdapterError::WriteFailed { variable, value: 0.0 })) if variable == AIRCRAFT_READY)
            );
        } else if failure_point == "handoff" {
            assert!(
                matches!(primary.downcast_ref::<InitialisationError>(), Some(InitialisationError::Submit(AdapterError::WriteFailed { variable, value: 1.0 })) if variable == AIRCRAFT_READY)
            );
        } else {
            assert!(matches!(
                primary.downcast_ref::<InitialisationError>(),
                Some(InitialisationError::Timeout { .. })
            ));
        }
        assert_eq!(last_write(&simulator.borrow(), AIRCRAFT_READY), 1.0);
        assert_eq!(last_write(&simulator.borrow(), ARMED_VARIABLE), 0.0);
        assert_no_telemetry(&fixture);
        observations(&simulator, ARMED_VARIABLE, [1.0]);
        simulator.borrow_mut().clear_operations();
        assert!(runtime.pre_update().is_err());
        assert_eq!(
            simulator.borrow().operations,
            [Operation::Write {
                variable: AIRCRAFT_READY.to_owned(),
                value: 1.0,
            }]
        );

        observations(&simulator, PRESSURE_ALTITUDE, [9500.0; 32]);
        simulator.borrow_mut().failures.clear();
        simulator
            .borrow_mut()
            .string_reads
            .push_back(Ok("A20N".to_owned()));
        simulator.borrow_mut().clear_operations();
        runtime.pre_update().unwrap();
        assert!(!writes_to(&simulator, ARMED_VARIABLE));
        // After release, the operator must clear the switch before rearming.
        observations(&simulator, ARMED_VARIABLE, [0.0, 1.0]);
        runtime.pre_update().unwrap();
        runtime.pre_update().unwrap();
        assert_eq!(last_write(&simulator.borrow(), AIRCRAFT_READY), 1.0);
        simulator.borrow_mut().clear_operations();
        runtime.pre_update().unwrap();
        assert_eq!(last_write(&simulator.borrow(), AIRCRAFT_READY), 0.0);
        runtime.stop().unwrap();
        assert_eq!(last_write(&simulator.borrow(), AIRCRAFT_READY), 1.0);
    }
}

#[test]
fn level_capture_recovers_from_sink_and_engine_lag_before_playback() {
    // Before tuning, the first case took 52.08 s and lost 184 ft and 8.55 kt.
    for (delay, lag, sensitivity) in [
        (2.5, 1.5, 0.00032),
        (1.5, 2.0, 0.00028),
        (2.0, 1.0, 0.00036),
    ] {
        let (elapsed, deviation) = simulate_level_capture(delay, lag, sensitivity);
        assert!(elapsed <= 30.0, "capture took {elapsed:.3} s");
        assert!(deviation <= 5.0, "IAS deviated by {deviation:.2} kt");
    }
}

#[test]
fn level_capture_still_settles_before_timeout_with_extreme_thrust_responses() {
    // Stress the damping well outside the response estimated from the log.
    for (delay, sensitivity) in [(2.5, 0.00018), (2.5, 0.00050), (3.0, 0.00050)] {
        let (elapsed, _) = simulate_level_capture(delay, 1.5, sensitivity);
        assert!(elapsed < 60.0);
    }
}

/// Approximate the 142 kt, 16,050 ft MSFS 2024 release with a delayed engine
/// response (seconds, seconds, kt/s per axis unit). Return time to playback
/// and peak IAS error after the setter transient. Requires in-sim validation.
fn simulate_level_capture(delay: f64, lag: f64, sensitivity: f64) -> (f64, f64) {
    let (fixture, mut runtime, simulator) =
        flight_runtime("pressure_altitude = 16050.0\ncalibrated_airspeed = 142.0\nroll = 0.9");
    observations(&simulator, PRESSURE_ALTITUDE, [16050.0; 3]);
    observations(&simulator, PLANE_ALTITUDE, [16050.0; 3]);
    observations(&simulator, CALIBRATED_AIRSPEED, [142.0; 3]);
    observations(&simulator, "A:AMBIENT PRESSURE", [547.982; 7]);
    observations(&simulator, "A:AMBIENT TEMPERATURE", [-15.837; 7]);
    observations(&simulator, AIRSPEED_MACH, [0.290506; 7]);
    observations(&simulator, TRUE_AIRSPEED, [181.59; 7]);
    runtime.pre_update().unwrap();
    complete_speed_dwell(&mut runtime, &simulator);

    let mut elapsed: f64 = 0.0;
    let mut altitude = 16052.26;
    let mut vs = -72.0;
    let mut pitch = 0.0;
    let mut rate = 0.0;
    let mut trim = 0.0;
    let mut stick = 0.0;
    let mut speed = 142.0;
    let mut lever = IDLE_AXIS;
    let mut delayed = lever;
    let mut engine = lever;
    let mut queue = VecDeque::new();
    let mut fixed_since = 0.0;
    let mut loss = 0.0_f64;
    let mut deviation = 0.0_f64;
    let mut departed_idle = None;
    for dt in [0.017, 0.016, 0.019, 0.015].into_iter().cycle() {
        elapsed += dt;
        assert!(
            elapsed < 60.0,
            "capture too slow with {delay} s delay and {lag} s lag"
        );
        while queue.front().is_some_and(|(time, _)| *time <= elapsed) {
            delayed = queue.pop_front().unwrap().1;
        }
        engine += (delayed - engine) * (1.0 - (-dt / lag).exp());
        let thrust = (sensitivity * (engine + 3200.0)).clamp(-1.65, 1.65);
        // Initial nose-down disturbance, then stick-driven pitch rate and auto-trim.
        let disturbance = if elapsed < 1.6 { 1.3 } else { 0.0 };
        rate += (16.0 * stick - disturbance - rate) * (1.0 - (-dt / 0.4).exp());
        pitch += rate * dt;
        trim += (4.3 + 0.5 * (pitch - 6.5) - trim).clamp(-0.75, 0.75) * dt;
        // Local linear fit around the logged equilibrium. The VS indication
        // trails altitude movement by roughly one second during pull-up.
        let acceleration =
            120.0 * (pitch - 6.5 + 0.22 * (speed - 142.48)) - 0.31 * vs - 40.0 * rate;
        vs += acceleration * dt;
        let climb = vs + acceleration;
        altitude += climb * dt / 60.0;
        speed += (thrust - 0.00081 * climb) * dt;
        // Simulate the observed IAS setter transient (103 kt at release).
        let ias = speed - 39.0 * (-elapsed / 0.19).exp();
        loss = loss.max(16050.0 - altitude);
        if elapsed >= 1.0 {
            deviation = deviation.max((142.0 - ias).abs());
        }
        for (name, value) in [
            (PRESSURE_ALTITUDE, altitude),
            (PLANE_ALTITUDE, altitude),
            (VERTICAL_SPEED, vs),
            (CALIBRATED_AIRSPEED, ias),
            (PITCH, -pitch),
            (PITCH_RATE, -rate),
            (BANK, -0.9),
            (ROLL_RATE, 0.0),
            (TRIM_POSITION, (trim + 4.0) * 100.0 / 17.5),
        ] {
            observations(&simulator, name, [value]);
        }
        {
            let mut sim = simulator.borrow_mut();
            sim.time = duration(100.5 + elapsed);
            sim.clear_operations();
        }
        runtime.pre_update().unwrap();
        for variable in [
            TRUE_AIRSPEED,
            CALIBRATED_AIRSPEED,
            PLANE_ALTITUDE,
            PITCH,
            PITCH_RATE,
            BANK,
            ROLL_RATE,
            "K:AXIS_ELEV_TRIM_SET",
        ] {
            assert!(!writes_to(&simulator, variable));
        }
        stick = -last_write(&simulator.borrow(), STICK_EVENTS[0]) / 16384.0;
        if writes_to(&simulator, THROTTLE_EVENTS[0]) {
            let axis = last_write(&simulator.borrow(), THROTTLE_EVENTS[0]);
            assert_eq!(axis, last_write(&simulator.borrow(), THROTTLE_EVENTS[1]));
            if axis > -0.45 * 16384.0 {
                departed_idle.get_or_insert(elapsed);
            }
            if axis != lever {
                lever = axis;
                fixed_since = elapsed;
                queue.push_back((elapsed + delay, lever));
            }
        }
        if fixture.directory.read_dir().unwrap().any(|entry| {
            entry
                .unwrap()
                .file_name()
                .to_string_lossy()
                .starts_with("telemetry_")
        }) {
            assert!((altitude - 16050.0).abs() <= 10.0);
            assert!((ias - 142.0).abs() <= 1.0);
            assert!(vs.abs() <= 50.0);
            assert!(elapsed - fixed_since >= 3.0);
            break;
        }
    }
    assert!(departed_idle.is_some_and(|time| time < 3.0));
    assert!(loss <= 100.0, "lost {loss:.2} ft");
    runtime.stop().unwrap();
    (elapsed, deviation)
}

#[test]
fn descent_with_delayed_thrust_captures_speed_before_crossing_geometric_height() {
    let (fixture, mut runtime, simulator) = flight_runtime(
        "geometric_height = 505.0\ncalibrated_airspeed = 133.0\nvertical_speed = -656.0",
    );
    let mut height = 1161.0;
    observations(&simulator, PLANE_ALT_ABOVE_GROUND, [height; 3]);
    observations(&simulator, PLANE_ALTITUDE, [height + 494.0; 3]);
    observations(&simulator, CALIBRATED_AIRSPEED, [133.0; 3]);
    runtime.pre_update().unwrap();
    complete_speed_dwell(&mut runtime, &simulator);

    let mut elapsed: f64 = 0.0;
    let mut speed = 131.5;
    let mut command = IDLE_AXIS;
    let mut effective_axis = command;
    let mut engine_axis = command;
    let mut pending_commands = VecDeque::new();
    let mut fixed_since = 0.0;
    // Approximate the logged response with a short dead time and a lag.
    // Supply a descent with a small vertical-speed disturbance as thrust changes.
    for step in 0..1600 {
        let dt = [0.017, 0.043, 0.071, 0.029][step % 4];
        elapsed += dt;
        while pending_commands
            .front()
            .is_some_and(|(apply_at, _)| *apply_at <= elapsed)
        {
            effective_axis = pending_commands.pop_front().unwrap().1;
        }
        engine_axis += (effective_axis - engine_axis) * (1.0 - (-dt / 0.5_f64).exp());
        let acceleration = (0.0005 * (engine_axis + 4300.0)).max(-0.9);
        speed += acceleration * dt;
        let vertical_speed = -656.0 + 40.0 * acceleration;
        height += vertical_speed * dt / 60.0;
        observations(&simulator, PLANE_ALT_ABOVE_GROUND, [height]);
        observations(&simulator, PLANE_ALTITUDE, [height + 494.0]);
        observations(&simulator, CALIBRATED_AIRSPEED, [speed]);
        observations(&simulator, VERTICAL_SPEED, [vertical_speed]);
        simulator.borrow_mut().time = duration(100.5 + elapsed);
        simulator.borrow_mut().clear_operations();
        runtime.pre_update().unwrap();
        assert!(!writes_to(&simulator, TRUE_AIRSPEED));
        if writes_to(&simulator, THROTTLE_EVENTS[0]) {
            let next = last_write(&simulator.borrow(), THROTTLE_EVENTS[0]);
            if command != next {
                command = next;
                pending_commands.push_back((elapsed + 1.25, command));
                fixed_since = elapsed;
            }
        }
        if fixture.directory.read_dir().unwrap().any(|entry| {
            entry
                .unwrap()
                .file_name()
                .to_string_lossy()
                .starts_with("telemetry_")
        }) {
            assert!((height - 505.0).abs() <= 10.0);
            assert!((speed - 133.0).abs() <= 1.0);
            assert!((vertical_speed + 656.0).abs() <= 50.0);
            assert!(elapsed - fixed_since >= 3.0);
            runtime.stop().unwrap();
            return;
        }
    }
    panic!("descent did not start playback");
}

#[test]
fn non_finite_airspeed_during_the_ramp_fails_before_submitting_new_commands() {
    let (fixture, mut runtime, simulator) = flight_runtime("calibrated_airspeed = 250.0");
    observations(&simulator, CALIBRATED_AIRSPEED, [0.0, f64::NAN]);
    runtime.pre_update().unwrap();
    runtime.pre_update().unwrap();
    simulator.borrow_mut().time = duration(100.5);
    simulator.borrow_mut().clear_operations();
    let error = runtime.pre_update().unwrap_err();
    assert!(matches!(
        error.downcast_ref::<InitialisationError>(),
        Some(InitialisationError::Readback(AdapterError::NonFiniteRead { variable, .. }))
            if variable == CALIBRATED_AIRSPEED
    ));
    assert_eq!(
        simulator.borrow().operations.last(),
        Some(&Operation::Write {
            variable: ARMED_VARIABLE.to_owned(),
            value: 0.0
        })
    );
    assert_no_replay_writes(&simulator.borrow());
    assert!(!writes_to(&simulator, TRUE_AIRSPEED));
    for event in THROTTLE_EVENTS {
        assert!(!writes_to(&simulator, event));
    }
    assert_no_telemetry(&fixture);
}

#[test]
fn omitting_speed_performs_no_throttle_io_and_csv_throttle_takes_over_normally() {
    let (_, _, simulator) = flight_runtime("pressure_altitude = 10000.0");
    simulator.borrow_mut().clear_operations();
    let mut setup = testpilot_a32nx::Setup::new(
        testpilot_config::InitialisationConfig {
            altitude: Some(Altitude::Pressure(10000.0)),
            ..Default::default()
        },
        Duration::ZERO,
    );
    setup
        .update(&mut *simulator.borrow_mut(), Duration::ZERO)
        .unwrap();
    for event in THROTTLE_EVENTS {
        assert!(!writes_to(&simulator, event));
    }
    for name in [
        CALIBRATED_AIRSPEED,
        TRUE_AIRSPEED,
        AIRSPEED_MACH,
        "A:AMBIENT PRESSURE",
        "A:AMBIENT TEMPERATURE",
    ] {
        assert!(
            !simulator
                .borrow()
                .operations
                .iter()
                .any(|op| matches!(op, Operation::Read { variable, .. } if variable == name)),
            "unexpected read of {name}"
        );
        assert!(!writes_to(&simulator, name));
    }

    let (fixture, mut runtime, simulator) = flight_runtime("calibrated_airspeed = 250.0");
    let config = fs::read_to_string(&fixture.config_path)
        .unwrap()
        .replace("K:AXIS_ELEVATOR_SET", THROTTLE_EVENTS[0])
        .replace(
            "source_range = [-100.0, 100.0]",
            "source_range = [-38.0, 85.5]",
        )
        .replace(
            "simulator_range = [-1.0, 1.0]",
            "simulator_range = [-16383.0, 16384.0]",
        );
    fs::write(&fixture.config_path, config).unwrap();
    fs::write(
        fixture.directory.join("scenario.csv"),
        SCENARIO.replace("1,100", "1,20"),
    )
    .unwrap();
    runtime.pre_update().unwrap();
    settle_250_knots(&fixture, &mut runtime, &simulator, 100.5);
    let settled = last_write(&simulator.borrow(), THROTTLE_EVENTS[0]);
    simulator.borrow_mut().clear_operations();
    runtime.pre_update().unwrap();
    let csv_command = f64::from((-16383.0_f64 + 38.0 * 32767.0 / 123.5) as f32);
    assert_eq!(
        last_write(&simulator.borrow(), THROTTLE_EVENTS[0]),
        csv_command
    );
    assert!((settled - csv_command).abs() > 1.0);
    assert!(!writes_to(&simulator, THROTTLE_EVENTS[1]));
    assert!(!writes_to(&simulator, TRUE_AIRSPEED));
    runtime.stop().unwrap();
}
