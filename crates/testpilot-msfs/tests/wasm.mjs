// Exercise the packaged gauge and WASM-only adapter with the SDK imports stubbed.
import assert from "node:assert/strict";
import { closeSync, mkdtempSync, openSync, readFileSync, readdirSync, rmSync, writeFileSync } from "node:fs";
import { tmpdir } from "node:os";
import { join } from "node:path";
import { test } from "node:test";
import { WASI } from "node:wasi";

const module = new WebAssembly.Module(
    readFileSync("target/wasm32-wasip1/release/testpilot-msfs.wasm"),
);

// Panel services from the MSFS 2020 Legacy/gauges.h header.
const PRE_INSTALL = 2, POST_INSTALL = 3, PRE_UPDATE = 6, PRE_KILL = 12, POST_KILL = 13;
const ARMED = "REPLAYER_ARMED";

function gauge(t, {
    input = "L:TEST", setup = "", simvars = {}, localVars = {}, setters = [],
    status = 1, modelAvailable = true, faultAt, primeWind = input === "WIND:X", atmosphereStride = 308,
} = {}) {
    const work = mkdtempSync(join(tmpdir(), "testpilot-"));
    const log = join(work, "gauge.log");
    const stdout = openSync(log, "w");
    let shutdown;
    t.after(() => {
        try {
            shutdown?.();
            assert.equal(faultAt, undefined, "expected SDK operation was never reached");
        } finally {
            closeSync(stdout);
            rmSync(work, { recursive: true });
        }
    });
    writeFileSync(join(work, "scenario.csv"), "x.time,x.value\n0,2\n1,3\n");
    writeFileSync(join(work, "replayer_config.toml"), `
format_version = 1
input_file = "scenario.csv"
[inject.0]
name = "x"
variable = "${input}"
source_range = [-5.0, 5.0]
simulator_range = [-5.0, 5.0]
[record.0]
name = "alt"
variable = "A:PLANE ALTITUDE"
unit = "feet"
${setup ? "[initialisation]\n" + setup : ""}
`);

    const wasi = new WASI({ version: "preview1", preopens: { "/work": work }, stdout });
    const locals = {
        [ARMED]: 0, TEST: 0, A32NX_IS_READY: 1, A32NX_HYD_TRIM_WHEEL_PERCENT: 22,
        A32NX_IS_FLAPS_MOVING: 0, A32NX_IS_SLATS_MOVING: 0,
        ...localVars,
    };
    const names = Object.keys(locals);
    let frame = 0;
    const failedWrites = new Set();
    const calls = [];
    const memory = () => Buffer.from(wasm.memory.buffer);
    const string = p => memory().toString("utf8", p, memory().indexOf(0, p));
    function fault(operation) {
        if (faultAt === operation) {
            wasm.process_atmosphere_points_callback(-1, 0, 0, 0, 0);
            faultAt = undefined;
        }
    }
    const env = {
        check_named_variable: p => names.indexOf(string(p)),
        register_named_variable(p) {
            const name = string(p);
            calls.push(name);
            // When a callback fault is scheduled, allow setup writes until it fires.
            if (failedWrites.has(name) && faultAt === undefined) {
                return -1;
            }
            return names.indexOf(name);
        },
        get_named_variable_value(id) {
            calls.push(names[id]);
            fault(names[id]);
            return locals[names[id]];
        },
        set_named_variable_value(id, value) {
            locals[names[id]] = value;
            fault(names[id]);
        },
        execute_calculator_code(code, number, integer, text) {
            const expression = string(code);
            calls.push(expression);
            assert.equal(integer, 0);
            if (expression === "(E:SIMULATION TIME, seconds)") {
                memory().writeDoubleLE(frame, number);
            } else if (expression === "(A:ATC MODEL, string)") {
                assert.equal(number, 0);
                assert.notEqual(text, 0);
                assert.equal(memory().readUInt32LE(text), 0);
                if (modelAvailable) memory().writeUInt32LE(model, text);
            } else if (Object.hasOwn(simvars, expression)) {
                memory().writeDoubleLE(simvars[expression], number);
            } else if (expression === "(A:PLANE ALTITUDE, feet)") {
                memory().writeDoubleLE(12345, number);
            } else {
                const write = /^(-?\d+(?:\.\d+)?) \(>(.+)\)$/.exec(expression);
                if (!write || !setters.includes(write[2])) {
                    assert.match(expression, /^([23] \(>K:AXIS_ELEVATOR_SET\)|0 \(>K:FLAPS_1\))$/);
                }
                assert.equal(number, 0);
                assert.equal(text, 0);
            }
            fault(expression);
            return status;
        },
    };
    const instance = new WebAssembly.Instance(module, {
        env,
        wasi_snapshot_preview1: { ...wasi.wasiImport, commit_pages: () => 0 },
    });
    const wasm = instance.exports;
    wasi.initialize(instance);
    wasm.__wasm_call_ctors();
    const model = wasm.malloc(5);
    memory().write("A20N\0", model);
    const event = service => wasm.testpilot_gauge_callback(1n, service, 0);
    event(PRE_INSTALL);
    event(POST_INSTALL);
    shutdown = afterPreKill => {
        shutdown = undefined;
        event(PRE_KILL);
        afterPreKill?.();
        event(POST_KILL);
        wasm.free(model);
    };
    // Every point keeps its own density and receives the same east/up/north wind in ft/s.
    function sampleWind(densities = [0.0017]) {
        const count = densities.length;
        const size = count * atmosphereStride;
        const point = wasm.malloc(size + count * 16);
        const windAt = point + size, densityAt = windAt + count * 12;
        memory().fill(0xa5, point, point + size);
        densities.forEach((density, i) => memory().writeFloatLE(density, point + i * atmosphereStride + 92));
        const original = Buffer.from(memory().subarray(point, point + size));
        wasm.process_atmosphere_points_callback(count, point, atmosphereStride, windAt, densityAt);
        const wind = [0, 4, 8].map(offset => memory().readFloatLE(windAt + offset));
        densities.forEach((density, i) => {
            assert.equal(memory().readFloatLE(densityAt + i * 4), Math.fround(density));
            assert.deepEqual([0, 4, 8].map(offset => memory().readFloatLE(windAt + i * 12 + offset)), wind);
        });
        assert.deepEqual(memory().subarray(point, point + size), original);
        wasm.free(point);
        return wind;
    }
    if (primeWind) {
        // A valid callback makes the first nonzero wind command available.
        sampleWind();
    }
    return {
        work,
        locals,
        calls,
        sampleWind,
        shutdown,
        log: () => readFileSync(log, "utf8"),
        failedWrites,
        emptyAtmosphere() {
            wasm.process_atmosphere_points_callback(0, 0, 0, 0, 0);
        },
        failAtmosphere() {
            wasm.process_atmosphere_points_callback(-1, 0, 0, 0, 0);
        },
        updateAt(seconds) {
            frame = seconds;
            event(PRE_UPDATE);
        },
        update(count = 1) {
            for (let i = 0; i < count; i++) {
                frame++;
                event(PRE_UPDATE);
            }
        },
        telemetry() {
            const file = readdirSync(work).find(name => name.startsWith("telemetry_"));
            return file && readFileSync(join(work, file), "utf8");
        },
    };
}

function assertDisabled(sim) {
    const before = sim.calls.length;
    sim.locals[ARMED] = 1;
    sim.update(5);
    assert.equal(sim.calls.length, before, "no further clock, arming or replay I/O");
    assert.equal(sim.log().match(/atmosphere callback: negative point count -1/g)?.length, 1);
}

for (const status of [2, -1]) {
    test(`calculator status ${status} accepts clock, event and numeric reads`, t => {
        const sim = gauge(t, { input: "K:AXIS_ELEVATOR_SET", status });
        sim.locals[ARMED] = 1;
        sim.update(5);
        assert.equal(sim.telemetry(), "alt.time,alt.value,x.time,x.value\n0,12345,0,2\n1,12345,1,3\n");
    });
}

test("a scenario without wind reports calm once even with a working callback", t => {
    const sim = gauge(t);
    sim.sampleWind();
    sim.locals[ARMED] = 1;
    sim.update(8);
    assert.match(sim.log(), /wind stays calm, no WIND inputs in \/work\/replayer_config.toml/);
    assert.equal(sim.log().match(/process_atmosphere_points_callback/g)?.length, 1);
});

test("MSFS 2024 atmosphere batches permit replay and preserve each point's density", t => {
    const sim = gauge(t, { input: "WIND:X", atmosphereStride: 320 });
    const densities = [0.002, 0.0015, 0.001];
    assert.deepEqual(sim.sampleWind(densities), [0, 0, 0]);
    sim.locals[ARMED] = 1;
    sim.updateAt(0);
    const wind = sim.sampleWind(densities);
    assert.equal(Math.abs(wind[0]), 0);
    assert.equal(Math.abs(wind[1]), 0);
    assert.ok(Math.abs(wind[2] - 2 / 0.3048) < 0.00001);
    sim.update(5);
    assert.deepEqual(sim.sampleWind(densities), [0, 0, 0]);
    assert.match(sim.log(), /stride=320/);
    assert.doesNotMatch(sim.log(), /TESTPILOT ERROR/);
    assert.equal(sim.telemetry(), "alt.time,alt.value,x.time,x.value\n0,12345,0,2\n1,12345,1,3\n");
});

for (const calls of [0, 1]) {
    test(`rejected wind reports ${calls} callback calls and no valid batches`, t => {
        const sim = gauge(t, { input: "WIND:X", primeWind: false });
        sim.update();
        if (calls) sim.emptyAtmosphere();
        sim.locals[ARMED] = 1;
        sim.update();
        assert.match(sim.log(), /waiting for nonempty process_atmosphere_points_callback, calls=0/);
        assert.ok(sim.log().includes(`process_atmosphere_points_callback calls=${calls} valid_batches=0`));
        assert.match(sim.log(), /wind injection requires a working atmosphere callback/);
        assert.equal(sim.locals[ARMED], 0);
        assert.equal(sim.telemetry(), undefined);
    });
}

test("wind diagnostics distinguish the requested vector, stale output and new batches", t => {
    const sim = gauge(t, { primeWind: true });
    writeFileSync(join(sim.work, "replayer_config.toml"), `
format_version = 1
input_file = "scenario.csv"
[inject.0]
name = "wind_north"
variable = "WIND:X"
[inject.1]
name = "wind_east"
variable = "WIND:Y"
[inject.2]
name = "wind_down"
variable = "WIND:Z"
`);
    writeFileSync(join(sim.work, "scenario.csv"),
        "wind_north.time,wind_north.value,wind_east.time,wind_east.value,wind_down.time,wind_down.value\n" +
        "0,-28.046301,0,9.2871504,0,0.27705899\n10,-28.046301,10,9.2871504,10,0.27705899\n");
    sim.locals[ARMED] = 1;
    sim.updateAt(10);
    assert.ok(sim.log().includes("wind first sample N/E/D (m/s)=[-28.046, 9.287, 0.277]"));
    sim.updateAt(11);
    const vector = "[30.470, -0.909, -92.015]";
    assert.match(sim.log(), /calls=1 new_batches=0.*last_output=\[0.000, 0.000, 0.000\]/);
    assert.ok(sim.log().includes(`E/U/N (ft/s) command=${vector}`));
    const before = sim.log();
    for (let i = 0; i < 20; i++) {
        const output = sim.sampleWind().map(value => value.toFixed(3));
        assert.equal(`[${output.join(", ")}]`, vector);
        sim.updateAt(11.25);
    }
    assert.equal(sim.log(), before, "no logging in the callback or while paused");
    sim.updateAt(12);
    assert.match(sim.log(), /calls=21 new_batches=20 last_points=1 stride=308 density\[0\]=0.0017000/);
    assert.ok(sim.log().includes(`command=${vector} last_output=${vector}`));
    assert.equal(sim.calls.filter(s => s === "(E:SIMULATION TIME, seconds)").length, 23);
    sim.updateAt(22);
    assert.deepEqual(sim.sampleWind(), [0, 0, 0]);
    sim.updateAt(23);
    const stopped = sim.log();
    assert.match(stopped, /sim_time=23.000s.*command=\[0.000, 0.000, 0.000\]/);
    sim.update(5);
    assert.equal(sim.log(), stopped);
});

test("A32NX confirms the payload before boarding and refuelling on a fresh and a repeated run", t => {
    const sim = gauge(t, {
        setup: "zfw = 52814.0\ngw = 55347.0\ngwcg = 40.0",
        localVars: {
            A32NX_DEVELOPER_STATE: 0,
            A32NX_WB_PER_PAX_WEIGHT: 0, A32NX_WB_PER_BAG_WEIGHT: 0,
            A32NX_PAX_A_DESIRED: 0, A32NX_PAX_B_DESIRED: 0, A32NX_PAX_C_DESIRED: 0, A32NX_PAX_D_DESIRED: 0,
            A32NX_CARGO_FWD_BAGGAGE_CONTAINER_DESIRED: 0, A32NX_CARGO_AFT_CONTAINER_DESIRED: 0,
            A32NX_CARGO_AFT_BAGGAGE_DESIRED: 0, A32NX_CARGO_AFT_BULK_LOOSE_DESIRED: 0,
            A32NX_AIRFRAME_ZFW_DESIRED: 44498, A32NX_AIRFRAME_ZFW_CG_PERCENT_MAC_DESIRED: 40.05,
            A32NX_FUEL_LEFT_AUX_DESIRED: 0, A32NX_FUEL_RIGHT_AUX_DESIRED: 0,
            A32NX_FUEL_LEFT_MAIN_DESIRED: 0, A32NX_FUEL_RIGHT_MAIN_DESIRED: 0,
            A32NX_FUEL_CENTER_DESIRED: 0, A32NX_FUEL_TOTAL_DESIRED: 0, A32NX_FUEL_DESIRED_PERCENT: 0,
            A32NX_BOARDING_RATE: 1, A32NX_EFB_REFUEL_RATE_SETTING: 1,
            A32NX_BOARDING_STARTED_BY_USR: 0, A32NX_REFUEL_STARTED_BY_USR: 0,
            A32NX_AIRFRAME_ZFW: 42500, A32NX_AIRFRAME_GW: 45033, A32NX_AIRFRAME_GW_CG_PERCENT_MAC: 31.42,
        },
    });
    const v = sim.locals;
    for (const run of [1, 2]) {
        v[ARMED] = 1;
        sim.update(2); // Arm, then submit stations.
        assert.deepEqual([v.A32NX_PAX_A_DESIRED, v.A32NX_PAX_B_DESIRED, v.A32NX_PAX_C_DESIRED,
            v.A32NX_PAX_D_DESIRED], [1048575, 16777215, 134217727, 268435455]);
        if (run === 1) {
            sim.update(3); // Aircraft has yet to publish the new target.
            assert.equal(v.A32NX_FUEL_TOTAL_DESIRED, 0);
            v.A32NX_AIRFRAME_ZFW_DESIRED = 52814;
            v.A32NX_AIRFRAME_ZFW_CG_PERCENT_MAC_DESIRED = 39.25;
        }
        sim.update();
        assert.equal(v.A32NX_BOARDING_STARTED_BY_USR, 0);
        assert.equal(v.A32NX_REFUEL_STARTED_BY_USR, 0);
        sim.update();
        assert.equal(v.A32NX_BOARDING_STARTED_BY_USR, 1);
        assert.equal(v.A32NX_REFUEL_STARTED_BY_USR, 1);
        assert.equal(v.A32NX_IS_READY, 0);
        v.A32NX_BOARDING_STARTED_BY_USR = v.A32NX_REFUEL_STARTED_BY_USR = 0;
        v.A32NX_AIRFRAME_ZFW = 52814;
        v.A32NX_AIRFRAME_GW = 55347;
        v.A32NX_AIRFRAME_GW_CG_PERCENT_MAC = 40;
        sim.update();
        assert.equal(v.A32NX_IS_READY, 1);
        assert.equal(v.A32NX_DEVELOPER_STATE, 0);
        assert.equal(sim.log().match(/loading complete t=/g)?.length, run);
        sim.update(3); // Finish playback and observe the idle arming reset.
        assert.equal(v[ARMED], 0);
        assert.equal(sim.telemetry(), "alt.time,alt.value,x.time,x.value\n0,12345,0,2\n1,12345,1,3\n");
        // Both simulated runs can finish in one UTC second. Clear only this fixture's CSV.
        if (run === 1) {
            const file = readdirSync(sim.work).find(name => name.startsWith("telemetry_"));
            rmSync(join(sim.work, file));
        }
    }
    assert.doesNotMatch(sim.log(), /TESTPILOT ERROR/);
});

test("wind holds the first sample through aircraft setup and starts replay at zero", t => {
    const sim = gauge(t, { input: "WIND:X", setup: "flaps = 1" });
    const north = () => sim.sampleWind()[2];
    const feetPerSecond = mps => Math.fround(mps / Math.fround(0.3048));
    assert.equal(north(), 0);
    sim.locals.A32NX_IS_FLAPS_MOVING = 1;
    sim.locals[ARMED] = 1;
    for (const time of [10, 11, 11, 25, 45]) {
        sim.updateAt(time);
        assert.equal(north(), feetPerSecond(2));
        assert.equal(sim.telemetry(), undefined);
    }
    assert.ok(sim.calls.includes("0 (>K:FLAPS_1)"));
    sim.locals.A32NX_IS_FLAPS_MOVING = 0;
    sim.updateAt(46);
    assert.equal(north(), feetPerSecond(2));
    assert.ok(!sim.calls.includes("(A:PLANE ALTITUDE, feet)"));
    sim.updateAt(50);
    assert.equal(north(), feetPerSecond(2));
    sim.updateAt(50.5);
    assert.equal(north(), feetPerSecond(2.5));
    sim.updateAt(52);
    assert.equal(north(), 0);
    assert.equal(sim.telemetry(), "alt.time,alt.value,x.time,x.value\n0,12345,0,2\n0.5,12345,0.5,2.5\n");
});

test("an aircraft setup timeout clears the held wind before playback", t => {
    const sim = gauge(t, { input: "WIND:X", setup: "flaps = 1" });
    sim.locals.A32NX_IS_FLAPS_MOVING = 1;
    sim.locals[ARMED] = 1;
    sim.update(2);
    assert.ok(sim.sampleWind()[2] > 0);
    sim.updateAt(61);
    assert.match(sim.log(), /initialisation timed out/);
    assert.equal(sim.sampleWind()[2], 0);
    assert.equal(sim.locals[ARMED], 0);
    assert.equal(sim.telemetry(), undefined);
});

test("mixed frames check wind conversion before writing the first control", t => {
    const sim = gauge(t, { input: "WIND:X" });
    writeFileSync(join(sim.work, "scenario.csv"), "x.time,x.value,w.time,w.value\n0,0.1000000001,0,0\n1,3,1,2e38\n");
    writeFileSync(join(sim.work, "replayer_config.toml"), `
format_version = 1
input_file = "scenario.csv"
[inject.0]
name = "x"
variable = "L:TEST"
source_range = [0, 5]
simulator_range = [0, 5]
[inject.1]
name = "w"
variable = "WIND:X"
source_range = [0, 2e38]
simulator_range = [0, 2e38]
`);
    sim.locals[ARMED] = 1;
    sim.update(4);
    assert.match(sim.log(), /WIND:X.*finite f32 feet\/second/);
    assert.equal(sim.calls.filter(name => name === "TEST").length, 1);
    assert.equal(sim.locals.TEST, Math.fround(0.1000000001));
    assert.equal(sim.locals[ARMED], 0);
    assert.equal(sim.telemetry(), "x.time,x.value,w.time,w.value\n0,0.1,0,0\n");
});

test("calculator status zero fails even with a populated clock result", t => {
    const sim = gauge(t, { status: 0 });
    sim.locals[ARMED] = 1;
    sim.update();
    assert.equal(sim.locals[ARMED], 0);
    assert.equal(sim.telemetry(), undefined);
});

test("calculator success without a model string skips aircraft setup", t => {
    const sim = gauge(t, { setup: "flaps = 1", modelAvailable: false });
    sim.locals[ARMED] = 1;
    sim.update(3);
    assert.ok(sim.calls.includes("(A:ATC MODEL, string)"));
    assert.ok(!sim.calls.includes("A32NX_IS_READY"));
    assert.match(sim.log(), /skipping setup for unsupported or unidentified aircraft/);
    assert.equal(sim.locals.TEST, 2);
});

test("non-finite A20N readiness aborts arming instead of skipping setup", t => {
    const sim = gauge(t, { setup: "flaps = 1" });
    sim.locals.A32NX_IS_READY = NaN;
    sim.locals[ARMED] = 1;
    sim.update(5);
    assert.match(sim.log(), /non-finite.*L:A32NX_IS_READY/);
    assert.equal(sim.locals[ARMED], 0);
    assert.equal(sim.locals.TEST, 0);
    assert.equal(sim.telemetry(), undefined);
    sim.locals.A32NX_IS_READY = 1;
    sim.locals[ARMED] = 1;
    sim.update(3);
    assert.ok(sim.calls.includes("0 (>K:FLAPS_1)"));
    assert.equal(sim.locals.TEST, 2);
});

test("TAS positioning uses atmospheric data and waits for Mach confirmation before release", t => {
    const simvars = {
        "(A:PLANE PITCH DEGREES, degrees)": 0,
        "(A:PLANE BANK DEGREES, degrees)": 0,
        "(A:ROTATION VELOCITY BODY X, degree per second)": 0,
        "(A:ROTATION VELOCITY BODY Z, degree per second)": 0,
        "(A:VERTICAL SPEED, feet/minute)": 0,
        "(A:AIRSPEED INDICATED, knots)": 142,
        "(A:AIRSPEED TRUE, knots)": 127.255127,
        "(A:AIRSPEED MACH, mach)": 0.203582,
        "(A:AMBIENT PRESSURE, millibars)": 547.968933,
        "(A:AMBIENT TEMPERATURE, celsius)": -15.8375,
    };
    const sim = gauge(t, {
        setup: "calibrated_airspeed = 142.0",
        input: "WIND:X", atmosphereStride: 320, simvars,
        setters: [
            "A:PLANE PITCH DEGREES, degrees", "A:PLANE BANK DEGREES, degrees",
            "A:ROTATION VELOCITY BODY X, degree per second",
            "A:ROTATION VELOCITY BODY Z, degree per second",
            "A:AIRSPEED TRUE, knots",
            "K:THROTTLE1_AXIS_SET_EX1", "K:THROTTLE2_AXIS_SET_EX1",
            "K:AXIS_ELEVATOR_SET", "K:AXIS_AILERONS_SET",
        ],
    });
    sim.locals[ARMED] = 1;
    sim.updateAt(100);
    for (const time of [100, 100.25, 100.5]) sim.updateAt(time);
    assert.equal(sim.locals.A32NX_IS_READY, 0);
    const tasWrites = () => sim.calls.filter(call => call.endsWith("(>A:AIRSPEED TRUE, knots)"));
    assert.equal(tasWrites().length, 3);
    for (const write of tasWrites()) assert.ok(Math.abs(parseFloat(write) - 181.60) < 0.01);
    simvars["(A:AIRSPEED INDICATED, knots)"] = 103.19;
    simvars["(A:AIRSPEED TRUE, knots)"] = 181.80;
    simvars["(A:AIRSPEED MACH, mach)"] = 0.290911;
    sim.updateAt(101);
    assert.equal(sim.locals.A32NX_IS_READY, 0);
    sim.updateAt(101.25);
    assert.equal(sim.locals.A32NX_IS_READY, 1);
    assert.match(sim.log(), /speed release .*command_tas=181\.60.*ias=103\.19.*calculated_cas=142\.19/);
    simvars["(A:AIRSPEED INDICATED, knots)"] = 142;
    for (const time of [101.5, 101.5, 101.75, 102.25, 102.75, 103.75, 104.75]) sim.updateAt(time);
    assert.equal(sim.telemetry(), undefined);
    sim.updateAt(105.75);
    assert.ok(sim.telemetry());
    assert.equal(tasWrites().length, 5);
    assert.deepEqual(Array.from(sim.log().matchAll(/speed after release .*?elapsed=([\d.]+)/g), m => m[1]),
        ["0.250", "0.500", "1.000", "1.500"]);
});

test("deadline immediately after second pitch release leaves the gauge usable", t => {
    const simvars = {
        "(A:PLANE PITCH DEGREES, degrees)": -0.2,
        "(A:PLANE BANK DEGREES, degrees)": 0,
        "(A:ROTATION VELOCITY BODY X, degree per second)": 0,
        "(A:ROTATION VELOCITY BODY Z, degree per second)": 0,
        "(A:SIM ON GROUND, bool)": 0,
        "(A:AIRSPEED INDICATED, knots)": 133,
        "(A:AIRSPEED TRUE, knots)": 133,
        "(A:AIRSPEED MACH, mach)": 133 / 661.4786,
        "(A:AMBIENT PRESSURE, millibars)": 1013.25,
        "(A:AMBIENT TEMPERATURE, celsius)": 15,
    };
    const sim = gauge(t, {
        setup: "geometric_height = 505.0\ncalibrated_airspeed = 133.0\npitch = 0.2",
        simvars,
        setters: [
            "A:PLANE PITCH DEGREES, degrees", "A:PLANE BANK DEGREES, degrees",
            "A:ROTATION VELOCITY BODY X, degree per second",
            "A:ROTATION VELOCITY BODY Z, degree per second",
            "A:PLANE ALTITUDE, feet", "A:AIRSPEED TRUE, knots",
            "K:THROTTLE1_AXIS_SET_EX1", "K:THROTTLE2_AXIS_SET_EX1",
            "K:AXIS_ELEVATOR_SET", "K:AXIS_AILERONS_SET",
        ],
    });
    function observe(time, height) {
        simvars["(A:PLANE ALT ABOVE GROUND, feet)"] = height;
        simvars["(A:PLANE ALTITUDE, feet)"] = height + 494;
        sim.updateAt(time);
    }
    sim.locals[ARMED] = 1;
    sim.updateAt(100);
    observe(100, 2305);
    observe(100.25, 2305);
    observe(100.5, 2305);
    // Measure a 16 ft/s descent from the probe altitude.
    for (let t = 101.5; t <= 110.5; t++) observe(t, 2305 - 16 * (t - 100.5));
    assert.equal(sim.locals.A32NX_IS_READY, 0);
    observe(121, 665);
    assert.equal(sim.locals.A32NX_IS_READY, 1);
    const beforeTimeout = sim.calls.length;
    observe(280, 665);
    const cleanup = sim.calls.slice(beforeTimeout).filter(call => call.includes("(>"));
    assert.deepEqual(cleanup, ["0 (>K:AXIS_ELEVATOR_SET)", "0 (>K:AXIS_AILERONS_SET)"]);
    assert.match(sim.log(), /initialisation timed out/);
    assert.equal(sim.locals[ARMED], 0);
    assert.equal(sim.telemetry(), undefined);
    sim.locals[ARMED] = 1;
    observe(281, 665);
    observe(282, 665);
    assert.equal(sim.locals.A32NX_IS_READY, 0);
});

test("shutdown reports a callback fault when there is no next frame", t => {
    const sim = gauge(t);
    sim.failAtmosphere();
    sim.shutdown();
    assert.match(sim.log(), /atmosphere callback: negative point count -1/);
});

test("updates after PreKill are ignored until PostKill retries aircraft release", t => {
    const sim = gauge(t, { setup: "flaps = 1", faultAt: "0 (>K:FLAPS_1)" });
    sim.locals[ARMED] = 1;
    sim.failedWrites.add("A32NX_IS_READY");
    sim.update(2);
    assert.equal(sim.locals.A32NX_IS_READY, 0);
    const beforeKill = sim.calls.length;
    sim.shutdown(() => {
        assert.deepEqual(sim.calls.slice(beforeKill), ["A32NX_IS_READY", ARMED]);
        sim.failedWrites.delete("A32NX_IS_READY");
        const before = sim.calls.length;
        sim.update(2);
        assert.equal(sim.calls.length, before);
        assert.equal(sim.locals.A32NX_IS_READY, 0);
    });
    assert.equal(sim.locals.A32NX_IS_READY, 1);
});

for (const [input, operation] of [
    ["L:TEST", "TEST"],
    ["K:AXIS_ELEVATOR_SET", "2 (>K:AXIS_ELEVATOR_SET)"],
    ["WIND:X", "(A:PLANE ALTITUDE, feet)"],
]) {
    test(`fault during ${operation} lets the current frame finish and stops the next`, t => {
        const sim = gauge(t, { input, faultAt: operation });
        sim.locals[ARMED] = 1;
        sim.update(3);
        assert.equal(sim.locals[ARMED], 1);
        assert.doesNotMatch(sim.log(), /TESTPILOT ERROR/);
        const before = sim.calls.length;
        sim.update();
        assert.deepEqual(sim.calls.slice(before), [ARMED]);
        assert.equal(sim.locals[ARMED], 0);
        assert.equal(sim.telemetry(), "alt.time,alt.value,x.time,x.value\n0,12345,0,2\n");
        assertDisabled(sim);
    });
}

for (const operation of ["(E:SIMULATION TIME, seconds)", "(A:ATC MODEL, string)", "A32NX_IS_READY"]) {
    test(`fault during ${operation} stops the next frame before setup`, t => {
        const sim = gauge(t, { setup: "flaps = 1", faultAt: operation });
        sim.locals[ARMED] = 1;
        sim.update();
        assert.equal(sim.locals[ARMED], 1);
        const before = sim.calls.length;
        sim.update();
        assert.deepEqual(sim.calls.slice(before), [ARMED]);
        assert.equal(sim.locals[ARMED], 0);
        assert.equal(sim.locals.A32NX_IS_READY, 1);
        assert.equal(sim.telemetry(), undefined);
        assertDisabled(sim);
    });
}

test("a fault during the initial reset disables even wind-free runs", t => {
    const sim = gauge(t, { faultAt: ARMED });
    sim.update();
    assert.deepEqual(sim.calls, [ARMED, ARMED]);
    assertDisabled(sim);
    assert.equal(sim.telemetry(), undefined);
});

test("an idle callback fault blocks arming until a fresh module is loaded", t => {
    const sim = gauge(t);
    sim.failAtmosphere();
    sim.locals[ARMED] = 1;
    sim.update();
    assert.equal(sim.locals[ARMED], 0);
    assertDisabled(sim);
    assert.equal(sim.telemetry(), undefined);
    const reloaded = gauge(t);
    reloaded.locals[ARMED] = 1;
    reloaded.update(5);
    assert.equal(reloaded.locals.TEST, 3);
});

test("a fault during setup allows aircraft release but prevents playback", t => {
    const sim = gauge(t, { setup: "flaps = 1", faultAt: "0 (>K:FLAPS_1)" });
    sim.locals[ARMED] = 1;
    sim.update(2);
    assert.equal(sim.locals[ARMED], 1);
    assert.equal(sim.locals.A32NX_IS_READY, 1);
    sim.update();
    assert.equal(sim.locals[ARMED], 0);
    assert.equal(sim.locals.TEST, 0);
    assert.equal(sim.telemetry(), "alt.time,alt.value,x.time,x.value\n");
    assertDisabled(sim);
});

test("disabled replay retries only the failed aircraft release", t => {
    const sim = gauge(t, { setup: "flaps = 1", faultAt: "0 (>K:FLAPS_1)" });
    sim.failedWrites.add("A32NX_IS_READY");
    sim.locals[ARMED] = 1;
    sim.update(3);
    assert.match(sim.log(), /TESTPILOT ERROR/);
    assert.equal(sim.locals.A32NX_IS_READY, 0);
    assert.equal(sim.locals[ARMED], 0);
    assert.equal(sim.telemetry(), undefined);
    sim.failedWrites.delete("A32NX_IS_READY");
    const before = sim.calls.length;
    sim.update();
    assert.deepEqual(sim.calls.slice(before), ["A32NX_IS_READY"]);
    assert.equal(sim.locals.A32NX_IS_READY, 1);
    assertDisabled(sim);
});

test("a fatal fault flushes completed frames without retrying a failed disarm", t => {
    const sim = gauge(t);
    sim.locals[ARMED] = 1;
    sim.update(3);
    assert.equal(sim.locals.TEST, 2);
    sim.failedWrites.add(ARMED);
    sim.failAtmosphere();
    const before = sim.calls.length;
    sim.update();
    assert.deepEqual(sim.calls.slice(before), [ARMED]);
    assert.match(sim.log(), /cleanup failed/);
    assert.equal(sim.telemetry(), "alt.time,alt.value,x.time,x.value\n0,12345,0,2\n");
    assert.equal(sim.locals[ARMED], 1);
    sim.failedWrites.delete(ARMED);
    assertDisabled(sim);
});
