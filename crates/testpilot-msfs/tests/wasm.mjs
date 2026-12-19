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

function gauge(t, { input = "L:TEST", setup = false, status = 1, modelAvailable = true, faultAt } = {}) {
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
${setup ? "[initialisation]\nflaps = 1" : ""}
`);

    const wasi = new WASI({ version: "preview1", preopens: { "/work": work }, stdout });
    const locals = {
        [ARMED]: 0, TEST: 0, A32NX_IS_READY: 1,
        A32NX_IS_FLAPS_MOVING: 0, A32NX_IS_SLATS_MOVING: 0,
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
            } else if (expression === "(A:PLANE ALTITUDE, feet)") {
                memory().writeDoubleLE(12345, number);
            } else {
                assert.match(expression, /^([23] \(>K:AXIS_ELEVATOR_SET\)|0 \(>K:FLAPS_1\))$/);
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
    if (input === "WIND:X") {
        // A valid callback makes the first nonzero wind command available.
        const point = wasm.malloc(308 + 12 + 4);
        memory().fill(0, point, point + 308);
        memory().writeFloatLE(0.0017, point + 92);
        wasm.process_atmosphere_points_callback(1, point, 308, point + 308, point + 320);
        wasm.free(point);
    }
    return {
        work,
        locals,
        calls,
        shutdown,
        log: () => readFileSync(log, "utf8"),
        failedWrites,
        failAtmosphere() {
            wasm.process_atmosphere_points_callback(-1, 0, 0, 0, 0);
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
    const sim = gauge(t, { setup: true, modelAvailable: false });
    sim.locals[ARMED] = 1;
    sim.update(3);
    assert.ok(sim.calls.includes("(A:ATC MODEL, string)"));
    assert.ok(!sim.calls.includes("A32NX_IS_READY"));
    assert.match(sim.log(), /skipping setup for unsupported or unidentified aircraft/);
    assert.equal(sim.locals.TEST, 2);
});

test("shutdown reports a callback fault when there is no next frame", t => {
    const sim = gauge(t);
    sim.failAtmosphere();
    sim.shutdown();
    assert.match(sim.log(), /atmosphere callback: negative point count -1/);
});

test("updates after PreKill are ignored until PostKill retries aircraft release", t => {
    const sim = gauge(t, { setup: true, faultAt: "0 (>K:FLAPS_1)" });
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
        const sim = gauge(t, { setup: true, faultAt: operation });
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
    const sim = gauge(t, { setup: true, faultAt: "0 (>K:FLAPS_1)" });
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
    const sim = gauge(t, { setup: true, faultAt: "0 (>K:FLAPS_1)" });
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
