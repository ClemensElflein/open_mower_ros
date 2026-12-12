// Exercise the pinned app's schemas, generated RPCs and browser joystick frames.
import assert from 'node:assert/strict';
import {execFileSync} from 'node:child_process';
import {readFileSync} from 'node:fs';
import {createRequire} from 'node:module';
import {dirname, resolve} from 'node:path';
import {runInNewContext} from 'node:vm';

/** Application source directory and JSON capture from the gateway wire test. */
const [checkout, fixture] = process.argv.slice(2);
if (!checkout || !fixture) throw new Error('Usage: node test-modern-app.mjs APP_CHECKOUT MQTT_JSON_FIXTURE');
/** Absolute root used to resolve application imports. */
const source = resolve(checkout);
/** Application commit qualified against the captured MQTT payloads. */
const expected = '8b4ac09da47f91e5d99322027e734b391f84f8b8';
assert.equal(execFileSync('git', ['-C', source, 'rev-parse', 'HEAD'], {encoding: 'utf8'}).trim(), expected);
/** Resolve build dependencies from the pinned application checkout. */
const requireFromApp = createRequire(resolve(source, 'package.json'));
/** Use the application's own bundler for both test environments. */
const {build} = requireFromApp('esbuild');

/** Bundle a TypeScript entry point in memory and import it as an ES module. */
async function loadSource(file) {
  const {outputFiles} = await build({absWorkingDir: source, entryPoints: [file], bundle: true,
    platform: 'node', format: 'esm', write: false});
  return import('data:text/javascript;base64,' + Buffer.from(outputFiles[0].contents).toString('base64'));
}

/** Generated client that supplies the application's simulator methods. */
const {OpenMowerRpc} = await loadSource('src/lib/rpc.ts');
/** Runtime decoders used by the app for the three captured documents. */
const {stateSchema, simStateSchema, mapSchema} = await loadSource('src/stores/schemas.ts');
/** Gateway messages and binary joystick frames expected by the app. */
const samples = JSON.parse(readFileSync(fixture, 'utf8'));
assert.equal(stateSchema.parse(samples.robot_state).battery_percentage, 75);
assert.equal(stateSchema.parse(samples.robot_state).gps_percentage, 50);
assert.equal(mapSchema.parse(samples.map).docking_stations[0].id, 'dock');
assert.equal(simStateSchema.parse(samples.sim_state).battery_volts, 24.5);
assert.equal(samples.sensors.find(sensor => sensor.sensor_id === 'om_v_charge').unit, 'V');
/** Published method names and arguments in transmission order. */
const requests = [];
/** Application client connected to an in-memory MQTT publisher. */
const rpc = new OpenMowerRpc({
  /** Capture the request and asynchronously return the recorded simulator state. */
  publish(topic, payload) {
    assert.equal(topic, 'garden/rpc/request');
    const req = JSON.parse(payload);
    requests.push([req.method, req.params]);
    queueMicrotask(() => rpc._handleResponse(JSON.stringify({jsonrpc: '2.0', id: req.id, result: samples.sim_state})));
  }
}, 'garden/');
for (const result of await Promise.all([
  rpc.sim.battery.set({volts: 24.5}), rpc.sim.dock.move(), rpc.sim.displace({dx: 1.0, dheading: 0.3}),
  rpc.sim.twist.set({enabled: false}),
])) assert.equal(simStateSchema.parse(result).battery_volts, 24.5);
assert.deepEqual(requests, [
  ['sim.battery.set', {volts: 24.5}], ['sim.dock.move', undefined],
  ['sim.displace', {dx: 1.0, dheading: 0.3}], ['sim.twist.set', {enabled: false}],
]);

/** TypeScript module that encodes joystick commands in the browser. */
const mowerStore = resolve(source, 'src/stores/mowersStore.ts');
/** In-memory browser bundle with the mower class exposed for this test. */
const {outputFiles} = await build({
  absWorkingDir: source,
  stdin: {contents: readFileSync(mowerStore, 'utf8') + '\nexport {Mower};',
    sourcefile: mowerStore, resolveDir: dirname(mowerStore), loader: 'ts'},
  bundle: true, platform: 'browser', format: 'iife', globalName: 'app', write: false,
  plugins: [{
    name: 'mqtt-fixture',
    /** Substitute an empty MQTT module so the test uses its local publisher. */
    setup(builder) {
      builder.onResolve({filter: /^mqtt$/}, () => ({path: 'mqtt', namespace: 'fixture'}));
      builder.onLoad({filter: /^mqtt$/, namespace: 'fixture'}, () => ({contents: 'export default {};'}));
    },
  }],
});
// Use the browser Buffer polyfill so BSON does not allocate from Node's shared pool.
/** Browser byte buffer used to reproduce the app's BSON encoding. */
const {Buffer: browserBuffer} = requireFromApp('next/dist/compiled/buffer');
/** Globals supplied to the isolated browser bundle. */
const browser = {Buffer: browserBuffer, TextDecoder, TextEncoder, URL, crypto, console};
runInNewContext(outputFiles[0].text, browser);
/** Captured MQTT topics and hexadecimal payloads for byte-level comparison. */
const joystickFrames = [];
/** Publish the same joystick samples as the ROS gateway fixture. */
const mower = new browser.app.Mower({mqtt_prefix: 'garden/'}, {
  /** Record the exact bytes that the browser would send to the broker. */
  publish(topic, payload) { joystickFrames.push({topic, hex: payload.toString('hex')}); },
});
mower.publishTeleop(0, 0);
mower.publishTeleop(0.5, -0.75);
mower.publishTeleop(1, -1);
assert.deepEqual(joystickFrames, samples.teleop);
console.log('Modern MQTT data, simulator RPCs and browser joystick frames passed against the pinned app source.');
