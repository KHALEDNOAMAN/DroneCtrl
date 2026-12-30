/**
 * Headless flight check.
 *
 * Runs the real DroneSimulator + Autopilot at a fixed timestep with no browser
 * and no renderer, and asserts the autopilot can actually fly the circuit.
 * Catches control-law regressions that are invisible until you watch the sim
 * for 30 seconds in a browser.
 *
 *   node tools/flight-check.mjs
 */
import { build } from 'esbuild';
import { Vector3 } from 'three';
import { unlinkSync } from 'node:fs';
import { fileURLToPath, pathToFileURL } from 'node:url';

const outfile = fileURLToPath(new URL('./.flight-check.bundle.mjs', import.meta.url));

await build({
  entryPoints: [fileURLToPath(new URL('../src/engine/index.ts', import.meta.url))],
  bundle: true,
  outfile,
  format: 'esm',
  platform: 'node',
});

const module = await import(pathToFileURL(outfile).href);
unlinkSync(outfile);

const {
  DroneSimulator,
  Autopilot,
  WindSystem,
  EasyAssist,
  DEFAULT_ROLL_PID,
  DEFAULT_PITCH_PID,
  DEFAULT_YAW_PID,
  CHECKPOINTS,
  PHYSICS,
} = module;

const DURATION = 120; // seconds of simulated flight
const zeroWind = new Vector3();

const wrap = (a) => {
  let x = a;
  while (x > Math.PI) x -= 2 * Math.PI;
  while (x < -Math.PI) x += 2 * Math.PI;
  return x;
};

function fly(dt) {
  const steps = Math.round(DURATION / dt);
  const engine = new DroneSimulator(DEFAULT_ROLL_PID, DEFAULT_PITCH_PID, DEFAULT_YAW_PID);
  const autopilot = new Autopilot(CHECKPOINTS);

  let groundContacts = 0;
  let maxTilt = 0;
  let maxSpeed = 0;
  let minAltitudeAirborne = Infinity;
  let headingErrorSum = 0;
  let headingSamples = 0;
  const gateTimes = [];
  let seenGates = 0;

  for (let step = 0; step < steps; step++) {
    const t = step * dt;
    const inputs = autopilot.update(engine.position, engine.velocity, engine.rotation.y, dt);
    engine.update(dt, inputs, zeroWind, 'AUTO');

    const totalGates = autopilot.lap * CHECKPOINTS.length + autopilot.waypointIndex;
    if (totalGates > seenGates) {
      seenGates = totalGates;
      gateTimes.push(t);
    }

    const tilt = Math.max(Math.abs(engine.rotation.x), Math.abs(engine.rotation.z));
    if (tilt > maxTilt) maxTilt = tilt;
    if (engine.velocity.length() > maxSpeed) maxSpeed = engine.velocity.length();

    if (t > 8) {
      if (engine.position.y < minAltitudeAirborne) minAltitudeAirborne = engine.position.y;
      if (engine.position.y <= 0.2) groundContacts++;

      // Is the nose actually pointing down the track, or is the drone
      // crabbing sideways to every gate with a frozen heading?
      const target = autopilot.target;
      const dx = target.x - engine.position.x;
      const dz = target.z - engine.position.z;
      if (Math.hypot(dx, dz) > 12) {
        headingErrorSum += Math.abs(wrap(Math.atan2(-dx, -dz) - engine.rotation.y));
        headingSamples++;
      }
    }
  }

  return {
    dt,
    gates: seenGates,
    laps: autopilot.lap,
    lapTime: autopilot.lap > 0 ? gateTimes[CHECKPOINTS.length - 1] : null,
    maxTiltDeg: (maxTilt * 180) / Math.PI,
    maxSpeed,
    minAltitude: minAltitudeAirborne,
    groundContacts,
    meanHeadingErrorDeg: headingSamples
      ? ((headingErrorSum / headingSamples) * 180) / Math.PI
      : NaN,
  };
}


/**
 * The pilot takes over mid-circuit, flies the drone off the route, and hands
 * it back. The autopilot has to pick the route up from wherever the drone now
 * is and keep lapping, without a reset to gate 0 or a trip into the ground.
 */
function flyTakeoverAndResume(dt) {
  const engine = new DroneSimulator(DEFAULT_ROLL_PID, DEFAULT_PITCH_PID, DEFAULT_YAW_PID);
  const autopilot = new Autopilot(CHECKPOINTS);
  const hover = (PHYSICS.mass * PHYSICS.gravity) / 4;
  const AUTO_FIRST = 25, MANUAL = 6, AFTER = 75;
  let t = 0;
  const run = (seconds, inputsFor, mode) => {
    for (let i = 0, n = Math.round(seconds / dt); i < n; i++, t += dt) {
      engine.update(dt, inputsFor(), zeroWind, mode);
    }
  };
  run(AUTO_FIRST, () => autopilot.update(engine.position, engine.velocity, engine.rotation.y, dt), 'AUTO');
  autopilot.disengage();
  const gatesBefore = autopilot.lap * CHECKPOINTS.length + autopilot.waypointIndex;
  // Pilot input: bank right and pitch forward with extra throttle to hold height, off the route.
  run(MANUAL, () => ({ throttle: hover * 1.12, roll: -0.25, pitch: -0.25, yaw: 0.6 }), 'MANUAL');
  const offRoute = engine.position.clone();
  autopilot.resume(engine.position);
  const lapsAtResume = autopilot.lap;
  let groundContacts = 0;
  const startGates = autopilot.lap * CHECKPOINTS.length + autopilot.waypointIndex;
  for (let i = 0, n = Math.round(AFTER / dt); i < n; i++, t += dt) {
    const inputs = autopilot.update(engine.position, engine.velocity, engine.rotation.y, dt);
    engine.update(dt, inputs, zeroWind, 'AUTO');
    if (engine.position.y <= 0.2) groundContacts++;
  }
  const endGates = autopilot.lap * CHECKPOINTS.length + autopilot.waypointIndex;
  return { gatesBefore, lapsAtResume, gatesAfterResume: endGates - startGates, groundContacts, offRoute };
}

/**
 * Easy mode, the way a first-time visitor flies it: take off on the throttle,
 * dash forward in a gusty wind, let go, then hand back to the autopilot.
 */
function flyEasy(dt) {
  const engine = new DroneSimulator(DEFAULT_ROLL_PID, DEFAULT_PITCH_PID, DEFAULT_YAW_PID);
  const easy = new EasyAssist();
  const autopilot = new Autopilot(CHECKPOINTS);
  const wind = new WindSystem();
  wind.setIntensity(1);
  easy.reset(engine.position);
  let t = 0;
  const none = { throttle: 0, yaw: 0, forward: 0, right: 0 };
  const run = (axes, seconds, each) => {
    for (let i = 0; i < Math.round(seconds / dt); i++) {
      engine.update(dt, easy.update(axes, engine.position, engine.velocity, engine.rotation.y, dt, engine.rotation), wind.getWindForce(t), 'MANUAL');
      t += dt;
      each?.();
    }
  };
  run({ ...none, throttle: 1 }, 2.5);
  const climbedTo = engine.position.y;
  run({ ...none, forward: 1 }, 3);
  const dashSpeed = Math.hypot(engine.velocity.x, engine.velocity.z);
  const releaseAlt = engine.position.y;
  let worstAlt = 0;
  // Gusts keep a held drone swaying, as a real one does, so "stopped" means it
  // got under 0.5 m/s at some point in the 3 s after letting go.
  let stopAt = null;
  let tRel = 0;
  run(none, 4, () => {
    tRel += dt;
    worstAlt = Math.max(worstAlt, Math.abs(engine.position.y - releaseAlt));
    if (stopAt === null && Math.hypot(engine.velocity.x, engine.velocity.z) < 0.5) stopAt = tRel;
  });
  const held = engine.position.clone();
  let sway = 0;
  run(none, 6, () => (sway = Math.max(sway, Math.hypot(engine.position.x - held.x, engine.position.z - held.z))));
  const drift = sway; // worst distance from where it stood, not just where it ended

  autopilot.resume(engine.position);
  let contacts = 0;
  const start = autopilot.lap * CHECKPOINTS.length + autopilot.waypointIndex;
  for (let i = 0; i < Math.round(60 / dt); i++) {
    engine.update(dt, autopilot.update(engine.position, engine.velocity, engine.rotation.y, dt), zeroWind, 'AUTO');
    if (engine.position.y <= 0.2) contacts++;
  }
  const gatesAfter = autopilot.lap * CHECKPOINTS.length + autopilot.waypointIndex - start;
  return { climbedTo, dashSpeed, stopAt, worstAlt, drift, gatesAfter, contacts };
}

const failures = [];

// Primary run at the rate the browser uses.
const main = fly(1 / 120);

console.log('--- DroneCtrl flight check ---');
console.log(`simulated        ${DURATION}s at 120 Hz`);
console.log(`gates captured   ${main.gates}`);
console.log(`laps completed   ${main.laps}`);
console.log(`first lap time   ${main.lapTime ? main.lapTime.toFixed(1) + 's' : 'n/a'}`);
console.log(`max tilt         ${main.maxTiltDeg.toFixed(1)} deg`);
console.log(`max speed        ${main.maxSpeed.toFixed(1)} m/s`);
console.log(`min altitude     ${main.minAltitude.toFixed(2)} m (after takeoff)`);
console.log(`ground contacts  ${main.groundContacts}`);
console.log(`mean hdg error   ${main.meanHeadingErrorDeg.toFixed(1)} deg`);

if (main.laps < 2) failures.push(`expected at least 2 laps in ${DURATION}s, flew ${main.laps}`);
if (main.groundContacts > 0) failures.push(`touched the ground ${main.groundContacts} times mid-mission`);
if (main.maxTiltDeg > 63) failures.push(`tilt exceeded 63 deg (${main.maxTiltDeg.toFixed(0)})`);
if (main.maxSpeed > 30) failures.push(`speed ran away to ${main.maxSpeed.toFixed(1)} m/s`);
if (!(main.meanHeadingErrorDeg < 30)) {
  failures.push(`nose is not tracking the route: mean heading error ${main.meanHeadingErrorDeg.toFixed(0)} deg`);
}

// The physics must not depend on the timestep. Halving it should not change
// the outcome in any way a pilot would notice.
const half = fly(1 / 240);
console.log(`\n240 Hz rerun     ${half.laps} laps, ${half.gates} gates, max tilt ${half.maxTiltDeg.toFixed(1)} deg`);
if (Math.abs(half.gates - main.gates) > 2) {
  failures.push(`timestep dependent: ${main.gates} gates at 120 Hz vs ${half.gates} at 240 Hz`);
}

const resumed = flyTakeoverAndResume(1 / 120);
console.log(`\ntakeover+resume  ${resumed.gatesAfterResume} gates in 75s after hand-back, ${resumed.groundContacts} ground contacts, handed back at y=${resumed.offRoute.y.toFixed(1)} m`);
if (resumed.gatesAfterResume < CHECKPOINTS.length) {
  failures.push(`after a manual takeover the autopilot flew only ${resumed.gatesAfterResume} gates in 75s, less than a lap`);
}
if (resumed.offRoute.y < 3) failures.push(`scenario invalid: the scripted pilot left the drone at ${resumed.offRoute.y.toFixed(1)} m, not in the air`);
if (resumed.groundContacts > 0) failures.push(`after a manual takeover the drone touched the ground ${resumed.groundContacts} times`);
if (resumed.lapsAtResume < Math.floor(resumed.gatesBefore / CHECKPOINTS.length)) {
  failures.push('handing control back reset the lap count');
}

const e = flyEasy(1 / 120);
console.log(`\neasy mode        climbed to ${e.climbedTo.toFixed(1)} m, dash ${e.dashSpeed.toFixed(1)} m/s, under 0.5 m/s ${e.stopAt === null ? 'never' : e.stopAt.toFixed(1) + ' s'} after letting go, height held to ${e.worstAlt.toFixed(2)} m, strayed at most ${e.drift.toFixed(2)} m in 6 s of gusts, then ${e.gatesAfter} gates on autopilot`);
if (e.climbedTo < 5) failures.push(`easy: full throttle for 2.5 s only reached ${e.climbedTo.toFixed(1)} m`);
if (e.dashSpeed < 5) failures.push(`easy: full forward for 3 s only reached ${e.dashSpeed.toFixed(1)} m/s`);
if (e.stopAt === null || e.stopAt > 3) failures.push(`easy: did not brake under 0.5 m/s within 3 s of letting go`);
if (e.worstAlt > 0.8) failures.push(`easy: height wandered ${e.worstAlt.toFixed(2)} m after letting go`);
if (e.drift > 1.5) failures.push(`easy: drifted ${e.drift.toFixed(2)} m from the hold point in wind`);
if (e.gatesAfter < 5 || e.contacts > 0) failures.push(`easy: hand-back to autopilot flew ${e.gatesAfter} gates in 60 s with ${e.contacts} ground contacts`);

if (failures.length) {
  console.error('\nFAIL');
  failures.forEach(f => console.error('  - ' + f));
  process.exit(1);
}

console.log('\nPASS');
