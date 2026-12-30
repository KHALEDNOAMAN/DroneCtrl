import { describe, expect, it } from 'vitest';
import { Vector3 } from 'three';
import { DroneSimulator } from './DronePhysics';
import { EasyAssist } from './EasyAssist';
import { Axes } from '../input/pilotAxes';
import { DEFAULT_PITCH_PID, DEFAULT_ROLL_PID, DEFAULT_YAW_PID, HOVER_THRUST_PER_MOTOR } from '../utils/constants';

const DT = 1 / 120;
const NONE: Axes = { throttle: 0, yaw: 0, forward: 0, right: 0 };
const CALM = new Vector3();

/** A real airframe flown by the assist, starting in a steady hover at `alt`. */
function rig(alt = 8) {
  const engine = new DroneSimulator(DEFAULT_ROLL_PID, DEFAULT_PITCH_PID, DEFAULT_YAW_PID);
  engine.position.set(0, alt, 0);
  const easy = new EasyAssist();
  easy.reset(engine.position);
  let lastThrottle = 0;
  const fly = (axes: Axes, seconds: number, wind = CALM, each?: () => void) => {
    for (let i = 0; i < Math.round(seconds / DT); i++) {
      const inputs = easy.update(axes, engine.position, engine.velocity, engine.rotation.y, DT, engine.rotation);
      lastThrottle = inputs.throttle;
      engine.update(DT, inputs, wind, 'MANUAL');
      each?.();
    }
  };
  return { engine, easy, fly, throttle: () => lastThrottle };
}

const hspeed = (v: Vector3) => Math.hypot(v.x, v.z);

describe('EasyAssist', () => {
  it('brakes to a stop within 3 s of letting go of the sticks', () => {
    const { engine, fly } = rig();
    fly({ ...NONE, forward: 1 }, 3);
    expect(hspeed(engine.velocity)).toBeGreaterThan(5);
    fly(NONE, 3);
    expect(hspeed(engine.velocity)).toBeLessThan(0.5);
  });

  it('holds its height through the whole dash and stop', () => {
    const { engine, fly } = rig();
    let worst = 0;
    const track = () => (worst = Math.max(worst, Math.abs(engine.position.y - 8)));
    fly({ ...NONE, forward: 1 }, 3, CALM, track);
    fly(NONE, 3, CALM, track);
    expect(worst).toBeLessThan(0.5);
  });

  it('climbs at about 3 m/s on full throttle, never faster', () => {
    const { engine, fly } = rig();
    let fastest = 0;
    fly({ ...NONE, throttle: 1 }, 2, CALM, () => (fastest = Math.max(fastest, engine.velocity.y)));
    expect(engine.position.y - 8).toBeGreaterThan(4);
    expect(engine.position.y - 8).toBeLessThan(7);
    expect(fastest).toBeLessThan(3.3);
  });

  it('stays near the spot it was let go at, in a steady wind', () => {
    const { engine, fly } = rig();
    fly(NONE, 10, new Vector3(3, 0, -2));
    expect(Math.hypot(engine.position.x, engine.position.z)).toBeLessThan(1.2);
  });

  it('sitting on the pad with throttle down does not wind up, and takes off at once', () => {
    const { engine, fly, throttle } = rig(0.1);
    fly({ ...NONE, throttle: -1 }, 3);
    expect(throttle()).toBeLessThanOrEqual(HOVER_THRUST_PER_MOTOR);
    fly({ ...NONE, throttle: 1 }, 1);
    expect(engine.position.y).toBeGreaterThan(1);
  });

  it('forward flies where the nose points and right flies to its right, at any heading', () => {
    for (const heading of [0, Math.PI / 2, 2.5]) {
      const { engine, fly } = rig();
      engine.rotation.y = heading;
      const nose = new Vector3(-Math.sin(heading), 0, -Math.cos(heading));
      const right = new Vector3(Math.cos(heading), 0, -Math.sin(heading));
      fly({ ...NONE, forward: 1 }, 1.5);
      const moved = engine.position.clone().setY(0);
      expect(moved.dot(nose)).toBeGreaterThan(2);
      expect(Math.abs(moved.dot(right))).toBeLessThan(0.5);
      const r = rig();
      r.engine.rotation.y = heading;
      r.fly({ ...NONE, right: 1 }, 1.5);
      expect(r.engine.position.clone().setY(0).dot(right)).toBeGreaterThan(2);
    }
  });

  it('pushing forward on the pad lifts off first instead of skimming the grass', () => {
    const { engine, fly } = rig(0.1);
    let skims = 0;
    fly({ ...NONE, forward: 1 }, 5, CALM, () => {
      if (engine.position.y <= 0.15 && Math.hypot(engine.velocity.x, engine.velocity.z) > 1) skims++;
    });
    expect(skims).toBe(0);
    expect(engine.position.y).toBeGreaterThan(1);
    expect(hspeed(engine.velocity)).toBeGreaterThan(5);
  });

  it('sits level on the pad in a side wind, and lifts off without a lurch', () => {
    const { engine, fly } = rig(0.1);
    const wind = new Vector3(4, 0, 0);
    fly(NONE, 10, wind);
    expect(Math.abs(engine.rotation.z)).toBeLessThan(0.05);
    fly({ ...NONE, throttle: -1 }, 10, wind);
    expect(Math.abs(engine.rotation.z)).toBeLessThan(0.05);
    let worst = 0;
    fly({ ...NONE, throttle: 1 }, 1, wind, () => (worst = Math.max(worst, Math.abs(engine.rotation.z), Math.abs(engine.rotation.x))));
    // Holding still against 4 N on 1.5 kg needs atan(2.7 / 9.8) = 0.27 rad of
    // lean once airborne; a lurch is anything well past that.
    expect(worst).toBeLessThan(0.4);
  });

  it('taking over mid-bank starts from the current attitude, not a snap to level', () => {
    const engine = new DroneSimulator(DEFAULT_ROLL_PID, DEFAULT_PITCH_PID, DEFAULT_YAW_PID);
    engine.position.set(0, 8, 0);
    engine.rotation.set(-0.44, 0, 0.3);
    const easy = new EasyAssist();
    easy.reset(engine.position, engine.rotation);
    const first = easy.update(NONE, engine.position, engine.velocity, 0, DT);
    expect(first.pitch).toBeCloseTo(-0.44, 1);
    expect(first.roll).toBeCloseTo(0.3, 1);
  });

  it('turns at the yaw rate the stick asks for', () => {
    const { engine, fly } = rig();
    fly({ ...NONE, yaw: 1 }, 1);
    expect(Math.abs(engine.angularVelocity.y)).toBeGreaterThan(1);
  });
});
