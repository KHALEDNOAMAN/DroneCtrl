import { ControlInputs } from '../types';
import { HOVER_THRUST_PER_MOTOR } from '../utils/constants';
import type { Sticks } from './manualInputs';

/**
 * What the pilot is asking for, each axis in [-1, 1], before any flight mode
 * reads it. forward +1 is W (nose down), right +1 is D, yaw +1 is E, throttle
 * +1 is Space.
 */
export interface Axes {
  throttle: number;
  yaw: number;
  forward: number;
  right: number;
}

/** A held key reaches full deflection in this long, and recentres as fast. */
const RAMP_TIME = 0.2; // s
/** Share of the cubic term: softer near the centre, full travel at the ends. */
const EXPO = 0.35;

// The ranges the keyboard has always used in attitude (Pro) mode.
const THROTTLE_RANGE = 2.2;
const ATTITUDE_RANGE = 0.45;
const YAW_RANGE = 1.5;

const clamp1 = (v: number) => Math.max(-1, Math.min(1, v));
const axis = (pos: boolean | undefined, neg: boolean | undefined) => (pos ? 1 : 0) - (neg ? 1 : 0);

/** Raw key directions, no ramp. */
export function keyAxes(keys: Record<string, boolean>): Axes {
  return {
    throttle: axis(keys[' '], keys['shift']),
    yaw: axis(keys['e'], keys['q']),
    forward: axis(keys['w'], keys['s']),
    right: axis(keys['d'], keys['a']),
  };
}

/**
 * Keys are all or nothing, which hits the airframe with a step every press.
 * This eases each axis toward the key's direction at a fixed rate.
 */
export class KeyRamp {
  private a: Axes = { throttle: 0, yaw: 0, forward: 0, right: 0 };

  update(keys: Record<string, boolean>, dt: number): Axes {
    const want = keyAxes(keys);
    const step = dt / RAMP_TIME;
    for (const k of Object.keys(this.a) as (keyof Axes)[]) {
      const d = want[k] - this.a[k];
      this.a[k] += Math.max(-step, Math.min(step, d));
      if (Math.abs(this.a[k] - want[k]) < 1e-9) this.a[k] = want[k];
    }
    return { ...this.a };
  }

  reset() {
    this.a = { throttle: 0, yaw: 0, forward: 0, right: 0 };
  }
}

/** Stick response curve: gentle near the centre for fine corrections. */
export function expo(x: number): number {
  return (1 - EXPO) * x + EXPO * x * x * x;
}

/** Keys (already ramped) plus sticks (with expo), clamped per axis. */
export function pilotAxes(keys: Axes, sticks: Sticks): Axes {
  return {
    throttle: clamp1(keys.throttle + expo(sticks.throttle)),
    yaw: clamp1(keys.yaw + expo(sticks.yaw)),
    forward: clamp1(keys.forward + expo(sticks.pitch)),
    right: clamp1(keys.right + expo(sticks.roll)),
  };
}

/**
 * Pro (attitude) mode: sticks are bank angles, throttle is thrust around
 * hover. This is the mapping the simulator has always flown.
 */
export function proInputs(a: Axes): ControlInputs {
  return {
    throttle: HOVER_THRUST_PER_MOTOR + a.throttle * THROTTLE_RANGE,
    // W is nose down, which the engine takes as negative pitch.
    pitch: (0 - a.forward) * ATTITUDE_RANGE,
    // A rolls left, which the engine takes as positive roll.
    roll: (0 - a.right) * ATTITUDE_RANGE,
    yaw: (0 - a.yaw) * YAW_RANGE, // 0 - x, not -x: no negative zero
  };
}
