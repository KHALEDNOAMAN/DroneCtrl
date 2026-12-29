import { ControlInputs } from '../types';
import { HOVER_THRUST_PER_MOTOR } from '../utils/constants';

/**
 * On-screen stick positions, each in [-1, 1]. Pitch +1 is the stick pushed
 * forward (nose down, like W); roll +1 is right; yaw +1 is right.
 */
export interface Sticks {
  throttle: number;
  yaw: number;
  pitch: number;
  roll: number;
}

export const ZERO_STICKS: Sticks = { throttle: 0, yaw: 0, pitch: 0, roll: 0 };

// The ranges the keyboard has always used. A stick at full deflection gives
// exactly what holding the key gives, so the tuning is the same on both.
const THROTTLE_RANGE = 2.2;
const ATTITUDE_RANGE = 0.45;
const YAW_RANGE = 1.5;
const DEADZONE = 0.08;

const clamp = (v: number, r: number) => Math.max(-r, Math.min(r, v));
const axis = (pos: boolean | undefined, neg: boolean | undefined) => (pos ? 1 : 0) - (neg ? 1 : 0);

/** Manual flight: keys and sticks add per axis, then clamp to the key range. */
export function readManualInputs(keys: Record<string, boolean>, sticks: Sticks): ControlInputs {
  const throttle = clamp((axis(keys[' '], keys['shift']) + sticks.throttle) * THROTTLE_RANGE, THROTTLE_RANGE);
  // W is nose down, which the engine takes as negative pitch.
  const pitch = clamp((axis(keys['s'], keys['w']) - sticks.pitch) * ATTITUDE_RANGE, ATTITUDE_RANGE);
  // A rolls left, which the engine takes as positive roll.
  const roll = clamp((axis(keys['a'], keys['d']) - sticks.roll) * ATTITUDE_RANGE, ATTITUDE_RANGE);
  const yaw = clamp((axis(keys['q'], keys['e']) - sticks.yaw) * YAW_RANGE, YAW_RANGE);
  return { throttle: HOVER_THRUST_PER_MOTOR + throttle, roll, pitch, yaw };
}

/** True when a thumb is deliberately on a stick, so the autopilot should stand down. */
export function sticksActive(s: Sticks): boolean {
  return [s.throttle, s.yaw, s.pitch, s.roll].some((v) => Math.abs(v) > DEADZONE);
}
