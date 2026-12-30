import { ControlInputs } from '../types';
import { keyAxes, proInputs } from './pilotAxes';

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

const DEADZONE = 0.08;
const clamp1 = (v: number) => Math.max(-1, Math.min(1, v));

/** Manual flight in Pro mode: keys and sticks add per axis, then clamp. */
export function readManualInputs(keys: Record<string, boolean>, sticks: Sticks): ControlInputs {
  const k = keyAxes(keys);
  return proInputs({
    throttle: clamp1(k.throttle + sticks.throttle),
    yaw: clamp1(k.yaw + sticks.yaw),
    forward: clamp1(k.forward + sticks.pitch),
    right: clamp1(k.right + sticks.roll),
  });
}

/** True when a thumb is deliberately on a stick, so the autopilot should stand down. */
export function sticksActive(s: Sticks): boolean {
  return [s.throttle, s.yaw, s.pitch, s.roll].some((v) => Math.abs(v) > DEADZONE);
}
