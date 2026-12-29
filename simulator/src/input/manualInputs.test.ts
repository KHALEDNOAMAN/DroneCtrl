import { describe, expect, it } from 'vitest';
import { readManualInputs, sticksActive, ZERO_STICKS } from './manualInputs';
import { HOVER_THRUST_PER_MOTOR as H } from '../utils/constants';

describe('readManualInputs', () => {
  it('holds hover with nothing pressed', () => {
    expect(readManualInputs({}, ZERO_STICKS)).toEqual({ throttle: H, roll: 0, pitch: 0, yaw: 0 });
  });
  it('maps keys to the same magnitudes as before', () => {
    expect(readManualInputs({ ' ': true, w: true, a: true, q: true }, ZERO_STICKS))
      .toEqual({ throttle: H + 2.2, roll: 0.45, pitch: -0.45, yaw: 1.5 });
    expect(readManualInputs({ shift: true, s: true, d: true, e: true }, ZERO_STICKS))
      .toEqual({ throttle: H - 2.2, roll: -0.45, pitch: 0.45, yaw: -1.5 });
  });
  it('scales sticks proportionally, forward stick pitching nose down like W', () => {
    const out = readManualInputs({}, { throttle: 0.5, yaw: -1, pitch: 1, roll: -0.5 });
    expect(out.throttle).toBeCloseTo(H + 1.1, 10);
    expect(out.roll).toBeCloseTo(0.225, 10); // stick left rolls left, like A
    expect(out.pitch).toBeCloseTo(-0.45, 10);
    expect(out.yaw).toBeCloseTo(1.5, 10); // stick left yaws left, like Q
  });
  it('adds key and stick on one axis, then clamps to the key range', () => {
    expect(readManualInputs({ w: true }, { ...ZERO_STICKS, pitch: 1 }).pitch).toBe(-0.45);
    expect(readManualInputs({ ' ': true }, { ...ZERO_STICKS, throttle: 1 }).throttle).toBe(H + 2.2);
  });
});

describe('sticksActive', () => {
  it('ignores a resting thumb inside the deadzone', () => {
    expect(sticksActive({ ...ZERO_STICKS, roll: 0.05 })).toBe(false);
  });
  it('counts a deliberate push as the pilot taking over', () => {
    expect(sticksActive({ ...ZERO_STICKS, roll: 0.2 })).toBe(true);
  });
});
