import { describe, expect, it } from 'vitest';
import { KeyRamp, expo, pilotAxes, proInputs } from './pilotAxes';
import { readManualInputs, ZERO_STICKS } from './manualInputs';

const ZERO = { throttle: 0, yaw: 0, forward: 0, right: 0 };

describe('KeyRamp', () => {
  it('eases a held key in over 0.2 s instead of a full step', () => {
    const r = new KeyRamp();
    expect(r.update({ w: true }, 0.1).forward).toBeCloseTo(0.5);
    expect(r.update({ w: true }, 0.1).forward).toBeCloseTo(1);
    expect(r.update({ w: true }, 0.1).forward).toBe(1);
  });
  it('eases back to centre within 0.2 s of release', () => {
    const r = new KeyRamp();
    r.update({ space: true, ' ': true }, 0.3);
    r.update({}, 0.1);
    expect(r.update({}, 0.1).throttle).toBeCloseTo(0);
  });
  it('maps every axis with the same signs as the keys', () => {
    const r = new KeyRamp();
    const a = r.update({ ' ': true, e: true, w: true, d: true }, 1);
    expect(a).toEqual({ throttle: 1, yaw: 1, forward: 1, right: 1 });
    const b = new KeyRamp().update({ shift: true, q: true, s: true, a: true }, 1);
    expect(b).toEqual({ throttle: -1, yaw: -1, forward: -1, right: -1 });
  });
  it('opposite keys cancel', () => {
    expect(new KeyRamp().update({ w: true, s: true }, 1).forward).toBe(0);
  });
});

describe('expo', () => {
  it('is soft near the centre and full at the ends', () => {
    expect(expo(0.5)).toBeCloseTo(0.36875);
    expect(expo(1)).toBe(1);
    expect(expo(-1)).toBe(-1);
    expect(expo(0)).toBe(0);
  });
});

describe('pilotAxes', () => {
  it('adds keys and sticks, with expo on the sticks, and clamps to 1', () => {
    const a = pilotAxes({ ...ZERO, forward: 1 }, { ...ZERO_STICKS, pitch: 1, roll: 0.5 });
    expect(a.forward).toBe(1);
    expect(a.right).toBeCloseTo(0.36875);
  });
});

describe('proInputs', () => {
  it('is exactly the attitude mode the sim has always had', () => {
    for (const [keys, axes] of [
      [{ w: true }, { ...ZERO, forward: 1 }],
      [{ a: true, ' ': true }, { ...ZERO, right: -1, throttle: 1 }],
      [{ e: true, shift: true }, { ...ZERO, yaw: 1, throttle: -1 }],
    ] as const) {
      expect(proInputs(axes)).toEqual(readManualInputs(keys, ZERO_STICKS));
    }
  });
});
