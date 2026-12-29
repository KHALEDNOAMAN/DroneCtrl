import { describe, expect, it } from 'vitest';
import { stickVector } from './stickMath';

describe('stickVector', () => {
  it('is centred with the thumb on the centre', () => {
    expect(stickVector(0, 0, 60)).toEqual({ x: 0, y: 0 });
  });
  it('ignores a small drift inside the deadzone', () => {
    expect(stickVector(3, 0, 60)).toEqual({ x: 0, y: 0 });
  });
  it('clamps a drag past the rim to full deflection', () => {
    expect(stickVector(120, 0, 60)).toEqual({ x: 1, y: 0 });
  });
  it('turns a drag down the screen into a negative y', () => {
    expect(stickVector(0, 60, 60).y).toBe(-1);
  });
  it('keeps a diagonal on the unit circle', () => {
    const v = stickVector(60, 60, 60);
    expect(Math.hypot(v.x, v.y)).toBeCloseTo(1, 9);
  });
});
