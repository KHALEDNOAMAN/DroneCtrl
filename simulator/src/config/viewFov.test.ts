import { describe, expect, it } from 'vitest';
import { viewFov } from './viewFov';

const hfov = (vfov: number, aspect: number) =>
  (2 * Math.atan(Math.tan((vfov * Math.PI) / 360) * aspect) * 180) / Math.PI;

describe('viewFov', () => {
  it('leaves landscape screens on the base field of view', () => {
    expect(viewFov(62, 16 / 9)).toBe(62);
    expect(viewFov(62, 1)).toBe(62);
  });
  it('widens a portrait phone toward a square screen, so the drone stays in frame', () => {
    expect(hfov(62, 412 / 915)).toBeLessThan(31); // what portrait saw before
    expect(hfov(viewFov(62, 412 / 915), 412 / 915)).toBeGreaterThan(55);
    expect(hfov(viewFov(62, 0.8), 0.8)).toBeCloseTo(62, 0);
  });
  it('never goes past 100 degrees, so a very tall window does not fisheye', () => {
    expect(viewFov(62, 0.2)).toBe(100);
  });
});
