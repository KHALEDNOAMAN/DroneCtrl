import { describe, expect, it } from 'vitest';
import { Vector3 } from 'three';
import { forestLayout, grassLayout } from './layout';

const gates = [new Vector3(0, 8, -40), new Vector3(40, 10, -80)];

describe('forestLayout', () => {
  it('places exactly the requested number of trees', () => {
    expect(forestLayout(260, gates, 5)).toHaveLength(260);
    expect(forestLayout(900, gates, 5)).toHaveLength(900);
  });
  it('is the same on every load', () => {
    expect(forestLayout(50, gates, 5)).toEqual(forestLayout(50, gates, 5));
  });
  it('keeps every tree clear of every gate', () => {
    for (const t of forestLayout(900, gates, 5)) {
      for (const g of gates) expect(Math.hypot(t.x - g.x, t.z - g.z)).toBeGreaterThanOrEqual(15);
    }
  });
  it('keeps the launch pad clear', () => {
    for (const t of forestLayout(900, gates, 5)) expect(Math.hypot(t.x, t.z)).toBeGreaterThanOrEqual(18);
  });
});

describe('grassLayout', () => {
  it('places the requested number of tufts, none when the tier has no grass', () => {
    expect(grassLayout(4000)).toHaveLength(4000);
    expect(grassLayout(0)).toHaveLength(0);
  });
});
