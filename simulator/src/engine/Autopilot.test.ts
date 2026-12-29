import { describe, expect, it } from 'vitest';
import { Vector3 } from 'three';
import { Autopilot } from './Autopilot';

const route = [new Vector3(0, 8, -40), new Vector3(40, 10, -80), new Vector3(80, 10, -40)];

describe('Autopilot.resume', () => {
  it('heads for the nearest gate when the drone has not reached it yet', () => {
    const ap = new Autopilot(route);
    ap.resume(new Vector3(0, 8, -30));
    expect(ap.waypointIndex).toBe(0);
  });
  it('heads for the next gate when the drone is already past the nearest one', () => {
    const ap = new Autopilot(route);
    ap.resume(new Vector3(8, 8, -48)); // just beyond gate 0, on the leg to gate 1
    expect(ap.waypointIndex).toBe(1);
  });
  it('keeps the lap count', () => {
    const ap = new Autopilot(route);
    ap.lap = 2;
    ap.resume(new Vector3(8, 8, -48));
    expect(ap.lap).toBe(2);
  });
  it('wraps past the last gate to the first, counting the lap', () => {
    const ap = new Autopilot(route);
    ap.lap = 1;
    ap.resume(new Vector3(72, 10, -32)); // beyond the last gate, heading back to gate 0
    expect(ap.waypointIndex).toBe(0);
    expect(ap.lap).toBe(2);
  });
});
