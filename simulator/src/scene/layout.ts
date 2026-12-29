import { Vector3 } from 'three';

export interface TreeSpot {
  x: number;
  z: number;
  scale: number;
  /** 0..1, picks a shade so the forest is not one flat green. */
  shade: number;
  /** Rotation about the trunk, so identical meshes do not line up. */
  turn: number;
}

const GOLDEN_ANGLE = 2.39996;
const LAUNCH_CLEARANCE = 18;

/**
 * Trees on a golden-angle spiral: deterministic, evenly spread, and kept out
 * of the flight corridor (three gate radii around every gate) and off the pad.
 */
export function forestLayout(count: number, gates: Vector3[], gateRadius: number): TreeSpot[] {
  const clear = gateRadius * 3;
  const out: TreeSpot[] = [];
  for (let i = 0; out.length < count; i++) {
    const r = 22 + Math.sqrt(i) * 9.5;
    const x = Math.cos(i * GOLDEN_ANGLE) * r;
    const z = Math.sin(i * GOLDEN_ANGLE) * r;
    if (Math.hypot(x, z) < LAUNCH_CLEARANCE) continue;
    if (gates.some((g) => Math.hypot(x - g.x, z - g.z) < clear)) continue;
    out.push({ x, z, scale: 0.7 + ((i * 37) % 100) / 140, shade: ((i * 53) % 100) / 100, turn: (i * 1.7) % (Math.PI * 2) });
  }
  return out;
}

/** Grass tufts scattered near the course, where the camera sees them up close. */
export function grassLayout(count: number): { x: number; z: number; scale: number; turn: number }[] {
  const out = [];
  for (let i = 0; i < count; i++) {
    const r = 4 + Math.sqrt(i) * 2.4;
    out.push({
      x: Math.cos(i * GOLDEN_ANGLE) * r,
      z: Math.sin(i * GOLDEN_ANGLE) * r,
      scale: 0.6 + ((i * 29) % 100) / 120,
      turn: (i * 2.3) % (Math.PI * 2),
    });
  }
  return out;
}
