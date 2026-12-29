const MAX_FOV = 100;

/**
 * Vertical field of view for a screen shape. A portrait phone with the
 * landscape fov sees a sliver of the world and the chase camera cuts the drone
 * off at the edge, so portrait widens toward what a square screen sees, up to
 * MAX_FOV.
 */
export function viewFov(baseFov: number, aspect: number): number {
  if (aspect >= 1) return baseFov;
  const half = Math.tan((baseFov * Math.PI) / 360);
  const v = (2 * Math.atan(half / aspect) * 180) / Math.PI;
  return Math.min(v, MAX_FOV);
}
