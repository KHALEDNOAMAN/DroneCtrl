/** Fraction of the stick radius treated as "thumb resting", so drift reads as zero. */
const DEADZONE = 0.08;

/**
 * Thumb offset from the stick centre, in screen pixels, to a stick position on
 * the unit disc. Screen y grows downward, so a drag down gives a negative y.
 */
export function stickVector(dx: number, dy: number, radius: number): { x: number; y: number } {
  let x = dx / radius;
  let y = -dy / radius;
  const len = Math.hypot(x, y);
  if (len < DEADZONE) return { x: 0, y: 0 };
  if (len > 1) {
    x /= len;
    y /= len;
  }
  return { x: x + 0, y: y + 0 }; // + 0 turns -0 into 0
}
