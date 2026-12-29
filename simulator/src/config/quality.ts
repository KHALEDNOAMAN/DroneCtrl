/**
 * How much the scene draws, by device. A phone gets the same look with fewer
 * trees and none of the full-screen passes, so it stays smooth.
 */
export type Tier = 'low' | 'high';

export interface Quality {
  tier: Tier;
  treeCount: number;
  grassCount: number;
  shadows: boolean;
  bloom: boolean;
  sunShafts: boolean;
  /** Device pixel ratio range handed to the canvas. */
  dpr: [number, number];
}

export function detectTier(env: { touch: boolean; cores: number; dpr: number }): Tier {
  return env.touch || env.cores <= 4 ? 'low' : 'high';
}

export function qualityFor(tier: Tier): Quality {
  return tier === 'high'
    ? { tier, treeCount: 900, grassCount: 4000, shadows: true, bloom: true, sunShafts: true, dpr: [1, 2] }
    : { tier, treeCount: 260, grassCount: 0, shadows: false, bloom: false, sunShafts: false, dpr: [1, 1.5] };
}

/** `?tier=high` or `?tier=low` in the address forces a tier, for checking both on one machine. */
export function tierOverride(search: string): Tier | null {
  const t = new URLSearchParams(search).get('tier');
  return t === 'high' || t === 'low' ? t : null;
}

/** The tier for the browser this is running in. */
export function currentQuality(): Quality {
  const touch = typeof window !== 'undefined' && window.matchMedia?.('(pointer: coarse)').matches === true;
  const cores = typeof navigator !== 'undefined' ? navigator.hardwareConcurrency ?? 4 : 4;
  const dpr = typeof window !== 'undefined' ? window.devicePixelRatio ?? 1 : 1;
  const forced = typeof window !== 'undefined' ? tierOverride(window.location.search) : null;
  return qualityFor(forced ?? detectTier({ touch, cores, dpr }));
}
