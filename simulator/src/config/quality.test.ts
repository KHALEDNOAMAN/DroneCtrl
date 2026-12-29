import { describe, expect, it } from 'vitest';
import { detectTier, qualityFor, tierOverride } from './quality';

describe('detectTier', () => {
  it('treats any touch device as low tier', () => {
    expect(detectTier({ touch: true, cores: 8, dpr: 3 })).toBe('low');
  });
  it('treats a machine with few cores as low tier', () => {
    expect(detectTier({ touch: false, cores: 2, dpr: 1 })).toBe('low');
  });
  it('treats a desktop with enough cores as high tier', () => {
    expect(detectTier({ touch: false, cores: 8, dpr: 1 })).toBe('high');
  });
});

describe('qualityFor', () => {
  it('turns heavy effects off and caps the forest on low tier', () => {
    const low = qualityFor('low');
    expect(low).toMatchObject({ tier: 'low', shadows: false, bloom: false, sunShafts: false });
    expect(low.treeCount).toBeLessThanOrEqual(300);
    expect(low.dpr[1]).toBeLessThanOrEqual(1.5);
  });
  it('keeps every effect on high tier', () => {
    expect(qualityFor('high')).toMatchObject({ tier: 'high', shadows: true, bloom: true, sunShafts: true });
  });
});

describe('tierOverride', () => {
  it('reads ?tier=high or ?tier=low from the address', () => {
    expect(tierOverride('?tier=high')).toBe('high');
    expect(tierOverride('?x=1&tier=low')).toBe('low');
  });
  it('ignores anything else', () => {
    expect(tierOverride('')).toBeNull();
    expect(tierOverride('?tier=ultra')).toBeNull();
  });
});
