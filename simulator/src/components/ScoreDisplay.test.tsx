// @vitest-environment jsdom
import { cleanup, render } from '@testing-library/react';
import { afterEach, describe, expect, it } from 'vitest';
import { ScoreDisplay, formatLapTime } from './ScoreDisplay';
import { LapSnapshot } from '../game/laps';

afterEach(cleanup);

const status = { engaged: false, waypointIndex: 0, lap: 0, distanceToWaypoint: 0, altitudeError: 0, targetAltitude: 0, phase: 'IDLE' as const };
const gs = { checkpointsHit: 0, crashCount: 0 } as never;
const show = (laps: LapSnapshot, now: number) =>
  render(<ScoreDisplay gameState={gs} status={status} totalGates={10} laps={laps} now={now} />).container.textContent ?? '';

describe('formatLapTime', () => {
  it('reads like a race clock', () => {
    expect(formatLapTime(42.34)).toBe('0:42.3');
    expect(formatLapTime(65.06)).toBe('1:05.1');
  });
});

describe('ScoreDisplay laps', () => {
  it('shows the lap from the lap tracker and the running lap time', () => {
    const t = show({ lap: 2, time: 12.4, best: 42.3, last: null }, 50);
    expect(t).toMatch(/LAP 2/);
    expect(t).toMatch(/0:12\.4/);
    expect(t).toMatch(/BEST 0:42\.3/);
  });
  it('announces a finished lap for a moment, then hides it', () => {
    const last = { lap: 1, time: 42.3, valid: true, best: true, at: 100 };
    expect(show({ lap: 2, time: 1, best: 42.3, last }, 101)).toMatch(/Lap 1 done · 0:42\.3/);
    expect(show({ lap: 2, time: 4, best: 42.3, last }, 104)).not.toMatch(/Lap 1 done/);
  });
  it('calls out a new best after the first lap', () => {
    const last = { lap: 3, time: 38, valid: true, best: true, at: 100 };
    expect(show({ lap: 4, time: 1, best: 38, last }, 101)).toMatch(/New best/);
  });
  it('says when gates were skipped instead of giving a time', () => {
    const last = { lap: 2, time: 20, valid: false, best: false, at: 100 };
    const t = show({ lap: 3, time: 1, best: 40, last }, 101);
    expect(t).toMatch(/Lap 2 done · gates skipped/);
  });
});
