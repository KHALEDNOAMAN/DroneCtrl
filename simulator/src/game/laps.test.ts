import { describe, expect, it } from 'vitest';
import { LapTracker } from './laps';

/** Fly gates from..to in order, one every `gap` seconds, returning the last event. */
function flyGates(t: LapTracker, from: number, count: number, start: number, gap = 3) {
  let prev = from;
  let ev = null;
  for (let i = 1; i <= count; i++) {
    const next = (prev + 1) % 10;
    ev = t.gate(prev, next, start + i * gap) ?? ev;
    prev = next;
  }
  return ev;
}

describe('LapTracker', () => {
  it('counts nothing until the drone leaves the pad', () => {
    const t = new LapTracker(10);
    expect(t.gate(0, 1, 5)).toBeNull();
    expect(t.snapshot(5).lap).toBe(1);
    expect(t.snapshot(5).time).toBe(0);
  });

  it('finishing gate 10 completes the lap with its time, and the counter starts lap 2', () => {
    const t = new LapTracker(10);
    t.start(2);
    const ev = flyGates(t, 0, 10, 2); // ten gates, 3 s apart, wrapping 9 -> 0
    expect(ev).toEqual({ lap: 1, time: 30, valid: true, best: true, at: 32 });
    expect(t.snapshot(32).lap).toBe(2);
    expect(t.snapshot(35).time).toBe(3);
    expect(t.snapshot(35).best).toBe(30);
  });

  it('keeps the best lap and says when a new one beats it', () => {
    const t = new LapTracker(10);
    t.start(0);
    flyGates(t, 0, 10, 0, 3); // 30 s
    const slower = flyGates(t, 0, 10, 30, 4); // 40 s
    expect(slower).toMatchObject({ lap: 2, time: 40, best: false });
    const faster = flyGates(t, 0, 10, 70, 2); // 20 s
    expect(faster).toMatchObject({ lap: 3, time: 20, best: true });
    expect(t.snapshot(90).best).toBe(20);
  });

  it('a lap with skipped gates still ends at gate 1 but cannot set a best time', () => {
    const t = new LapTracker(10);
    t.start(0);
    flyGates(t, 0, 5, 0); // gates 1..5
    const ev = t.gate(5, 0, 20); // jumped straight to gate 1 of the next lap
    expect(ev).toMatchObject({ lap: 1, valid: false, best: false });
    expect(t.snapshot(20).best).toBeNull();
    expect(t.snapshot(20).lap).toBe(2);
  });

  it('starting again resets everything', () => {
    const t = new LapTracker(10);
    t.start(0);
    flyGates(t, 0, 10, 0);
    t.reset();
    expect(t.snapshot(100)).toMatchObject({ lap: 1, time: 0, best: null, last: null });
  });
});
