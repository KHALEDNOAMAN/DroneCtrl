/** A finished lap, as the HUD announces it. */
export interface LapEvent {
  lap: number;
  /** Seconds of simulated flight for this lap. */
  time: number;
  /** All gates flown in order. Only a valid lap can set the best time. */
  valid: boolean;
  /** This lap is the new best. */
  best: boolean;
  /** Sim time it finished at, so the HUD can show it for a moment. */
  at: number;
}

export interface LapSnapshot {
  lap: number;
  time: number;
  best: number | null;
  last: LapEvent | null;
}

/**
 * Laps the way racing games count them: the gate counter starts again each
 * lap, finishing the last gate closes the lap with its time, and the best
 * clean lap is kept. Times are simulated seconds, so a slow frame rate does
 * not make a lap look slower than it was flown.
 */
export class LapTracker {
  private started = false;
  private lap = 1;
  private lapStart = 0;
  private inOrder = 0;
  private skipped = false;
  private best: number | null = null;
  private last: LapEvent | null = null;

  constructor(private readonly gates: number) {}

  /** The clock starts when the drone first leaves the pad. */
  start(t: number) {
    if (this.started) return;
    this.started = true;
    this.lapStart = t;
  }

  get running(): boolean {
    return this.started;
  }

  reset() {
    this.started = false;
    this.lap = 1;
    this.lapStart = 0;
    this.inOrder = 0;
    this.skipped = false;
    this.best = null;
    this.last = null;
  }

  /** The target moved from gate `prev` to gate `next` (indices from 0). */
  gate(prev: number, next: number, t: number): LapEvent | null {
    if (!this.started || next === prev) return null;
    if (next === (prev + 1) % this.gates) this.inOrder++;
    else this.skipped = true;
    if (next !== 0) return null;

    // Back to the first gate: a lap is done.
    const time = t - this.lapStart;
    const valid = !this.skipped && this.inOrder === this.gates;
    const best = valid && (this.best === null || time < this.best);
    if (best) this.best = time;
    this.last = { lap: this.lap, time, valid, best, at: t };
    this.lap++;
    this.lapStart = t;
    this.inOrder = 0;
    this.skipped = false;
    return this.last;
  }

  snapshot(t: number): LapSnapshot {
    return {
      lap: this.lap,
      time: this.started ? t - this.lapStart : 0,
      best: this.best,
      last: this.last,
    };
  }
}
