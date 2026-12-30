import React from 'react';
import { AutopilotStatus, GameState } from '../types';
import { LapSnapshot } from '../game/laps';

/** How long a finished lap stays announced. */
const BANNER_SECONDS = 2.5;

/** 42.34 -> "0:42.3", like a race clock. */
export function formatLapTime(t: number): string {
  const tenths = Math.round(t * 10);
  const m = Math.floor(tenths / 600);
  const s = (tenths % 600) / 10;
  return `${m}:${s < 10 ? '0' : ''}${s.toFixed(1)}`;
}

interface Props {
  gameState: GameState;
  status: AutopilotStatus;
  totalGates: number;
  laps: LapSnapshot;
  /** Simulated seconds now, the clock the laps are timed on. */
  now: number;
}

export const ScoreDisplay: React.FC<Props> = ({ gameState, status, totalGates, laps, now }) => {
  const gate = gameState.checkpointsHit;
  const last = laps.last;
  const banner = last && now - last.at < BANNER_SECONDS ? last : null;

  return (
    <div className="score-display">
      <div className="score-value">
        {String(gate + 1).padStart(2, '0')}
        <span className="score-total">/{totalGates}</span>
      </div>
      <div className="score-sub">GATE · LAP {laps.lap}</div>
      <div className="score-clock">
        {formatLapTime(laps.time)}
        {laps.best !== null && <span className="score-best"> · BEST {formatLapTime(laps.best)}</span>}
      </div>

      {banner && (
        <div className={`lap-banner${banner.best && banner.lap > 1 ? ' lap-banner--best' : ''}`} role="status">
          Lap {banner.lap} done · {banner.valid ? formatLapTime(banner.time) : 'gates skipped'}
          {banner.best && banner.lap > 1 && ' · New best'}
        </div>
      )}

      <div className="gate-pips">
        {Array.from({ length: totalGates }).map((_, i) => (
          <span
            key={i}
            className={`gate-pip ${i < gate ? 'gate-pip--done' : i === gate ? 'gate-pip--active' : ''}`}
          />
        ))}
      </div>

      {status.engaged && (
        <div className="score-range">{status.distanceToWaypoint.toFixed(0)} m to gate</div>
      )}

      {gameState.crashCount > 0 && (
        <div className="score-crash">GROUND CONTACT × {gameState.crashCount}</div>
      )}
    </div>
  );
};
