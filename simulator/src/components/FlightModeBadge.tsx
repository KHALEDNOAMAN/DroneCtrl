import React from 'react';
import { AutopilotStatus, FlightMode, GameState } from '../types';

interface Props {
  mode: FlightMode;
  /** How manual flight feels: Easy (velocity and position hold) or Pro (attitude). */
  assist: GameState['assist'];
  status: AutopilotStatus;
  windEnabled: boolean;
  cameraMode: GameState['cameraMode'];
  showPID: boolean;
  onToggleMode: () => void;
  onToggleAssist: () => void;
  onTogglePID: () => void;
  /** Badge only: the meta card and PID button live in the drawer now. */
  compact?: boolean;
}

const CAMERA_LABEL: Record<GameState['cameraMode'], string> = {
  chase: 'CHASE',
  cinematic: 'CINEMATIC',
  fpv: 'FPV',
  'top-down': 'TOP-DOWN',
};

export const FlightModeBadge: React.FC<Props> = ({
  mode,
  assist,
  status,
  windEnabled,
  cameraMode,
  showPID,
  onToggleMode,
  onToggleAssist,
  onTogglePID,
  compact = false,
}) => {
  const auto = mode === 'AUTO';

  return (
    <div className="mode-cluster">
      <button
        className={`mode-badge ${auto ? 'mode-badge--auto' : 'mode-badge--manual'}`}
        onClick={onToggleMode}
        title="Toggle autopilot (M)"
      >
        <span className="mode-dot" />
        <span className="mode-text">{auto ? 'AUTOPILOT' : 'MANUAL'}</span>
        <span className="mode-phase">{auto ? status.phase : assist === 'easy' ? 'EASY' : 'PRO'}</span>
      </button>
      <button
        className="assist-btn glass-panel"
        onClick={onToggleAssist}
        title="Easy holds speed, height and position for you. Pro is raw attitude control. (G)"
        aria-label={assist === 'easy' ? 'Switch to Pro' : 'Switch to Easy'}
      >
        {assist === 'easy' ? 'EASY' : 'PRO'}
      </button>

      {!compact && (<>
      <div className="mode-meta glass-panel">
        <div className="mode-meta-row">
          <span>CAM</span>
          <b>{CAMERA_LABEL[cameraMode]}</b>
        </div>
        <div className="mode-meta-row">
          <span>WIND</span>
          <b className={windEnabled ? 'value-warn' : ''}>{windEnabled ? 'GUSTING' : 'CALM'}</b>
        </div>
        {auto && (
          <div className="mode-meta-row">
            <span>LAP</span>
            <b>{status.lap + 1}</b>
          </div>
        )}
      </div>

      <button className="ghost-btn" onClick={onTogglePID} title="PID tuning (P)">
        {showPID ? 'Hide PID' : 'Tune PID'}
      </button>
      </>)}
    </div>
  );
};
