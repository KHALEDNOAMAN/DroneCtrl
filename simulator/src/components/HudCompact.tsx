import React from 'react';
import { TelemetryData } from '../types';

interface Props {
  telemetry: TelemetryData | null;
  drawerOpen: boolean;
  onDetails: () => void;
}

/** The two numbers a pilot glances at, plus the way into everything else. */
export const HudCompact: React.FC<Props> = ({ telemetry, drawerOpen, onDetails }) => (
  <>
    {telemetry && (
      <div className="hud-readout glass-panel">
        <span>ALT <b>{telemetry.altitude.toFixed(1)}</b> m</span>
        <span>SPD <b>{telemetry.speed.toFixed(1)}</b> m/s</span>
      </div>
    )}
    {!drawerOpen && (
      <button className="details-btn glass-panel" onClick={onDetails} title="Telemetry, PID, hardware and controls (T)">
        Details
      </button>
    )}
  </>
);
