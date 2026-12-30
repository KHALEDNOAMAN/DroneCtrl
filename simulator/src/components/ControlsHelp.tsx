import React from 'react';
import { FlightMode } from '../types';

interface Props {
  mode: FlightMode;
}

const FLIGHT_BINDINGS: [string, string][] = [
  ['Up / down', 'Space / Shift'],
  ['Forward / back', 'W / S'],
  ['Left / right', 'A / D'],
  ['Turn', 'Q / E'],
];

const SYSTEM_BINDINGS: [string, string][] = [
  ['Autopilot', 'M'],
  ['Easy / Pro', 'G'],
  ['Camera', 'C'],
  ['Wind', 'R'],
  ['PID tuning', 'P'],
  ['Hide help', 'H'],
];

export const ControlsHelp: React.FC<Props> = ({ mode }) => {
  return (
    <div className="controls-help glass-panel">
      <h4>CONTROLS</h4>

      {mode === 'AUTO' && (
        <div className="takeover-hint">Touch any stick to take over</div>
      )}

      {FLIGHT_BINDINGS.map(([action, key]) => (
        <div className="key-binding" key={action}>
          <span>{action}</span>
          <span className="key-cap">{key}</span>
        </div>
      ))}

      <p className="help-note">
        Easy: let go and the drone stops and holds its spot and height. This is
        a simulator assist on top of the same attitude controller. Pro: the
        sticks set the bank angle directly, as on the board.
      </p>

      <div className="help-divider" />

      {SYSTEM_BINDINGS.map(([action, key]) => (
        <div className="key-binding" key={action}>
          <span>{action}</span>
          <span className="key-cap">{key}</span>
        </div>
      ))}
    </div>
  );
};
