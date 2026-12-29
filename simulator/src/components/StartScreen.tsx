import React from 'react';
import { FACTS } from '../config/facts';

interface Props {
  onFly: () => void;
  onWatch: () => void;
}

const HIL_GUIDE = 'https://github.com/KHALEDNOAMAN/DroneCtrl/blob/main/docs/hil.md';

/** First thing a visitor sees: what this is, three real numbers, two ways in. */
export const StartScreen: React.FC<Props> = ({ onFly, onWatch }) => (
  <div className="start-screen">
    <div className="start-card">
      <h1 className="start-title">DroneCtrl</h1>
      <p className="start-line">
        Quadcopter flight controller. The same control code runs on an ESP32 and in this simulator.
      </p>
      <ul className="start-facts">
        <li>{`${FACTS.loopHz} Hz control loop`}</li>
        <li>{`${FACTS.ekfStates}-state EKF`}</li>
        <li>{`${FACTS.hostTests} host tests`}</li>
      </ul>
      <div className="start-actions">
        <button className="start-btn start-btn--primary" onClick={onFly}>Fly it</button>
        <button className="start-btn" onClick={onWatch}>Watch autopilot</button>
      </div>
      <a className="start-hil" href={HIL_GUIDE} target="_blank" rel="noreferrer">
        Fly it with a real ESP32
      </a>
    </div>
  </div>
);
