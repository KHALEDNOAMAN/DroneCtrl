// @vitest-environment jsdom
import { cleanup, fireEvent, render } from '@testing-library/react';
import { afterEach, describe, expect, it, vi } from 'vitest';
import { StartScreen } from './StartScreen';
import { FACTS } from '../config/facts';
import { flightInputEnabled } from '../input/phase';

afterEach(cleanup);

describe('StartScreen', () => {
  it('shows the three checked numbers', () => {
    const v = render(<StartScreen onFly={() => {}} onWatch={() => {}} />);
    expect(v.getByText(`${FACTS.loopHz} Hz control loop`)).toBeTruthy();
    expect(v.getByText(`${FACTS.ekfStates}-state EKF`)).toBeTruthy();
    expect(v.getByText(`${FACTS.hostTests} host tests`)).toBeTruthy();
  });
  it('starts manual flight from Fly it and the autopilot from Watch autopilot', () => {
    const onFly = vi.fn();
    const onWatch = vi.fn();
    const v = render(<StartScreen onFly={onFly} onWatch={onWatch} />);
    fireEvent.click(v.getByRole('button', { name: 'Fly it' }));
    fireEvent.click(v.getByRole('button', { name: 'Watch autopilot' }));
    expect(onFly).toHaveBeenCalledTimes(1);
    expect(onWatch).toHaveBeenCalledTimes(1);
  });
  it('links to the real-ESP32 guide', () => {
    const v = render(<StartScreen onFly={() => {}} onWatch={() => {}} />);
    expect(v.getByRole('link', { name: 'Fly it with a real ESP32' }).getAttribute('href'))
      .toBe('https://github.com/KHALEDNOAMAN/DroneCtrl/blob/main/docs/hil.md');
  });
});

describe('flightInputEnabled', () => {
  it('ignores flight keys while the start screen is up, so nothing moves behind it', () => {
    expect(flightInputEnabled('start')).toBe(false);
  });
  it('takes flight keys once flying', () => {
    expect(flightInputEnabled('flying')).toBe(true);
  });
});
