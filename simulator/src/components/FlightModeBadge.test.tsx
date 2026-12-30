// @vitest-environment jsdom
import { cleanup, fireEvent, render } from '@testing-library/react';
import { afterEach, describe, expect, it, vi } from 'vitest';
import { FlightModeBadge } from './FlightModeBadge';
import { ControlsHelp } from './ControlsHelp';

afterEach(cleanup);

const status = { engaged: false, waypointIndex: 0, lap: 0, distanceToWaypoint: 0, altitudeError: 0, targetAltitude: 0, phase: 'IDLE' as const };
const badge = (over: Partial<React.ComponentProps<typeof FlightModeBadge>> = {}) =>
  render(
    <FlightModeBadge
      mode="MANUAL"
      assist="easy"
      status={status}
      windEnabled={false}
      cameraMode="chase"
      showPID={false}
      onToggleMode={() => {}}
      onToggleAssist={() => {}}
      onTogglePID={() => {}}
      compact
      {...over}
    />,
  );

describe('FlightModeBadge', () => {
  it('shows EASY beside the mode badge in the default mode, once, not twice', () => {
    const v = badge();
    expect(v.getByRole('button', { name: /switch to pro/i }).textContent).toBe('EASY');
    expect(v.container.textContent?.match(/EASY/g)).toHaveLength(1);
  });
  it('shows PRO in attitude mode', () => {
    expect(badge({ assist: 'pro' }).getByRole('button', { name: /switch to easy/i }).textContent).toBe('PRO');
  });
  it('has its own Easy/Pro switch', () => {
    const onToggleAssist = vi.fn();
    const v = badge({ onToggleAssist });
    fireEvent.click(v.getByRole('button', { name: /switch to pro/i }));
    expect(onToggleAssist).toHaveBeenCalledTimes(1);
  });
});

describe('ControlsHelp', () => {
  it('says plainly that Easy is an assist and Pro is the controller as it is', () => {
    const t = render(<ControlsHelp mode="MANUAL" />).container.textContent ?? '';
    expect(t).toMatch(/a simulator assist on top of the same attitude controller/);
    expect(t).toMatch(/Easy \/ Pro/);
  });
});
