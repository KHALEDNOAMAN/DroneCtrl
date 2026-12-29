// @vitest-environment jsdom
import { cleanup, fireEvent, render } from '@testing-library/react';
import { afterEach, describe, expect, it, vi } from 'vitest';
import { Drawer, DrawerSection } from './Drawer';
import { HilPanel } from './HilPanel';
import { HilController } from '../hil/HilController';

afterEach(cleanup);

const sections = (hil = <div>hil</div>): Record<DrawerSection, React.ReactNode> => ({
  telemetry: <div>telemetry body</div>,
  pid: <div>pid body</div>,
  hil,
  help: <div>help body</div>,
});

describe('Drawer', () => {
  it('shows all four sections as tabs when open', () => {
    const v = render(<Drawer open section="telemetry" onSection={() => {}} onClose={() => {}} sections={sections()} />);
    for (const name of ['Telemetry', 'PID tuning', 'Hardware in the loop', 'Controls']) {
      expect(v.getByRole('tab', { name })).toBeTruthy();
    }
    expect(v.getByText('telemetry body')).toBeTruthy();
  });
  it('shows nothing when closed', () => {
    const v = render(<Drawer open={false} section="telemetry" onSection={() => {}} onClose={() => {}} sections={sections()} />);
    expect(v.queryByRole('dialog')).toBeNull();
  });
  it('switches section from a tab and closes from the close button', () => {
    const onSection = vi.fn();
    const onClose = vi.fn();
    const v = render(<Drawer open section="telemetry" onSection={onSection} onClose={onClose} sections={sections()} />);
    fireEvent.click(v.getByRole('tab', { name: 'PID tuning' }));
    expect(onSection).toHaveBeenCalledWith('pid');
    fireEvent.click(v.getByRole('button', { name: 'Close' }));
    expect(onClose).toHaveBeenCalled();
  });
  it('keeps the HIL section on browsers without WebSerial, with the note that says why', () => {
    const hil = new HilController({});
    const v = render(
      <Drawer open section="hil" onSection={() => {}} onClose={() => {}} sections={sections(<HilPanel hil={hil} />)} />,
    );
    expect(v.getByText(/Needs WebSerial/)).toBeTruthy();
  });
});
