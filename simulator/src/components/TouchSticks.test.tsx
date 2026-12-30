// @vitest-environment jsdom
import { cleanup, fireEvent, render } from '@testing-library/react';
import { afterEach, beforeAll, describe, expect, it, vi } from 'vitest';
import { TouchSticks } from './TouchSticks';
import { Sticks, ZERO_STICKS } from '../input/manualInputs';

// jsdom has no PointerEvent, so pointer events lose clientX. A MouseEvent with
// a pointerId is enough for these handlers.
beforeAll(() => {
  if (!('PointerEvent' in window)) {
    class PointerEventShim extends MouseEvent {
      pointerId: number;
      constructor(type: string, init: PointerEventInit = {}) {
        super(type, init);
        this.pointerId = init.pointerId ?? 0;
      }
    }
    (window as unknown as { PointerEvent: unknown }).PointerEvent = PointerEventShim;
  }
});
afterEach(cleanup);

// The stick pads are 120 px across; jsdom has no layout, so give them one.
const box = { left: 0, top: 0, width: 120, height: 120, right: 120, bottom: 120, x: 0, y: 0, toJSON: () => ({}) };

function setup() {
  const sticks: Sticks = { ...ZERO_STICKS };
  const onTakeover = vi.fn();
  const view = render(<TouchSticks sticks={sticks} visible onTakeover={onTakeover} />);
  const [left, right] = view.getAllByRole('slider');
  [left, right].forEach((el) => (el.getBoundingClientRect = () => box as DOMRect));
  return { sticks, onTakeover, left, right };
}

describe('TouchSticks', () => {
  it('right stick pushed up and right sets pitch forward and roll right', () => {
    const { sticks, right } = setup();
    fireEvent.pointerDown(right, { pointerId: 1, clientX: 60, clientY: 60 });
    fireEvent.pointerMove(right, { pointerId: 1, clientX: 120, clientY: 0 });
    expect(sticks.roll).toBeGreaterThan(0.6);
    expect(sticks.pitch).toBeGreaterThan(0.6);
  });
  it('left stick up adds throttle and right yaws right', () => {
    const { sticks, left } = setup();
    fireEvent.pointerDown(left, { pointerId: 2, clientX: 60, clientY: 60 });
    fireEvent.pointerMove(left, { pointerId: 2, clientX: 120, clientY: 60 });
    expect(sticks.yaw).toBe(1);
    fireEvent.pointerMove(left, { pointerId: 2, clientX: 60, clientY: 0 });
    expect(sticks.throttle).toBe(1);
  });
  it('a thumb resting inside the deadzone does not take control from the autopilot', () => {
    const { onTakeover, right } = setup();
    fireEvent.pointerDown(right, { pointerId: 3, clientX: 60, clientY: 60 });
    fireEvent.pointerMove(right, { pointerId: 3, clientX: 62, clientY: 61 });
    expect(onTakeover).not.toHaveBeenCalled();
  });
  it('moving a stick out of its deadzone hands control to the pilot, once per touch', () => {
    const { onTakeover, right } = setup();
    fireEvent.pointerDown(right, { pointerId: 3, clientX: 60, clientY: 60 });
    fireEvent.pointerMove(right, { pointerId: 3, clientX: 100, clientY: 60 });
    fireEvent.pointerMove(right, { pointerId: 3, clientX: 110, clientY: 60 });
    expect(onTakeover).toHaveBeenCalledTimes(1);
  });
  it('centres on wherever the thumb lands, not on the drawn pad', () => {
    const { sticks, right } = setup();
    fireEvent.pointerDown(right, { pointerId: 6, clientX: 90, clientY: 60 }); // 30 px off the pad centre
    expect(sticks.roll).toBe(0);
    fireEvent.pointerMove(right, { pointerId: 6, clientX: 150, clientY: 60 }); // 60 px from the landing point
    expect(sticks.roll).toBe(1);
  });
  it('a thumb landing at the screen edge still reaches full deflection', () => {
    const { sticks, right } = setup();
    Object.assign(window, { innerWidth: 800, innerHeight: 400 });
    fireEvent.pointerDown(right, { pointerId: 7, clientX: 790, clientY: 390 }); // 10 px from two edges
    // The stick is a disc, so test each direction on its own, out to the screen edge.
    fireEvent.pointerMove(right, { pointerId: 7, clientX: 800, clientY: 340 });
    expect(sticks.roll).toBeGreaterThan(0.99);
    fireEvent.pointerMove(right, { pointerId: 7, clientX: 740, clientY: 400 });
    expect(sticks.pitch).toBeLessThan(-0.99);
  });
  it('letting go recentres that stick', () => {
    const { sticks, right } = setup();
    fireEvent.pointerDown(right, { pointerId: 4, clientX: 60, clientY: 60 });
    fireEvent.pointerMove(right, { pointerId: 4, clientX: 120, clientY: 60 });
    fireEvent.pointerUp(right, { pointerId: 4 });
    expect(sticks.roll).toBe(0);
    expect(sticks.pitch).toBe(0);
  });
  it('recentres a held stick when it is hidden mid-touch, so the drone does not keep flying on it', () => {
    const sticks: Sticks = { ...ZERO_STICKS };
    const v = render(<TouchSticks sticks={sticks} visible onTakeover={() => {}} />);
    const [left] = v.getAllByRole('slider');
    left.getBoundingClientRect = () => box as DOMRect;
    fireEvent.pointerDown(left, { pointerId: 5, clientX: 60, clientY: 60 });
    fireEvent.pointerMove(left, { pointerId: 5, clientX: 60, clientY: 10 });
    expect(sticks.throttle).toBeGreaterThan(0.6);
    v.rerender(<TouchSticks sticks={sticks} visible={false} onTakeover={() => {}} />);
    expect(sticks).toEqual(ZERO_STICKS);
  });
  it('renders nothing when hidden', () => {
    const view = render(<TouchSticks sticks={{ ...ZERO_STICKS }} visible={false} onTakeover={() => {}} />);
    expect(view.queryAllByRole('slider')).toHaveLength(0);
  });
});
