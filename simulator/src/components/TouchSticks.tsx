import React, { useEffect, useRef, useState } from 'react';
import { Sticks } from '../input/manualInputs';
import { stickVector } from '../input/stickMath';

interface Props {
  /** Written in place; the physics step reads it every tick. */
  sticks: Sticks;
  visible: boolean;
  /** A thumb landed on a stick: the pilot is flying now. */
  onTakeover: () => void;
}

type Side = 'left' | 'right';

/**
 * Two thumb sticks for phones. Left: throttle (up) and yaw. Right: pitch (up is
 * nose down, like W) and roll. Releasing a stick recentres it.
 */
export const TouchSticks: React.FC<Props> = ({ sticks, visible, onTakeover }) => {
  const [knobs, setKnobs] = useState<Record<Side, { x: number; y: number }>>({
    left: { x: 0, y: 0 },
    right: { x: 0, y: 0 },
  });
  const active = useRef<Record<Side, number | null>>({ left: null, right: null });
  const tookOver = useRef<Record<Side, boolean>>({ left: false, right: false });

  // Hidden or unmounted mid-touch, the pointerup never arrives: recentre both
  // sticks here, or the drone would keep flying on the last stick position.
  useEffect(() => {
    if (visible) return;
    sticks.throttle = 0;
    sticks.yaw = 0;
    sticks.pitch = 0;
    sticks.roll = 0;
    active.current = { left: null, right: null };
    setKnobs({ left: { x: 0, y: 0 }, right: { x: 0, y: 0 } });
  }, [visible, sticks]);
  useEffect(
    () => () => {
      sticks.throttle = 0;
      sticks.yaw = 0;
      sticks.pitch = 0;
      sticks.roll = 0;
    },
    [sticks],
  );

  if (!visible) return null;

  const write = (side: Side, v: { x: number; y: number }) => {
    if (side === 'left') {
      sticks.yaw = v.x;
      sticks.throttle = v.y;
    } else {
      sticks.roll = v.x;
      sticks.pitch = v.y;
    }
    setKnobs((k) => ({ ...k, [side]: v }));
  };

  const track = (side: Side, e: React.PointerEvent<HTMLDivElement>) => {
    const r = e.currentTarget.getBoundingClientRect();
    const radius = r.width / 2;
    const v = stickVector(e.clientX - (r.left + radius), e.clientY - (r.top + radius), radius);
    // Out of the deadzone is a real stick input: hand control to the pilot,
    // once per touch. A thumb merely resting on the stick leaves AUTO alone.
    if ((v.x !== 0 || v.y !== 0) && !tookOver.current[side]) {
      tookOver.current[side] = true;
      onTakeover();
    }
    write(side, v);
  };

  const handlers = (side: Side) => ({
    onPointerDown: (e: React.PointerEvent<HTMLDivElement>) => {
      active.current[side] = e.pointerId;
      e.currentTarget.setPointerCapture?.(e.pointerId);
      tookOver.current[side] = false;
      track(side, e);
    },
    onPointerMove: (e: React.PointerEvent<HTMLDivElement>) => {
      if (active.current[side] === e.pointerId) track(side, e);
    },
    onPointerUp: () => {
      active.current[side] = null;
      write(side, { x: 0, y: 0 });
    },
    onPointerCancel: () => {
      active.current[side] = null;
      write(side, { x: 0, y: 0 });
    },
  });

  const pad = (side: Side, label: string) => (
    <div className={`touch-stick touch-stick-${side}`} role="slider" aria-label={label} {...handlers(side)}>
      <div
        className="touch-stick-knob"
        style={{ transform: `translate(${knobs[side].x * 38}px, ${-knobs[side].y * 38}px)` }}
      />
    </div>
  );

  return (
    <div className="touch-sticks">
      {pad('left', 'Throttle and yaw')}
      {pad('right', 'Pitch and roll')}
    </div>
  );
};
