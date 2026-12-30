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
/** Half the drawn pad: full deflection is this far from where the thumb landed. */
const STICK_RADIUS = 60; // px

export const TouchSticks: React.FC<Props> = ({ sticks, visible, onTakeover }) => {
  const [knobs, setKnobs] = useState<Record<Side, { x: number; y: number }>>({
    left: { x: 0, y: 0 },
    right: { x: 0, y: 0 },
  });
  const active = useRef<Record<Side, number | null>>({ left: null, right: null });
  const tookOver = useRef<Record<Side, boolean>>({ left: false, right: false });
  // Where this touch landed (client px): the stick centres there, as Apple's
  // guidelines ask, so a thumb that misses the drawn pad still flies.
  const origin = useRef<Record<Side, { x: number; y: number } | null>>({ left: null, right: null });
  // The same point inside the zone, to draw the pad under the thumb.
  const [held, setHeld] = useState<Record<Side, { x: number; y: number } | null>>({ left: null, right: null });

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
    const o = origin.current[side];
    if (!o) return;
    const v = stickVector(e.clientX - o.x, e.clientY - o.y, STICK_RADIUS);
    // Out of the deadzone is a real stick input: hand control to the pilot,
    // once per touch. A thumb merely resting on the stick leaves AUTO alone.
    if ((v.x !== 0 || v.y !== 0) && !tookOver.current[side]) {
      tookOver.current[side] = true;
      onTakeover();
      // A short buzz confirms the hand-over where the phone supports it (Android).
      navigator.vibrate?.(8);
    }
    write(side, v);
  };

  const release = (side: Side) => {
    active.current[side] = null;
    origin.current[side] = null;
    setHeld((h) => ({ ...h, [side]: null }));
    write(side, { x: 0, y: 0 });
  };

  const handlers = (side: Side) => ({
    onPointerDown: (e: React.PointerEvent<HTMLDivElement>) => {
      active.current[side] = e.pointerId;
      e.currentTarget.setPointerCapture?.(e.pointerId);
      tookOver.current[side] = false;
      // Keep the centre a full stick radius inside the screen, so a thumb that
      // lands in a corner can still push all the way in every direction.
      const o = {
        x: Math.min(Math.max(e.clientX, STICK_RADIUS), window.innerWidth - STICK_RADIUS),
        y: Math.min(Math.max(e.clientY, STICK_RADIUS), window.innerHeight - STICK_RADIUS),
      };
      origin.current[side] = o;
      const r = e.currentTarget.getBoundingClientRect();
      setHeld((h) => ({ ...h, [side]: { x: o.x - r.left, y: o.y - r.top } }));
      track(side, e);
    },
    onPointerMove: (e: React.PointerEvent<HTMLDivElement>) => {
      if (active.current[side] === e.pointerId) track(side, e);
    },
    onPointerUp: () => {
      release(side);
    },
    onPointerCancel: () => {
      release(side);
    },
  });

  const pad = (side: Side, label: string) => (
    // The zone is the whole lower half of its side of the screen; the pad sits
    // at rest in its corner and jumps under the thumb while held.
    <div className={`touch-zone touch-zone-${side}`} role="slider" aria-label={label} {...handlers(side)}>
      <div
        className={`touch-stick touch-stick-${side}${held[side] ? ' touch-stick--held' : ''}`}
        style={held[side] ? { left: held[side]!.x - STICK_RADIUS, top: held[side]!.y - STICK_RADIUS } : undefined}
      >
        <div
          className="touch-stick-knob"
          style={{ transform: `translate(${knobs[side].x * 38}px, ${-knobs[side].y * 38}px)` }}
        />
      </div>
    </div>
  );

  return (
    <div className="touch-sticks">
      {pad('left', 'Throttle and yaw')}
      {pad('right', 'Pitch and roll')}
    </div>
  );
};
