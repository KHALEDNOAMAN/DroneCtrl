import React, { useEffect, useState } from 'react';

/** The part of HilController the chip reads. */
export interface HilLike {
  active: boolean;
  error: string | null;
  lag: number;
  session: { linkUp: boolean } | null;
}

/**
 * Always-visible HIL status while flying. The full panel lives in the drawer,
 * so without this a dropped link or a cut RC signal would go unseen.
 */
export const HilChip: React.FC<{ hil: HilLike }> = ({ hil }) => {
  const [, setTick] = useState(0);
  // The controller mutates in place; repaint a few times a second, like the panel.
  useEffect(() => {
    const id = setInterval(() => setTick((t) => t + 1), 250);
    return () => clearInterval(id);
  }, []);

  if (!hil.active && !hil.error) return null;

  const notes: string[] = [];
  if (hil.active && hil.session && !hil.session.linkUp) notes.push('RC link cut');
  if (hil.active && hil.lag > 0.5) notes.push(`${hil.lag.toFixed(1)} s behind`);
  if (hil.error) notes.push(hil.error);

  return (
    <div className={`hil-chip glass-panel${hil.error ? ' hil-chip--error' : ''}`} role="status">
      {hil.active ? 'BOARD FLYING' : 'HIL'}
      {notes.length > 0 && <span className="hil-chip-notes"> · {notes.join(' · ')}</span>}
    </div>
  );
};
