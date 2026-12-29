import React from 'react';

export type DrawerSection = 'telemetry' | 'pid' | 'hil' | 'help';

const TITLES: Record<DrawerSection, string> = {
  telemetry: 'Telemetry',
  pid: 'PID tuning',
  hil: 'Hardware in the loop',
  help: 'Controls',
};

interface Props {
  open: boolean;
  section: DrawerSection;
  onSection: (s: DrawerSection) => void;
  onClose: () => void;
  sections: Record<DrawerSection, React.ReactNode>;
}

/**
 * Everything that is not needed while flying lives here, one tap away, so the
 * scene is not covered by seven panels at once.
 */
export const Drawer: React.FC<Props> = ({ open, section, onSection, onClose, sections }) => {
  if (!open) return null;
  return (
    <aside className="drawer" role="dialog" aria-label="Flight details">
      <div className="drawer-head">
        <div className="drawer-tabs" role="tablist">
          {(Object.keys(TITLES) as DrawerSection[]).map((s) => (
            <button
              key={s}
              role="tab"
              aria-selected={s === section}
              className={`drawer-tab${s === section ? ' active' : ''}`}
              onClick={() => onSection(s)}
            >
              {TITLES[s]}
            </button>
          ))}
        </div>
        <button className="drawer-close" aria-label="Close" onClick={onClose}>
          ×
        </button>
      </div>
      <div className="drawer-body" role="tabpanel">
        {sections[section]}
      </div>
    </aside>
  );
};
