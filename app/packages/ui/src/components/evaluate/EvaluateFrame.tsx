// The frame of an Evaluate tool in the left column: its icon and name as the title, its content below.
import type { ReactNode } from 'react';

import { useTranslate } from '../../context';
import type { MessageKey } from '../../i18n/i18n';
import { Icon, type IconName } from '../../icons';

/** Properties of the frame of a tool. */
export interface EvaluateFrameProps {
  readonly icon: IconName;
  readonly title: MessageKey;
  readonly children: ReactNode;
}

/** The frame of a tool: the title, then the content, which scrolls. */
export function EvaluateFrame({ icon, title, children }: EvaluateFrameProps) {
  const t = useTranslate();
  return (
    <div className="evaluate-panel">
      <div className="debug-title">
        <Icon name={icon} />
        <div className="debug-state">{t(title)}</div>
      </div>
      <div className="evaluate-content">{children}</div>
    </div>
  );
}

/** Properties of the switch of what a tool shows in the view. */
export interface ShownSwitchProps {
  readonly shown: boolean;
  readonly change: (shown: boolean) => void;
}

/**
 * The switch of what a tool shows in the view beyond its panel (an analysis of the faces, the section), which stays on
 * when the panel closes.
 */
export function ShownSwitch({ shown, change }: ShownSwitchProps) {
  const t = useTranslate();
  return (
    <div className="pm-buttons">
      <button
        type="button"
        className={`pm-btn${shown ? ' active' : ''}`}
        aria-pressed={shown}
        onClick={() => change(!shown)}
      >
        {t(shown ? 'evaluate.switchOff' : 'evaluate.switchOn')}
      </button>
    </div>
  );
}
