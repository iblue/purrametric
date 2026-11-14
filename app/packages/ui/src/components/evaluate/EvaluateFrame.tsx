// The frame of an Evaluate tool in the left column and the controls its panels share: the title with the switch of
// what the tool shows in the view, a choice of a few options as a segmented row, and the hint of what to select.
import type { ReactNode } from 'react';
import { useId } from 'react';

import { useTranslate } from '../../context';
import type { MessageKey } from '../../i18n/i18n';
import { Icon, type IconName } from '../../icons';

/** The switch of what a tool shows in the view beyond its panel: its value and how it changes. */
export interface ShownSwitch {
  readonly shown: boolean;
  readonly change: (shown: boolean) => void;
}

/** Properties of the frame of a tool. */
export interface EvaluateFrameProps {
  readonly icon: IconName;
  readonly title: MessageKey;
  /**
   * The switch of what the tool shows in the view (an analysis of the faces, the section), which stays on when the
   * panel closes; none for a tool that shows nothing beyond its panel.
   */
  readonly shown?: ShownSwitch;
  readonly children: ReactNode;
}

/** A switch that is on or off, as a sliding toggle. */
export function ToggleSwitch({
  label,
  on,
  change,
}: {
  readonly label: string;
  readonly on: boolean;
  readonly change: (on: boolean) => void;
}) {
  return (
    <button
      type="button"
      role="switch"
      aria-checked={on}
      aria-label={label}
      title={label}
      className={`toggle-switch${on ? ' on' : ''}`}
      onClick={() => change(!on)}
    >
      <span className="toggle-knob" />
    </button>
  );
}

/** The frame of a tool: the title (with the switch of what it shows), then the content, which scrolls. */
export function EvaluateFrame({ icon, title, shown, children }: EvaluateFrameProps) {
  const t = useTranslate();
  return (
    <div className="evaluate-panel">
      <div className="evaluate-title">
        <Icon name={icon} />
        <h2>{t(title)}</h2>
        {shown !== undefined && (
          <ToggleSwitch label={t('evaluate.shownInView')} on={shown.shown} change={shown.change} />
        )}
      </div>
      <div className="evaluate-content">{children}</div>
    </div>
  );
}

/** An option of a segmented choice: its value, and its label or icon (with the label as tooltip). */
export interface SegmentOption<T extends string> {
  readonly value: T;
  readonly label: MessageKey;
  readonly icon?: IconName;
}

/** Properties of a segmented choice. */
export interface SegmentedFieldProps<T extends string> {
  /** The label of the row; none for a row of its own without one. */
  readonly label?: MessageKey;
  readonly value: T;
  readonly options: readonly SegmentOption<T>[];
  readonly change: (value: T) => void;
  /** Controls after the segments that belong to the choice, e.g. the button that reverses a direction. */
  readonly trailing?: ReactNode;
  /** Whether the label stands above the segments, which then take the whole width: for options with longer names. */
  readonly stacked?: boolean;
}

/** One of a few options as a row of joined buttons; the chosen one is pressed. */
export function SegmentedField<T extends string>({
  label,
  value,
  options,
  change,
  trailing,
  stacked = false,
}: SegmentedFieldProps<T>) {
  const t = useTranslate();
  const id = useId();
  const segments = (
    <span className="segmented" role="radiogroup" aria-labelledby={label === undefined ? undefined : id}>
      {options.map((option) => (
        <button
          key={option.value}
          type="button"
          role="radio"
          aria-checked={value === option.value}
          aria-label={t(option.label)}
          title={t(option.label)}
          className={`segment${value === option.value ? ' active' : ''}`}
          onClick={() => change(option.value)}
        >
          {option.icon === undefined ? t(option.label) : <Icon name={option.icon} />}
        </button>
      ))}
    </span>
  );
  if (stacked && label !== undefined) {
    return (
      <div className="evaluate-stacked">
        <span className="pm-label" id={id}>
          {t(label)}
        </span>
        <div className="evaluate-segments">
          {segments}
          {trailing}
        </div>
      </div>
    );
  }
  if (label === undefined) {
    return (
      <div className="evaluate-segments">
        {segments}
        {trailing}
      </div>
    );
  }
  return (
    <div className="pm-row">
      <span className="pm-label" id={id}>
        {t(label)}
      </span>
      <span className="pm-field">
        {segments}
        {trailing}
      </span>
    </div>
  );
}

/** The hint of what to select for a tool, shown while nothing fitting is selected. */
export function SelectHint({ text }: { readonly text: MessageKey }) {
  const t = useTranslate();
  return (
    <p className="evaluate-hint">
      <Icon name="info" />
      {t(text)}
    </p>
  );
}
