// A direction in the world for an analysis, e.g. the pull direction of the draft analysis or the light of isophotes: one
// of the world's axes, reversed or not, or the direction of the selected plane, planar face or straight edge, which the
// kernel tells (the UI computes no normal).
import type { Vec3 } from '@purrametric/viewer/api';
import { useState } from 'react';

import { useAppState, useNameLabel, useTranslate, useUi, useUiContext } from '../../context';
import { DirectionToggle } from '../../features/fields';
import { requestErrorText } from '../../i18n/errors';
import type { MessageKey } from '../../i18n/i18n';
import { evaluatedView } from '../../evaluate/views';

/** The world's axes, as the buttons offer them, with their labels. */
const AXES: readonly (readonly [Vec3, MessageKey])[] = [
  [[1, 0, 0], 'axis.x'],
  [[0, 1, 0], 'axis.y'],
  [[0, 0, 1], 'axis.z'],
];

/** Whether a direction runs along an axis, either way: the stored direction is one of the buttons' exactly. */
function along(direction: Vec3, axis: Vec3): boolean {
  return direction.every((component, i) => Math.abs(component) === axis[i]);
}

/** Whether a direction points against the axis it runs along. */
function reversed(direction: Vec3): boolean {
  return direction.some((component) => component < 0);
}

/** Properties of a direction field. */
export interface DirectionFieldProps {
  readonly label: MessageKey;
  readonly value: Vec3;
  readonly change: (direction: Vec3) => void;
}

/**
 * A direction: a world axis chosen by a button, reversed by the flip, or taken from the selected object by the kernel.
 * An object without a direction is reported in the field.
 */
export function DirectionField({ label, value, change }: DirectionFieldProps) {
  const t = useTranslate();
  const { app } = useUiContext();
  const locale = useUi((state) => state.locale);
  const nameOf = useNameLabel();
  const selected = useAppState((state) => state.selection.at(-1) ?? null);
  const mode = useAppState((state) => state.mode);
  const [problem, setProblem] = useState<string | null>(null);
  const fromSelection = async () => {
    if (selected === null) {
      return;
    }
    setProblem(null);
    await app.actions.evaluate('direction', {
      type: 'direction',
      view: evaluatedView(mode),
      target: { type: 'object', object: selected },
    });
    const answer = app.store.getState().evaluations.direction;
    if (answer?.value) {
      change(answer.value.direction.direction);
    } else if (answer?.error) {
      setProblem(requestErrorText(locale, answer.error, nameOf));
    }
  };
  const flipped = reversed(value);
  return (
    <div className="pm-direction">
      <div className="pm-row">
        <span className="pm-label">{t(label)}</span>
        <span className="pm-field pm-segments">
          {AXES.map(([axis, name]) => (
            <button
              key={name}
              type="button"
              className={`pm-segment${along(value, axis) ? ' active' : ''}`}
              aria-pressed={along(value, axis)}
              onClick={() => change(flipped ? [-axis[0], -axis[1], -axis[2]] : axis)}
            >
              {t(name)}
            </button>
          ))}
          <DirectionToggle
            pressed={flipped}
            label="evaluate.reverseDirection"
            change={() => change([-value[0], -value[1], -value[2]])}
          />
        </span>
      </div>
      <div className="pm-buttons">
        <button type="button" className="pm-btn" disabled={selected === null} onClick={() => void fromSelection()}>
          {t('evaluate.directionFromSelection')}
        </button>
      </div>
      {problem !== null && <p role="alert">{problem}</p>}
    </div>
  );
}
