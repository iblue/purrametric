// A direction in the world for an analysis, e.g. the pull direction of the draft analysis or the light of isophotes: one
// of the world's axes, reversed or not, or the direction of the selected plane, planar face or straight edge, which the
// kernel tells (the UI computes no normal).
import type { Vec3 } from '@purrametric/viewer/api';
import { useState } from 'react';

import { useAppState, useNameLabel, useTranslate, useUi, useUiContext } from '../../context';
import { DirectionToggle } from '../../features/fields';
import { requestErrorMessage } from '../../i18n/errors';
import type { Message, MessageKey } from '../../i18n/i18n';
import { Icon } from '../../icons';
import { evaluatedView } from '../../evaluate/views';
import { MessageText } from '../MessageText';
import { SegmentedField } from './EvaluateFrame';

/** The world's axes, as the buttons offer them. */
type Axis = 'x' | 'y' | 'z';

/** The unit vectors of the axes. */
const AXIS_VECTORS: Readonly<Record<Axis, Vec3>> = { x: [1, 0, 0], y: [0, 1, 0], z: [0, 0, 1] };

/** The axis a direction runs along, either way, or none for another direction (one taken from the model). */
function axisOf(direction: Vec3): Axis | 'other' {
  const [x, y, z] = direction.map(Math.abs);
  return x === 1 && y === 0 && z === 0
    ? 'x'
    : x === 0 && y === 1 && z === 0
      ? 'y'
      : x === 0 && y === 0 && z === 1
        ? 'z'
        : 'other';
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
 * A direction: a world axis chosen by a segment, reversed by the flip, or taken from the selected object by the kernel
 * (then no axis is pressed). An object without a direction is reported under the field.
 */
export function DirectionField({ label, value, change }: DirectionFieldProps) {
  const t = useTranslate();
  const { app } = useUiContext();
  const locale = useUi((state) => state.locale);
  const nameOf = useNameLabel();
  const selected = useAppState((state) => state.selection.at(-1) ?? null);
  const mode = useAppState((state) => state.mode);
  const [problem, setProblem] = useState<Message | null>(null);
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
      setProblem(requestErrorMessage(locale, answer.error, nameOf));
    }
  };
  const flipped = reversed(value);
  const along = (axis: Axis): Vec3 => {
    const [x, y, z] = AXIS_VECTORS[axis];
    return flipped ? [-x, -y, -z] : [x, y, z];
  };
  return (
    <>
      <SegmentedField<Axis | 'other'>
        label={label}
        value={axisOf(value)}
        options={[
          { value: 'x', label: 'axis.x' },
          { value: 'y', label: 'axis.y' },
          { value: 'z', label: 'axis.z' },
        ]}
        change={(axis) => {
          if (axis !== 'other') {
            change(along(axis));
          }
        }}
        trailing={
          <>
            <DirectionToggle
              pressed={flipped}
              label="evaluate.reverseDirection"
              change={() => change([-value[0], -value[1], -value[2]])}
            />
            <button
              type="button"
              className="pm-toggle"
              title={t('evaluate.directionFromSelection')}
              aria-label={t('evaluate.directionFromSelection')}
              disabled={selected === null}
              onClick={() => void fromSelection()}
            >
              <Icon name="select" />
            </button>
          </>
        }
      />
      {problem !== null && (
        <p className="evaluate-problem" role="alert">
          <MessageText message={problem} />
        </p>
      )}
    </>
  );
}
