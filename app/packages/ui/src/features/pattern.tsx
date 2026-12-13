// What the linear and the circular pattern share on their pages: the choice of a direction or
// an axis, which is an axis of the world or a picked object (an edge, a line, circle or arc of a sketch, a face or a
// construction plane); a plane at an angle takes the same choice for its line. Which direction or axis an object
// gives is the kernel's decision when the feature regenerates.
// Also the list of the instances to skip, which the user picks by the markers of the instances in the 3D view.
import type { AxisChoice, BaseAxis, InstanceIndex, Revived } from '@purrametric/protocol';
import { type AppState, shownAnswer } from '@purrametric/store';

import { useAppState, useNameLabel, useTranslate } from '../context';
import type { MessageKey } from '../i18n/i18n';
import { ChoiceField, type ChoiceOption, type CodeOption, DirectionToggle, SelectionBox } from './fields';
import { pageSeedParameters } from './vary';
import type { FeatureMarker, PickedObject, SpecField } from './feature-module';

/** The least number of instances along a direction or in an arm: the bodies themselves, no copy. */
export const MIN_INSTANCES = 1;

/** The index of an instance of a pattern. */
type Index = Revived<InstanceIndex>;

/** Whether two indices name the same instance. */
export function sameInstance(a: Index, b: Index): boolean {
  return a.first === b.first && a.second === b.second;
}

/**
 * The instances to skip with `index` skipped, if it was not, or brought back, if it was; the others stay in their
 * order, a new one comes last.
 *
 * # Preconditions
 * None.
 */
export function toggledSkip(skip: readonly Index[], index: Index): readonly Index[] {
  return skip.some((s) => sameInstance(s, index))
    ? skip.filter((s) => !sameInstance(s, index))
    : [...skip, { first: index.first, second: index.second }];
}

/**
 * The markers of the instances of a pattern with the instances to skip of `spec`: every instance but the seed, skipped
 * ones included, where the kernel placed it with the preview shown (or the one still in view while the next is
 * pending), as a knob for one that is made and a ring for a skipped one. A click skips the instance or brings it back
 * (see `toggledSkip`).
 *
 * # Preconditions
 * None; without a page or a preview, none; a pattern whose instances cannot be placed has none.
 */
export function instanceMarkers<S extends { readonly skip: readonly Index[] }>(
  state: Pick<AppState, 'mode'>,
  spec: S,
): readonly FeatureMarker<S>[] {
  const { mode } = state;
  const answer = mode.kind === 'editFeature' ? shownAnswer(mode.draft.preview) : null;
  if (answer?.status !== 'shown') {
    return [];
  }
  return answer.instances.map(({ index, position }) => ({
    key: `${index.first}-${index.second}`,
    position,
    look: { kind: spec.skip.some((s) => sameInstance(s, index)) ? 'ring' : 'knob' },
    object: null,
    clicked: { ...spec, skip: toggledSkip(spec.skip, index) },
  }));
}

/** A choice of a direction or an axis in the parameters of a pattern. */
export type Axis = Revived<AxisChoice>;

/** The objects a direction or an axis is picked from. */
const AXIS_KINDS = ['edge', 'sketchCurve', 'face', 'plane'] as const;

/**
 * The choice a picked object stands for: an edge, a curve of a sketch, a face or a construction plane by its name; none
 * for any other object.
 *
 * # Preconditions
 * None.
 */
export function pickedAxis(on: PickedObject): Axis | null {
  return on.kind === 'edge' || on.kind === 'sketchCurve' || on.kind === 'face' || on.kind === 'plane'
    ? { type: 'on', reference: on.name }
    : null;
}

/**
 * The selection field of a choice of a direction or an axis, on parameters of type `S` that hold it where `get` and
 * `set` say: always one (`A` an axis), or one or none (`A` null, e.g. the direction of an extrusion, which without one
 * goes along the normal of its sketch). It shows the picked object, none for an axis of the world, which the page
 * chooses beside it (see `AxisRow`), and none for no choice. Picking an object chooses it, picking it again or
 * removing it falls back to `fallback`.
 *
 * # Preconditions
 * None.
 */
export function axisChoiceField<S, A extends Axis | null = Axis>(
  texts: Pick<SpecField<S>, 'id' | 'label' | 'hint'>,
  get: (spec: S) => Axis | A,
  set: (spec: S, axis: Axis | A) => S,
  fallback: A,
): SpecField<S> {
  return {
    ...texts,
    kinds: AXIS_KINDS,
    items(spec) {
      const axis = get(spec);
      return axis?.type === 'on' ? [{ kind: 'name', name: axis.reference }] : [];
    },
    pick(spec, hit) {
      const picked = pickedAxis(hit);
      if (picked === null) {
        return null;
      }
      const axis = get(spec);
      const again = axis?.type === 'on' && picked.type === 'on' && axis.reference === picked.reference;
      return set(spec, again ? fallback : picked);
    },
    remove: (spec) => set(spec, fallback),
    renamed(spec, rename) {
      const axis = get(spec);
      return axis?.type === 'on' ? set(spec, { type: 'on', reference: rename(axis.reference) }) : spec;
    },
  };
}

/** The axes of the world, then the choice that shows a picked object. */
type WorldAxisValue = BaseAxis | 'none';

/** The options of the axis of the world. */
const WORLD_AXES: readonly ChoiceOption<WorldAxisValue>[] = [
  { value: 'none', label: 'pattern.worldAxis.none' },
  { value: 'X', label: 'pattern.worldAxis.X' },
  { value: 'Y', label: 'pattern.worldAxis.Y' },
  { value: 'Z', label: 'pattern.worldAxis.Z' },
];

/** Properties of the rows of a direction or an axis. */
export interface AxisRowProps<S> {
  readonly field: SpecField<S>;
  readonly spec: S;
  readonly change: (spec: S) => void;
  readonly axis: Axis;
  readonly setAxis: (axis: Axis) => void;
  /** Whether the direction or the sense of the turn is reversed. */
  readonly flip: boolean;
  readonly setFlip: (flip: boolean) => void;
}

/** Properties of the choice of an axis of the world. */
export interface WorldAxisFieldProps {
  /**
   * The direction or the axis: an axis of the world, or another choice or none yet (a line still to pick), for which
   * the field shows `none`.
   */
  readonly axis: Axis | null;
  readonly setWorldAxis: (axis: BaseAxis) => void;
  /** Whether the direction or the sense of the turn is reversed; without it the field has no button for it. */
  readonly flip?: boolean;
  readonly setFlip?: (flip: boolean) => void;
}

/**
 * The choice of an axis of the world for a direction or an axis, with the button that reverses it in front where the
 * page gives `flip` (a plane at an angle has it beside its angle instead). It shows `none` while the direction is
 * another choice (a picked object or a dimension) or none yet; choosing `none` changes nothing, as the other choice is
 * made where it is picked.
 */
export function WorldAxisField({ axis, setWorldAxis, flip, setFlip }: WorldAxisFieldProps) {
  return (
    <ChoiceField
      label="pattern.worldAxis"
      value={axis?.type === 'base' ? axis.axis : 'none'}
      options={WORLD_AXES}
      change={(value) => {
        if (value !== 'none') {
          setWorldAxis(value);
        }
      }}
      leading={
        flip === undefined || setFlip === undefined ? undefined : <DirectionToggle pressed={flip} change={setFlip} />
      }
    />
  );
}

/**
 * A direction or an axis: the selection box of a picked object, the choice of an axis of the world with the button
 * that reverses it in front, and, for a pattern of features, the choice of a dimension of a sketch the seed features
 * use (from the preview). Choosing one replaces the others; the choice of an axis of the world shows `none` then.
 */
export function AxisRow<S>({ field, spec, change, axis, setAxis, flip, setFlip }: AxisRowProps<S>) {
  const t = useTranslate();
  const nameLabel = useNameLabel();
  const dimensions = useAppState(pageSeedParameters).filter((n) => n.number.type === 'dimension');
  const options: readonly CodeOption<string>[] = [
    { value: '', code: t('pattern.dimension.none') },
    ...dimensions.flatMap((n) =>
      n.number.type === 'dimension'
        ? [{ value: String(n.number.dimension), code: `${nameLabel(n.feature)}: ${nameLabel(n.number.dimension)}` }]
        : [],
    ),
  ];
  return (
    <>
      <SelectionBox field={field} spec={spec} change={change} />
      <WorldAxisField
        axis={axis}
        setWorldAxis={(world) => setAxis({ type: 'base', axis: world })}
        flip={flip}
        setFlip={setFlip}
      />
      {dimensions.length > 0 && (
        <ChoiceField
          label="pattern.dimension"
          value={axis.type === 'dimension' ? String(axis.dimension) : ''}
          options={options}
          change={(value) => {
            const dimension = dimensions.find(
              (n) => n.number.type === 'dimension' && String(n.number.dimension) === value,
            );
            if (dimension?.number.type === 'dimension') {
              setAxis({ type: 'dimension', dimension: dimension.number.dimension });
            }
          }}
        />
      )}
    </>
  );
}

/** Properties of the list of the instances to skip. */
export interface SkipListProps {
  readonly skip: readonly Index[];
  /** What the empty list says: how the user adds an instance. */
  readonly hint: MessageKey;
  readonly change: (skip: readonly Index[]) => void;
}

/**
 * The instances to skip, each by its index with a button that brings it back. The user adds one by clicking it in the
 * 3D view (the marker of an instance of a feature, an instance of a component pattern itself); until then the list says
 * `hint`.
 */
export function SkipList({ skip, hint, change }: SkipListProps) {
  const t = useTranslate();
  return (
    <div className="pm-selwrap">
      <div className="pm-label">{t('pattern.skip')}</div>
      <div className="pm-selbox" role="listbox" aria-label={t('pattern.skip')}>
        {skip.length === 0 && <div className="pm-selhint">{t(hint)}</div>}
        {skip.map((index) => (
          <div key={`${index.first}-${index.second}`} className="pm-selitem" role="option" aria-selected="true">
            <span>{t('pattern.instance', { first: index.first, second: index.second })}</span>
            <button
              className="pm-x"
              title={t('pm.removeItem')}
              aria-label={t('pm.removeItem')}
              onClick={() => change(skip.filter((s) => !sameInstance(s, index)))}
            >
              {t('pm.removeSymbol')}
            </button>
          </div>
        ))}
      </div>
    </div>
  );
}
