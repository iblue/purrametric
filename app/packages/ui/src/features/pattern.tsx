// What the linear and the circular pattern share on their pages: the bodies to copy, and the choice of a direction or
// an axis, which is an axis of the world or a picked object (an edge, a line, circle or arc of a sketch, a face or a
// construction plane). Which direction or axis an object gives is the kernel's decision when the pattern regenerates.
// Also the list of the instances to skip, which the user picks by the markers of the instances in the 3D view.
import type { AxisChoice, BaseAxis, InstanceIndex, NameId, Revived } from '@purrametric/protocol';

import { useTranslate } from '../context';
import { ChoiceField, type ChoiceOption, DirectionToggle, SelectionBox } from './fields';
import { nameListField, type PickedObject, pickedBody, type SpecField } from './feature-module';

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
 * `set` say. It shows the picked object, none for an axis of the world, which the page chooses beside it (see
 * `AxisRow`). Picking an object chooses it, picking it again or removing it falls back to `fallback`.
 *
 * # Preconditions
 * None.
 */
export function axisChoiceField<S>(
  texts: Pick<SpecField<S>, 'id' | 'label' | 'hint'>,
  get: (spec: S) => Axis,
  set: (spec: S, axis: Axis) => S,
  fallback: Axis,
): SpecField<S> {
  return {
    ...texts,
    kinds: AXIS_KINDS,
    items(spec) {
      const axis = get(spec);
      return axis.type === 'on' ? [{ kind: 'name', name: axis.reference }] : [];
    },
    pick(spec, hit) {
      const picked = pickedAxis(hit);
      if (picked === null) {
        return null;
      }
      const axis = get(spec);
      const again = axis.type === 'on' && picked.type === 'on' && axis.reference === picked.reference;
      return set(spec, again ? fallback : picked);
    },
    remove: (spec) => set(spec, fallback),
    renamed(spec, rename) {
      const axis = get(spec);
      return axis.type === 'on' ? set(spec, { type: 'on', reference: rename(axis.reference) }) : spec;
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

/**
 * A direction or an axis: the selection box of a picked object, and the choice of an axis of the world with the button
 * that reverses it in front. Choosing an axis of the world replaces the picked object; picking an object shows the
 * choice as `none`.
 */
export function AxisRow<S>({ field, spec, change, axis, setAxis, flip, setFlip }: AxisRowProps<S>) {
  return (
    <>
      <SelectionBox field={field} spec={spec} change={change} />
      <ChoiceField
        label="pattern.worldAxis"
        value={axis.type === 'base' ? axis.axis : 'none'}
        options={WORLD_AXES}
        change={(value) => {
          if (value !== 'none') {
            setAxis({ type: 'base', axis: value });
          }
        }}
        leading={<DirectionToggle pressed={flip} change={setFlip} />}
      />
    </>
  );
}

/**
 * The selection field of the bodies to copy, each picked by one of its faces, on parameters of type `S` that hold them
 * where `get` and `set` say.
 *
 * # Preconditions
 * `set` stores the list so that `get` returns it.
 */
export function bodiesField<S>(
  get: (spec: S) => readonly NameId[],
  set: (spec: S, bodies: readonly NameId[]) => S,
): SpecField<S> {
  return nameListField<S>(
    { id: 'bodies', label: 'pattern.bodies', hint: 'pattern.bodiesHint', kinds: ['face'] },
    get,
    set,
    (hit, _, state) => pickedBody(hit, state),
  );
}

/** Properties of the list of the instances to skip. */
export interface SkipListProps {
  readonly skip: readonly Index[];
  readonly change: (skip: readonly Index[]) => void;
}

/**
 * The instances to skip, each by its index with a button that brings it back. The user adds one by clicking its marker
 * in the 3D view; until then the list says so.
 */
export function SkipList({ skip, change }: SkipListProps) {
  const t = useTranslate();
  return (
    <div className="pm-selwrap">
      <div className="pm-label">{t('pattern.skip')}</div>
      <div className="pm-selbox" role="listbox" aria-label={t('pattern.skip')}>
        {skip.length === 0 && <div className="pm-selhint">{t('pattern.skipHint')}</div>}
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
