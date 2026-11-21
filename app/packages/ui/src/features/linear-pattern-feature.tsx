// The linear pattern: copies of features or bodies along one or two directions; a copy of a body is a body of its own,
// a copy of features the features regenerated again there. A direction is an axis of the world or a picked object; the
// kernel takes the direction of a line or the normal of a plane from it.
import type { LinearDirection, Revived } from '@purrametric/protocol';
import type { AppState } from '@purrametric/store';

import { command, hasBody, inModel } from '../commands/command';
import { CheckField, MeasureField, Section, WholeNumberField } from './fields';
import {
  type FeatureModule,
  type FeaturePageProps,
  ghostPreview,
  ON_BOTH_TABS,
  openPage,
  type SpecField,
  type SpecOf,
} from './feature-module';
import { type Axis, AxisRow, axisChoiceField, MIN_INSTANCES, SkipList } from './pattern';
import { allSeedFields, SeedRows, seedComplete, seedFields, startingSeed } from './seed';

type LinearSpec = SpecOf<'linearPattern'>;
type Direction = Revived<LinearDirection>;

/** The spacing of a new pattern in millimetres: a step that shows on a part of usual size. */
export const DEFAULT_LINEAR_SPACING = 10;

/** The number of instances of a new direction, the bodies themselves included: one copy. */
export const DEFAULT_LINEAR_COUNT = 2;

/** The direction of a new pattern, and what a direction falls back to when its object is removed. */
const DEFAULT_DIRECTION: Axis = { type: 'base', axis: 'X' };

/** The codes of the errors of a spacing and of a count. */
const SPACING_FAILURE = 'Parameter.LengthNotPositive';
const COUNT_FAILURE = 'Parameter.InstanceCountZero';

/** The field of the first direction. */
const FIRST = axisChoiceField<LinearSpec>(
  { id: 'first', label: 'pattern.direction', hint: 'pattern.directionHint' },
  (spec) => spec.first.direction,
  (spec, direction) => ({ ...spec, first: { ...spec.first, direction } }),
  DEFAULT_DIRECTION,
);

/** The field of the second direction; it holds nothing while there is none. */
const SECOND = axisChoiceField<LinearSpec>(
  { id: 'second', label: 'pattern.direction', hint: 'pattern.directionHint' },
  (spec) => spec.second?.direction ?? DEFAULT_DIRECTION,
  (spec, direction) => (spec.second === null ? spec : { ...spec, second: { ...spec.second, direction } }),
  DEFAULT_DIRECTION,
);

/** The fields of what to copy: features or bodies. */
const SEED = seedFields<LinearSpec>(
  (spec) => spec.seed,
  (spec, seed) => ({ ...spec, seed }),
);

/** Whether the pattern has something to copy. */
export function complete(spec: LinearSpec): boolean {
  return seedComplete(spec.seed);
}

/**
 * The second direction a pattern starts it with: across the first where it is an axis of the world (Y for X, X
 * otherwise), with the spacing of the first and one copy.
 *
 * # Preconditions
 * None.
 */
export function secondAcross(first: Direction): Direction {
  const across = first.direction.type === 'base' && first.direction.axis === 'X' ? 'Y' : 'X';
  return {
    direction: { type: 'base', axis: across },
    flip: false,
    spacing: first.spacing,
    count: DEFAULT_LINEAR_COUNT,
  };
}

/**
 * The parameters of a new linear pattern: the selected features, or the bodies to start with (`startingSeed`),
 * copied once along X by `DEFAULT_LINEAR_SPACING`.
 *
 * # Preconditions
 * None.
 */
export function newLinearPattern(state: AppState): LinearSpec {
  return {
    type: 'linearPattern',
    seed: startingSeed(state),
    first: { direction: DEFAULT_DIRECTION, flip: false, spacing: DEFAULT_LINEAR_SPACING, count: DEFAULT_LINEAR_COUNT },
    second: null,
    seedOnly: false,
    skip: [],
    propagate: false,
  };
}

/** Properties of the rows of one direction. */
interface DirectionRowsProps {
  readonly field: SpecField<LinearSpec>;
  readonly spec: LinearSpec;
  readonly change: (spec: LinearSpec) => void;
  readonly failure: string | null;
  readonly direction: Direction;
  readonly set: (direction: Direction) => LinearSpec;
}

/** The rows of one direction: where it runs, the spacing and the number of instances. */
function DirectionRows({ field, spec, change, failure, direction, set }: DirectionRowsProps) {
  return (
    <>
      <AxisRow
        field={field}
        spec={spec}
        change={change}
        axis={direction.direction}
        setAxis={(axis) => change(set({ ...direction, direction: axis }))}
        flip={direction.flip}
        setFlip={(flip) => change(set({ ...direction, flip }))}
      />
      <MeasureField
        label="pattern.spacing"
        unit="length"
        value={direction.spacing}
        change={(spacing) => change(set({ ...direction, spacing }))}
        invalid={failure === SPACING_FAILURE}
      />
      <WholeNumberField
        label="pattern.count"
        value={direction.count}
        min={MIN_INSTANCES}
        change={(count) => change(set({ ...direction, count }))}
        invalid={failure === COUNT_FAILURE}
      />
    </>
  );
}

function LinearPatternPage({ spec, failure, change }: FeaturePageProps<'linearPattern'>) {
  const { second } = spec;
  return (
    <>
      <Section title="pattern.first" icon="linearPattern">
        <DirectionRows
          field={FIRST}
          spec={spec}
          change={change}
          failure={failure}
          direction={spec.first}
          set={(first) => ({ ...spec, first })}
        />
      </Section>
      <Section title="pattern.second" icon="linearPattern">
        <CheckField
          label="pattern.useSecond"
          checked={second !== null}
          change={(on) => change({ ...spec, second: on ? secondAcross(spec.first) : null })}
        />
        {second !== null && (
          <>
            <DirectionRows
              field={SECOND}
              spec={spec}
              change={change}
              failure={failure}
              direction={second}
              set={(next) => ({ ...spec, second: next })}
            />
            <CheckField
              label="pattern.seedOnly"
              checked={spec.seedOnly}
              change={(seedOnly) => change({ ...spec, seedOnly })}
            />
          </>
        )}
      </Section>
      <Section title="pattern.seedSection" icon="solidBody">
        <SeedRows
          fields={SEED}
          spec={spec}
          seed={spec.seed}
          change={change}
          setSeed={(seed) => change({ ...spec, seed })}
          propagate={spec.propagate}
          setPropagate={(propagate) => change({ ...spec, propagate })}
        />
      </Section>
      <Section title="pattern.skipSection" icon="linearPattern">
        <SkipList skip={spec.skip} change={(skip) => change({ ...spec, skip })} />
      </Section>
    </>
  );
}

/** The linear pattern in the registry. */
export const LINEAR_PATTERN_FEATURE: FeatureModule<'linearPattern'> = {
  kind: 'linearPattern',
  icon: 'linearPattern',
  label: 'token.LinearPattern',
  fields: (spec) => (spec.second === null ? [FIRST, ...allSeedFields(SEED)] : [FIRST, SECOND, ...allSeedFields(SEED)]),
  previewable: complete,
  previewModes: true,
  complete,
  Page: LinearPatternPage,
  measures: null,
  commands: [
    command({
      id: 'linearPattern',
      icon: 'linearPattern',
      label: 'token.LinearPattern',
      tip: 'tip.linearPattern',
      enabled: (context) => inModel(context) && hasBody(context.state),
      run: ({ app, ui, state }) => openPage(app, ui, LINEAR_PATTERN_FEATURE, newLinearPattern(state), null),
    }),
  ],
  defaultPreview: ghostPreview,
  toolbar: ['linearPattern'],
  tabs: ON_BOTH_TABS,
  treeMenu: [],
  placement: null,
  open: null,
};
