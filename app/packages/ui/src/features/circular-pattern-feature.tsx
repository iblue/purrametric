// The circular pattern: copies of features or bodies turned about an axis, in one arm or two arms that turn opposite
// ways; a copy of a body is a body of its own, a copy of features the features regenerated again there. The axis is an axis of the world or a picked object that gives a line; the kernel decides
// which objects do.
import type { CircularDirection, CircularSecond, FeatureParameter, OfTwo, Revived } from '@purrametric/protocol';
import type { AppState } from '@purrametric/store';

import { command, hasBody, inModel } from '../commands/command';
import { FULL_TURN } from './expression';
import { CheckField, ChoiceField, type ChoiceOption, MeasureField, Section, WholeNumberField } from './fields';
import {
  type FeatureModule,
  type FeaturePageProps,
  ghostPreview,
  ON_BOTH_TABS,
  openPage,
  type SpecOf,
} from './feature-module';
import { type Axis, AxisRow, axisChoiceField, instanceMarkers, MIN_INSTANCES, SkipList } from './pattern';
import { allSeedFields, SeedRows, seedComplete, seedFields, startingSeed } from './seed';
import { modifiedPlaceNumbers, NO_VARY, VaryRows } from './vary';

type CircularSpec = SpecOf<'circularPattern'>;
type Arm = Revived<CircularDirection>;
type SpacingMode = Arm['spacing']['type'];

/** The number of instances of a new pattern, the bodies themselves included: a quarter turn apart. */
export const DEFAULT_CIRCULAR_COUNT = 4;

/** The axis of a new pattern, and what the axis falls back to when its object is removed: Z, upright on Top. */
const DEFAULT_AXIS: Axis = { type: 'base', axis: 'Z' };

/** The codes of the errors of an angle and of a count. */
const ANGLE_FAILURES: ReadonlySet<string> = new Set(['Parameter.AngleNotPositive', 'Parameter.AngleAboveFullTurn']);
const COUNT_FAILURE = 'Parameter.InstanceCountZero';

/** The field of the axis. */
const AXIS = axisChoiceField<CircularSpec>(
  { id: 'axis', label: 'pattern.axis', hint: 'pattern.axisHint' },
  (spec) => spec.axis,
  (spec, axis) => ({ ...spec, axis }),
  DEFAULT_AXIS,
);

/** The fields of what to copy: features or bodies. */
const SEED = seedFields<CircularSpec>(
  (spec) => spec.seed,
  (spec, seed) => ({ ...spec, seed }),
);

/** The options of the spacing of an arm. */
const SPACING_MODES: readonly ChoiceOption<SpacingMode>[] = [
  { value: 'equal', label: 'pattern.spacingMode.equal' },
  { value: 'instance', label: 'pattern.spacingMode.instance' },
];

/** Whether the pattern has something to copy. */
export function complete(spec: CircularSpec): boolean {
  return seedComplete(spec.seed);
}

/**
 * The arm with its spacing switched to `mode`: equal spacing over a full turn, without an increment, which equal spacing
 * takes none of; or instance spacing by the angle that equal spacing over a full turn gives its count, so that the
 * instances stay where they were on a full turn.
 *
 * # Preconditions
 * `arm.count` is at least 1.
 */
export function withSpacingMode(arm: Arm, mode: SpacingMode): Arm {
  if (mode === arm.spacing.type) {
    return arm;
  }
  return mode === 'equal'
    ? { ...arm, spacing: { type: 'equal', total: FULL_TURN }, increment: 0 }
    : { ...arm, spacing: { type: 'instance', angle: FULL_TURN / arm.count } };
}

/**
 * The parameters of a new circular pattern: the selected features, or the bodies to start with (`startingSeed`),
 * `DEFAULT_CIRCULAR_COUNT` times spread evenly over a full turn about Z.
 *
 * # Preconditions
 * None.
 */
export function newCircularPattern(state: AppState): CircularSpec {
  return {
    type: 'circularPattern',
    seed: startingSeed(state),
    axis: DEFAULT_AXIS,
    flip: false,
    first: { spacing: { type: 'equal', total: FULL_TURN }, count: DEFAULT_CIRCULAR_COUNT, increment: 0 },
    second: null,
    skip: [],
    propagate: false,
    vary: NO_VARY,
  };
}

/** Properties of the rows of one arm. */
export interface ArmRowsProps {
  readonly arm: Arm;
  /** Which arm: the first, or the second of its own. */
  readonly which: OfTwo;
  /**
   * Whether the rows enter the numbers of the feature of the open page, so that an expression typed goes with its
   * draft; not on the page of a pattern of components, which is no feature.
   */
  readonly ofFeature: boolean;
  /** The code of the error the pattern failed with, which marks the field it is about; none if it did not fail. */
  readonly failure: string | null;
  readonly change: (arm: Arm) => void;
}

/**
 * The rows of one arm: its spacing, the angle that goes with it, the number of instances, and with instance spacing
 * the increment of the angle.
 */
export function ArmRows({ arm, which, ofFeature, failure, change }: ArmRowsProps) {
  const { spacing } = arm;
  const numberOf = (type: 'spacing' | 'count' | 'increment') => (ofFeature ? { type, direction: which } : undefined);
  return (
    <>
      <ChoiceField
        label="pattern.spacingMode"
        value={spacing.type}
        options={SPACING_MODES}
        change={(mode) => change(withSpacingMode(arm, mode))}
      />
      <MeasureField
        label={spacing.type === 'equal' ? 'pattern.totalAngle' : 'pattern.angle'}
        number={numberOf('spacing')}
        unit="angle"
        value={spacing.type === 'equal' ? spacing.total : spacing.angle}
        change={(angle) =>
          change({
            ...arm,
            spacing: spacing.type === 'equal' ? { type: 'equal', total: angle } : { type: 'instance', angle },
          })
        }
        invalid={failure !== null && ANGLE_FAILURES.has(failure)}
      />
      <WholeNumberField
        label="pattern.count"
        number={numberOf('count')}
        value={arm.count}
        min={MIN_INSTANCES}
        change={(count) => change({ ...arm, count })}
        invalid={failure === COUNT_FAILURE}
      />
      {spacing.type === 'instance' && (
        <MeasureField
          label="pattern.angleIncrement"
          number={numberOf('increment')}
          unit="angle"
          range="any"
          value={arm.increment}
          change={(increment) => change({ ...arm, increment })}
        />
      )}
    </>
  );
}

/** Properties of the rows of the second arm. */
export interface SecondArmRowsProps {
  readonly second: Revived<CircularSecond> | null;
  /** The first arm, which a second arm of its own starts as. */
  readonly first: Arm;
  /** Whether the rows enter the numbers of the feature of the open page (see `ArmRowsProps.ofFeature`). */
  readonly ofFeature: boolean;
  /** The code of the error the pattern failed with (see `ArmRowsProps.failure`). */
  readonly failure: string | null;
  readonly change: (second: Revived<CircularSecond> | null) => void;
}

/**
 * The rows of the second arm: whether there is one, whether it turns the other way as the first does (symmetric), and
 * else the rows of its own.
 */
export function SecondArmRows({ second, first, ofFeature, failure, change }: SecondArmRowsProps) {
  return (
    <>
      <CheckField
        label="pattern.useSecond"
        checked={second !== null}
        change={(on) => change(on ? { type: 'symmetric' } : null)}
      />
      {second !== null && (
        <CheckField
          label="pattern.symmetric"
          checked={second.type === 'symmetric'}
          change={(symmetric) => change(symmetric ? { type: 'symmetric' } : { type: 'own', direction: first })}
        />
      )}
      {second?.type === 'own' && (
        <ArmRows
          arm={second.direction}
          which="second"
          ofFeature={ofFeature}
          failure={failure}
          change={(direction) => change({ type: 'own', direction })}
        />
      )}
    </>
  );
}

function CircularPatternPage({ spec, failure, change }: FeaturePageProps<'circularPattern'>) {
  return (
    <>
      <Section title="pattern.first" icon="circularPattern">
        <AxisRow
          field={AXIS}
          spec={spec}
          change={change}
          axis={spec.axis}
          setAxis={(axis) => change({ ...spec, axis })}
          flip={spec.flip}
          setFlip={(flip) => change({ ...spec, flip })}
        />
        <ArmRows
          arm={spec.first}
          which="first"
          ofFeature
          failure={failure}
          change={(first) => change({ ...spec, first })}
        />
      </Section>
      <Section title="pattern.second" icon="circularPattern">
        <SecondArmRows
          second={spec.second}
          first={spec.first}
          ofFeature
          failure={failure}
          change={(second) => change({ ...spec, second })}
        />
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
      <Section title="pattern.varySection" icon="solidBody">
        <VaryRows
          vary={spec.vary}
          change={(vary) => change({ ...spec, vary })}
          twoDirections={spec.second !== null}
          placeUnit="angle"
        />
      </Section>
      <Section title="pattern.skipSection" icon="circularPattern">
        <SkipList skip={spec.skip} hint="pattern.skipHint" change={(skip) => change({ ...spec, skip })} />
      </Section>
    </>
  );
}

/** The numbers of the arm `which` of a circular pattern: its angle, its number of instances and their increment. */
function armNumbers(which: OfTwo): Revived<FeatureParameter>[] {
  return [
    { type: 'spacing', direction: which },
    { type: 'count', direction: which },
    { type: 'increment', direction: which },
  ];
}

/**
 * The numbers of a circular pattern: per arm of its own its angle, its number of instances and the increment of its
 * angle; the places of its modified instances.
 */
function circularNumbers(spec: CircularSpec): readonly Revived<FeatureParameter>[] {
  return [
    ...armNumbers('first'),
    ...(spec.second?.type === 'own' ? armNumbers('second') : []),
    ...modifiedPlaceNumbers(spec.vary),
  ];
}

/** The circular pattern in the registry. */
export const CIRCULAR_PATTERN_FEATURE: FeatureModule<'circularPattern'> = {
  kind: 'circularPattern',
  icon: 'circularPattern',
  label: 'token.CircularPattern',
  numbers: circularNumbers,
  fields: () => [AXIS, ...allSeedFields(SEED)],
  previewable: complete,
  previewModes: true,
  kernelDecides: false,
  focus: null,
  complete,
  Page: CircularPatternPage,
  measures: null,
  markers: instanceMarkers,
  manipulator: null,
  commands: [
    command({
      id: 'circularPattern',
      icon: 'circularPattern',
      label: 'token.CircularPattern',
      tip: 'tip.circularPattern',
      enabled: (context) => inModel(context) && hasBody(context.state),
      run: ({ app, ui, state }) => openPage(app, ui, CIRCULAR_PATTERN_FEATURE, newCircularPattern(state), null),
    }),
  ],
  defaultPreview: ghostPreview,
  toolbar: ['circularPattern'],
  group: 'copies',
  tabs: ON_BOTH_TABS,
  treeMenu: [],
  placement: null,
  open: null,
};
