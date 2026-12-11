// The linear pattern: copies of features or bodies along one or two directions; a copy of a body is a body of its own,
// a copy of features the features regenerated again there. A direction is an axis of the world or a picked object; the
// kernel takes the direction of a line or the normal of a plane from it.
import type { FeatureParameter, LinearDirection, OfTwo, Revived, UpTo, UpToGiven } from '@purrametric/protocol';
import type { AppState } from '@purrametric/store';

import { command, hasBody, inModel } from '../commands/command';
import { useUiContext } from '../context';
import {
  CheckField,
  ChoiceField,
  type ChoiceOption,
  DirectionToggle,
  MeasureField,
  Section,
  SelectionBox,
  WholeNumberField,
} from './fields';
import {
  type FeatureModule,
  type FeaturePageProps,
  ghostPreview,
  ON_BOTH_TABS,
  openPage,
  optionalNameField,
  type SpecField,
  type SpecOf,
} from './feature-module';
import { type Axis, AxisRow, axisChoiceField, instanceMarkers, MIN_INSTANCES, SkipList } from './pattern';
import { allSeedFields, SeedRows, seedComplete, seedFields, startingSeed } from './seed';
import { modifiedPlaceNumbers, NO_VARY, VaryRows } from './vary';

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

/** The code of the error of an increment where the direction does not give its spacing. */
const INCREMENT_FAILURE = 'Parameter.IncrementNotApplicable';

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

/** A direction of the pattern: the first, or the second while there is one. */
type Slot = 'first' | 'second';

/** The direction in `slot`; none for the second while there is none. */
function directionAt(spec: LinearSpec, slot: Slot): Direction | null {
  return slot === 'first' ? spec.first : spec.second;
}

/** The parameters with the direction in `slot` replaced; unchanged for the second while there is none. */
function withDirection(spec: LinearSpec, slot: Slot, direction: Direction): LinearSpec {
  if (slot === 'first') {
    return { ...spec, first: direction };
  }
  return spec.second === null ? spec : { ...spec, second: direction };
}

/** How far a direction reaches: spacing and instances as given, or up to a reference. */
type Extent = 'spacing' | 'upTo';

/** The options of how far a direction reaches. */
const EXTENTS: readonly ChoiceOption<Extent>[] = [
  { value: 'spacing', label: 'pattern.extent.spacing' },
  { value: 'upTo', label: 'pattern.extent.upTo' },
];

/** The options of which number of a direction up to a reference is given. */
const GIVEN: readonly ChoiceOption<UpToGiven>[] = [
  { value: 'spacing', label: 'pattern.given.spacing' },
  { value: 'count', label: 'pattern.given.count' },
];

/** The id of the field of the reference a direction reaches up to. */
function upToFieldId(slot: Slot): string {
  return `${slot}UpTo`;
}

/**
 * The direction with the reference `reference` to reach up to: that of its reach replaced, or a new reach with no
 * offset, the spacing given and measured from the centre of the seed.
 *
 * # Preconditions
 * None.
 */
export function upToReference(direction: Direction, reference: number): Direction {
  const reach: Revived<UpTo> = direction.upTo ?? {
    reference,
    offset: 0,
    reverseOffset: false,
    given: 'spacing',
    from: null,
  };
  return { ...direction, upTo: { ...reach, reference } };
}

/**
 * The field of the reference the direction in `slot` reaches up to: a vertex or a point of a sketch, a planar face or
 * a construction plane. Picking one makes the direction reach up to it; removing it gives the direction spacing and
 * instances again.
 */
function upToField(slot: Slot): SpecField<LinearSpec> {
  return optionalNameField<LinearSpec>(
    {
      id: upToFieldId(slot),
      label: 'pattern.reference',
      hint: 'pattern.referenceHint',
      kinds: ['vertex', 'sketchPoint', 'face', 'plane'],
    },
    (spec) => directionAt(spec, slot)?.upTo?.reference ?? null,
    (spec, reference) => {
      const direction = directionAt(spec, slot);
      if (direction === null) {
        return spec;
      }
      return withDirection(
        spec,
        slot,
        reference === null ? { ...direction, upTo: null } : upToReference(direction, reference),
      );
    },
  );
}

/** The field of the point of the seed the direction in `slot` measures from; empty for the centre of the seed. */
function fromField(slot: Slot): SpecField<LinearSpec> {
  return optionalNameField<LinearSpec>(
    { id: `${slot}From`, label: 'pattern.from', hint: 'pattern.fromHint', kinds: ['vertex', 'sketchPoint'] },
    (spec) => directionAt(spec, slot)?.upTo?.from ?? null,
    (spec, from) => {
      const direction = directionAt(spec, slot);
      return direction?.upTo ? withDirection(spec, slot, { ...direction, upTo: { ...direction.upTo, from } }) : spec;
    },
  );
}

/** The fields of the reaches of the directions, by direction. */
const UP_TO: Readonly<
  Record<Slot, { readonly reference: SpecField<LinearSpec>; readonly from: SpecField<LinearSpec> }>
> = {
  first: { reference: upToField('first'), from: fromField('first') },
  second: { reference: upToField('second'), from: fromField('second') },
};

/** The fields of the reaches of the directions the parameters have. */
function upToFields(spec: LinearSpec): readonly SpecField<LinearSpec>[] {
  const slots: readonly Slot[] = spec.second === null ? ['first'] : ['first', 'second'];
  return slots.flatMap((slot) => [UP_TO[slot].reference, UP_TO[slot].from]);
}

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
    upTo: null,
    increment: 0,
    varySketch: false,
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
    first: {
      direction: DEFAULT_DIRECTION,
      flip: false,
      spacing: DEFAULT_LINEAR_SPACING,
      count: DEFAULT_LINEAR_COUNT,
      upTo: null,
      increment: 0,
      varySketch: false,
    },
    second: null,
    seedOnly: false,
    skip: [],
    propagate: false,
    vary: NO_VARY,
  };
}

/** Properties of the rows of one direction. */
interface DirectionRowsProps {
  readonly field: SpecField<LinearSpec>;
  readonly slot: Slot;
  readonly spec: LinearSpec;
  readonly awaiting: readonly string[];
  readonly change: (spec: LinearSpec, awaiting?: readonly string[]) => void;
  readonly failure: string | null;
  readonly direction: Direction;
}

/**
 * The rows of one direction: where it runs, and how far: the spacing and the number of instances, or up to a
 * reference with its offset, the number given and the point of the seed it is measured from. Choosing up to a
 * reference awaits the pick of the reference; until then the direction keeps its spacing and instances.
 */
function DirectionRows({ field, slot, spec, awaiting, change, failure, direction }: DirectionRowsProps) {
  const { ui } = useUiContext();
  const set = (next: Direction) => change(withDirection(spec, slot, next));
  const id = upToFieldId(slot);
  const extent: Extent = direction.upTo !== null || awaiting.includes(id) ? 'upTo' : 'spacing';
  const { upTo } = direction;
  const given = upTo?.given ?? 'spacing';
  const spacing = (
    <MeasureField
      label="pattern.spacing"
      number={{ type: 'spacing', direction: slot }}
      unit="length"
      value={direction.spacing}
      change={(next) => set({ ...direction, spacing: next })}
      invalid={failure === SPACING_FAILURE}
    />
  );
  const count = (
    <WholeNumberField
      label="pattern.count"
      number={{ type: 'count', direction: slot }}
      value={direction.count}
      min={MIN_INSTANCES}
      change={(next) => set({ ...direction, count: next })}
      invalid={failure === COUNT_FAILURE}
    />
  );
  return (
    <>
      <AxisRow
        field={field}
        spec={spec}
        change={change}
        axis={direction.direction}
        setAxis={(axis) => set({ ...direction, direction: axis })}
        flip={direction.flip}
        setFlip={(flip) => set({ ...direction, flip })}
      />
      {direction.direction.type === 'dimension' && (
        <CheckField
          label="pattern.varySketch"
          checked={direction.varySketch}
          change={(varySketch) => set({ ...direction, varySketch })}
        />
      )}
      <ChoiceField
        label="pattern.extent"
        value={extent}
        options={EXTENTS}
        change={(next) => {
          if (next === 'upTo') {
            ui.setState({ activeField: id });
            change(spec, [...awaiting.filter((a) => a !== id), id]);
          } else {
            change(
              withDirection(spec, slot, { ...direction, upTo: null }),
              awaiting.filter((a) => a !== id),
            );
          }
        }}
      />
      {extent === 'spacing' && (
        <>
          {spacing}
          {count}
          <MeasureField
            label="pattern.increment"
            number={{ type: 'increment', direction: slot }}
            unit="length"
            range="any"
            value={direction.increment}
            change={(increment) => set({ ...direction, increment })}
            invalid={failure === INCREMENT_FAILURE}
          />
        </>
      )}
      {extent === 'upTo' && (
        <>
          <SelectionBox field={UP_TO[slot].reference} spec={spec} change={change} />
          {upTo !== null && (
            <>
              <MeasureField
                label="pattern.offset"
                number={{ type: 'upToOffset', direction: slot }}
                unit="length"
                range="nonNegative"
                value={upTo.offset}
                change={(offset) => set({ ...direction, upTo: { ...upTo, offset } })}
                leading={
                  <DirectionToggle
                    pressed={upTo.reverseOffset}
                    change={(reverseOffset) => set({ ...direction, upTo: { ...upTo, reverseOffset } })}
                  />
                }
              />
              <ChoiceField
                label="pattern.given"
                value={given}
                options={GIVEN}
                change={(next) => set({ ...direction, upTo: { ...upTo, given: next } })}
              />
              {given === 'spacing' ? spacing : count}
              <SelectionBox field={UP_TO[slot].from} spec={spec} change={change} />
            </>
          )}
        </>
      )}
    </>
  );
}

function LinearPatternPage({ spec, awaiting, failure, change }: FeaturePageProps<'linearPattern'>) {
  const { second } = spec;
  return (
    <>
      <Section title="pattern.first" icon="linearPattern">
        <DirectionRows
          field={FIRST}
          slot="first"
          spec={spec}
          awaiting={awaiting}
          change={change}
          failure={failure}
          direction={spec.first}
        />
      </Section>
      <Section title="pattern.second" icon="linearPattern">
        <CheckField
          label="pattern.useSecond"
          checked={second !== null}
          change={(on) =>
            change(
              { ...spec, second: on ? secondAcross(spec.first) : null },
              awaiting.filter((a) => a !== upToFieldId('second')),
            )
          }
        />
        {second !== null && (
          <>
            <DirectionRows
              field={SECOND}
              slot="second"
              spec={spec}
              awaiting={awaiting}
              change={change}
              failure={failure}
              direction={second}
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
      <Section title="pattern.varySection" icon="solidBody">
        <VaryRows
          vary={spec.vary}
          change={(vary) => change({ ...spec, vary })}
          twoDirections={spec.second !== null}
          placeUnit="length"
        />
      </Section>
      <Section title="pattern.skipSection" icon="linearPattern">
        <SkipList skip={spec.skip} hint="pattern.skipHint" change={(skip) => change({ ...spec, skip })} />
      </Section>
    </>
  );
}

/**
 * The numbers of the direction `direction`, the `which` one of a linear pattern: its spacing, its number of instances,
 * the increment of its spacing and, if it goes up to a reference, the offset from it.
 */
function directionNumbers(direction: Direction, which: OfTwo): Revived<FeatureParameter>[] {
  return [
    { type: 'spacing', direction: which },
    { type: 'count', direction: which },
    { type: 'increment', direction: which },
    ...(direction.upTo === null ? [] : [{ type: 'upToOffset', direction: which } as const]),
  ];
}

/**
 * The numbers of a linear pattern: per direction its spacing, its number of instances, the increment of its spacing
 * and the offset from the reference it goes up to; the places of its modified instances.
 */
function linearNumbers(spec: LinearSpec): readonly Revived<FeatureParameter>[] {
  return [
    ...directionNumbers(spec.first, 'first'),
    ...(spec.second === null ? [] : directionNumbers(spec.second, 'second')),
    ...modifiedPlaceNumbers(spec.vary),
  ];
}

/** The linear pattern in the registry. */
export const LINEAR_PATTERN_FEATURE: FeatureModule<'linearPattern'> = {
  kind: 'linearPattern',
  icon: 'linearPattern',
  label: 'token.LinearPattern',
  numbers: linearNumbers,
  fields: (spec) => [
    ...(spec.second === null ? [FIRST] : [FIRST, SECOND]),
    ...upToFields(spec),
    ...allSeedFields(SEED),
  ],
  previewable: complete,
  previewModes: true,
  kernelDecides: false,
  focus: null,
  complete,
  Page: LinearPatternPage,
  measures: null,
  markers: instanceMarkers,
  manipulator: null,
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
  group: 'copies',
  tabs: ON_BOTH_TABS,
  treeMenu: [],
  placement: null,
  open: null,
};
