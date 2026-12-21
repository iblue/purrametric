// The helix feature: a construction curve that winds about the axis of a circle (of a sketch, or an edge on a circle),
// starting on it, by two of its pitch, height and revolutions, right- or left-handed, from a start angle, optionally
// tapered. Its commands (a new helix, hide or show it) and how it is placed on a circle from the context menu.
import type { FeatureParameter, HelixSize, NameId, Revived } from '@purrametric/protocol';
import { type AppState, inputView, viewObjects } from '@purrametric/store';

import { command, inModel } from '../commands/command';
import type { MessageKey } from '../i18n/i18n';
import { CheckField, ChoiceField, type ChoiceOption, MeasureField, Section, SelectionBox } from './fields';
import { RADIANS_PER_DEGREE } from './expression';
import {
  type FeatureModule,
  type FeaturePageProps,
  ghostPreview,
  ON_BOTH_TABS,
  openPage,
  optionalNameField,
  type PickedObject,
  type SelectionField,
  type SpecOf,
} from './feature-module';
import { CURVE_KINDS, hideCommands, ofKinds } from './hiding';

type HelixSpec = SpecOf<'helix'>;

/** The ways a helix is sized: by two of its pitch, its height and its number of revolutions. */
export type HelixSizeType = HelixSize['type'];

/**
 * The pitch of a new helix in millimetres: 5 mm, the rise per turn of a small spring or a coarse thread, in proportion
 * to a circle of a few millimetres to a few centimetres.
 */
export const DEFAULT_HELIX_PITCH = 5;

/** The revolutions of a new helix: 3, enough turns that the curve reads as a helix and not as an arc. */
export const DEFAULT_HELIX_REVOLUTIONS = 3;

/** The start angle of a new helix in radians: none, it starts on the x axis of its circle. */
export const DEFAULT_HELIX_START_ANGLE = 0;

/** The angle in degrees a taper starts with when it is turned on. */
const DEFAULT_TAPER_DEGREES = 5;

/**
 * The angle of a new taper on the wire, in radians: 5°, enough that the change of radius shows over a few turns,
 * small enough that a helix of the default size keeps a radius on a circle of a few millimetres.
 */
export const DEFAULT_HELIX_TAPER_ANGLE = DEFAULT_TAPER_DEGREES * RADIANS_PER_DEGREE;

/** The codes of the errors of the size, and of the taper and the radius it leaves at the end. */
const SIZE_FAILURE = 'Parameter.HelixSize';
const TAPER_FAILURES: ReadonlySet<string> = new Set(['Parameter.HelixTaper', 'Parameter.HelixRadius']);

/** The ways to size a helix, as the page offers them. */
const SIZE_TYPES: readonly ChoiceOption<HelixSizeType>[] = [
  { value: 'pitchRevolutions', label: 'helix.size.pitchRevolutions' },
  { value: 'heightRevolutions', label: 'helix.size.heightRevolutions' },
  { value: 'heightPitch', label: 'helix.size.heightPitch' },
];

/** The hands of a helix. */
type Hand = 'right' | 'left';

/** The hands, as the page offers them. */
const HANDS: readonly ChoiceOption<Hand>[] = [
  { value: 'right', label: 'helix.hand.right' },
  { value: 'left', label: 'helix.hand.left' },
];

/**
 * The taper of a helix as the page shows it: the half angle of its cone, above 0 and below a right angle, and whether
 * it widens as it rises (outward) or narrows.
 */
export interface HelixTaper {
  readonly angle: number;
  readonly outward: boolean;
}

/** The taper a helix gets when the page turns it on: the default angle, outward. */
const NEW_TAPER: HelixTaper = { angle: DEFAULT_HELIX_TAPER_ANGLE, outward: true };

/**
 * The taper of a helix as the page shows it, from its signed half angle on the wire: none for 0, else the size of the
 * angle, outward where it is positive.
 *
 * # Preconditions
 * None.
 */
export function taperOf(spec: HelixSpec): HelixTaper | null {
  return spec.taper === 0 ? null : { angle: Math.abs(spec.taper), outward: spec.taper > 0 };
}

/**
 * The parameters with the taper the page set: the signed half angle on the wire, positive outward, negative inward, 0
 * for none.
 *
 * # Preconditions
 * The angle of `taper` is above 0.
 */
export function withTaper(spec: HelixSpec, taper: HelixTaper | null): HelixSpec {
  return { ...spec, taper: taper === null ? 0 : taper.outward ? taper.angle : -taper.angle };
}

/** The pitch, the height and the number of revolutions of a size: the two it gives and the third that follows. */
interface SizeValues {
  readonly pitch: number;
  readonly height: number;
  readonly revolutions: number;
}

/** The three values of a size: the height is the pitch times the revolutions. */
function sizeValues(size: HelixSize): SizeValues {
  switch (size.type) {
    case 'pitchRevolutions':
      return { pitch: size.pitch, height: size.pitch * size.revolutions, revolutions: size.revolutions };
    case 'heightRevolutions':
      return { pitch: size.height / size.revolutions, height: size.height, revolutions: size.revolutions };
    case 'heightPitch':
      return { pitch: size.pitch, height: size.height, revolutions: size.height / size.pitch };
  }
}

/**
 * The size of the same helix by another two of its values (see `HelixSizeType`): the third value follows from the two
 * given before, so that switching the way does not change the curve.
 *
 * # Preconditions
 * The values of `size` are positive and finite.
 */
export function withSizeType(size: HelixSize, type: HelixSizeType): HelixSize {
  const { pitch, height, revolutions } = sizeValues(size);
  switch (type) {
    case 'pitchRevolutions':
      return { type, pitch, revolutions };
    case 'heightRevolutions':
      return { type, height, revolutions };
    case 'heightPitch':
      return { type, height, pitch };
  }
}

/**
 * Whether an object of the input view is a circle or an arc: a curve of a sketch or an edge whose curve the kernel
 * reports as a circle.
 *
 * # Preconditions
 * None.
 */
export function isCircle(state: AppState, name: NameId): boolean {
  const object = viewObjects(inputView(state)).get(name);
  return object !== undefined && 'curve' in object && object.curve === 'circle';
}

/** The field of the circle the helix starts on: one curve of a sketch or edge, which a new pick replaces. */
const CIRCLE: SelectionField<'helix'> = optionalNameField(
  { id: 'circle', label: 'helix.circle', hint: 'helix.circleHint', kinds: ['sketchCurve', 'edge'] },
  (spec) => spec.circle,
  (spec, circle) => ({ ...spec, circle }),
);

/**
 * Whether the parameters can make a helix as far as the page sees: its circle is picked. Whether the object is a circle
 * and the values fit is the kernel's decision.
 *
 * # Preconditions
 * None.
 */
export function helixComplete({ circle }: HelixSpec): boolean {
  return circle !== null;
}

/**
 * The parameters of a new helix: on `on` if it is a curve of a sketch or an edge (e.g. the circle a context menu was
 * opened on), else awaiting its circle; by its pitch and revolutions, right-handed, from the x axis of its circle,
 * along the circle's normal and without a taper.
 *
 * # Preconditions
 * None.
 */
export function newHelix(on: PickedObject | null = null): HelixSpec {
  const circle = on !== null && (on.kind === 'sketchCurve' || on.kind === 'edge') ? on.name : null;
  return {
    type: 'helix',
    circle,
    size: { type: 'pitchRevolutions', pitch: DEFAULT_HELIX_PITCH, revolutions: DEFAULT_HELIX_REVOLUTIONS },
    taper: 0,
    leftHanded: false,
    startAngle: DEFAULT_HELIX_START_ANGLE,
    reverse: false,
  };
}

/** The label of each value of a size. */
const SIZE_LABELS: Readonly<Record<keyof SizeValues, MessageKey>> = {
  pitch: 'helix.pitch',
  height: 'helix.height',
  revolutions: 'helix.revolutions',
};

/** Properties of the field of one value of a size. */
interface SizeFieldProps {
  readonly value: keyof SizeValues;
  readonly size: HelixSize;
  readonly invalid: boolean;
  readonly change: (size: HelixSize) => void;
}

/** The field of one of the two values a size gives: a length in millimetres, or a number of revolutions. */
function SizeField({ value, size, invalid, change }: SizeFieldProps) {
  const values = sizeValues(size);
  return (
    <MeasureField
      label={SIZE_LABELS[value]}
      number={{ type: value }}
      unit={value === 'revolutions' ? 'revolutions' : 'length'}
      value={values[value]}
      change={(entered) => change(sized(size, value, entered))}
      invalid={invalid}
    />
  );
}

/** The two values each way of sizing gives, in the order the page shows them. */
const SIZE_FIELDS: Readonly<Record<HelixSizeType, readonly [keyof SizeValues, keyof SizeValues]>> = {
  pitchRevolutions: ['pitch', 'revolutions'],
  heightRevolutions: ['height', 'revolutions'],
  heightPitch: ['height', 'pitch'],
};

/**
 * The size with one of the two values it gives set to `entered`.
 *
 * # Preconditions
 * `value` is one of the two values `size` gives (see `SIZE_FIELDS`).
 */
function sized(size: HelixSize, value: keyof SizeValues, entered: number): HelixSize {
  const values = { ...sizeValues(size), [value]: entered };
  switch (size.type) {
    case 'pitchRevolutions':
      return { type: size.type, pitch: values.pitch, revolutions: values.revolutions };
    case 'heightRevolutions':
      return { type: size.type, height: values.height, revolutions: values.revolutions };
    case 'heightPitch':
      return { type: size.type, height: values.height, pitch: values.pitch };
  }
}

function HelixPage({ spec, failure, change }: FeaturePageProps<'helix'>) {
  const taper = taperOf(spec);
  const sizeFailed = failure === SIZE_FAILURE;
  const taperFailed = failure !== null && TAPER_FAILURES.has(failure);
  const changeSize = (size: HelixSize) => change({ ...spec, size });
  const changeTaper = (next: HelixTaper | null) => change(withTaper(spec, next));
  return (
    <Section title="helix.definitionSection" icon="helix">
      <SelectionBox field={CIRCLE} spec={spec} change={change} />
      <ChoiceField
        label="helix.definedBy"
        value={spec.size.type}
        options={SIZE_TYPES}
        change={(type) => changeSize(withSizeType(spec.size, type))}
      />
      {SIZE_FIELDS[spec.size.type].map((value) => (
        <SizeField key={value} value={value} size={spec.size} invalid={sizeFailed} change={changeSize} />
      ))}
      <ChoiceField
        label="helix.hand"
        value={spec.leftHanded ? 'left' : 'right'}
        options={HANDS}
        change={(hand) => change({ ...spec, leftHanded: hand === 'left' })}
      />
      <MeasureField
        label="helix.startAngle"
        number={{ type: 'startAngle' }}
        unit="angle"
        range="any"
        value={spec.startAngle}
        change={(startAngle) => change({ ...spec, startAngle })}
      />
      <CheckField label="pm.reverse" checked={spec.reverse} change={(reverse) => change({ ...spec, reverse })} />
      <CheckField label="helix.taper" checked={taper !== null} change={(on) => changeTaper(on ? NEW_TAPER : null)} />
      {taper !== null && (
        <>
          <MeasureField
            label="helix.taperAngle"
            number={{ type: 'taper' }}
            unit="angle"
            range="acute"
            value={taper.angle}
            change={(angle) => changeTaper({ ...taper, angle })}
            invalid={taperFailed}
          />
          <CheckField
            label="helix.taperOutward"
            checked={taper.outward}
            change={(outward) => changeTaper({ ...taper, outward })}
          />
        </>
      )}
    </Section>
  );
}

/** The numbers of a helix: the two values of its size, its taper and the angle it starts at. */
function helixNumbers(spec: HelixSpec): readonly Revived<FeatureParameter>[] {
  const size: Revived<FeatureParameter>[] =
    spec.size.type === 'pitchRevolutions'
      ? [{ type: 'pitch' }, { type: 'revolutions' }]
      : spec.size.type === 'heightRevolutions'
        ? [{ type: 'height' }, { type: 'revolutions' }]
        : [{ type: 'pitch' }, { type: 'height' }];
  return [...size, { type: 'taper' }, { type: 'startAngle' }];
}

/** The helix feature in the registry. */
export const HELIX_FEATURE: FeatureModule<'helix'> = {
  kind: 'helix',
  icon: 'helix',
  label: 'token.Helix',
  numbers: helixNumbers,
  fields: () => [CIRCLE],
  previewable: helixComplete,
  // A helix has a curve to show once its circle is picked.
  previewModes: true,
  kernelDecides: false,
  focus: null,
  complete: helixComplete,
  Page: HelixPage,
  measures: null,
  markers: null,
  manipulator: null,
  commands: [
    command({
      id: 'helix',
      icon: 'helix',
      label: 'token.Helix',
      tip: 'tip.helix',
      enabled: inModel,
      run: ({ app, ui, uiState }) => openPage(app, ui, HELIX_FEATURE, newHelix(uiState.menu?.target ?? null), null),
    }),
    // The commands of every curve feature, as the sketch's are of every sketch.
    ...hideCommands(
      ofKinds(CURVE_KINDS),
      { id: 'hideCurve', label: 'command.hideCurve', tip: 'tip.hideCurve' },
      { id: 'showCurve', label: 'command.showCurve', tip: 'tip.showCurve' },
    ),
  ],
  defaultPreview: ghostPreview,
  toolbar: ['helix'],
  group: 'reference',
  tabs: ON_BOTH_TABS,
  treeMenu: ['hideCurve', 'showCurve'],
  placement: {
    command: 'helix',
    spec: (state, on) =>
      (on.kind === 'sketchCurve' || on.kind === 'edge') && isCircle(state, on.name) ? newHelix(on) : null,
  },
  open: null,
};
