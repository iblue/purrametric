// The transform feature: bodies moved by one similarity, in place or as copies. The motion is a translation by a
// vector, along a direction by a distance, from one point to another, a rotation about an axis, or a uniform scaling
// about a point. A moved body keeps
// its names; a copy is a body of its own. Bodies are picked by one of their faces; which direction or axis a picked
// object gives is the kernel's decision when the feature regenerates.
import type { FeatureParameter, Motion, Revived } from '@purrametric/protocol';
import type { AppState } from '@purrametric/store';

import { command, hasBody, inModel } from '../commands/command';
import { CheckField, ChoiceField, type ChoiceOption, MeasureField, Section, SelectionBox } from './fields';
import {
  type FeatureModule,
  type FeaturePageProps,
  ghostPreview,
  nameListField,
  ON_BOTH_TABS,
  openPage,
  pickedBody,
  type SpecField,
  type SpecOf,
  startingBodies,
} from './feature-module';
import { type Axis, AxisRow, axisChoiceField } from './pattern';
import { DEFAULT_POINT_CHOICE, type PointPick, pointChoiceField } from './plane-choice';

type TransformSpec = SpecOf<'transform'>;
type Move = Revived<Motion>;
type MotionKind = Move['type'];

/** The direction or the axis of a new motion, and what it falls back to when its object is removed: Z. */
const DEFAULT_AXIS: Axis = { type: 'base', axis: 'Z' };

/** The distance of a new translation along a direction in millimetres: a step that shows on a part of usual size. */
export const DEFAULT_DISTANCE = 10;

/** The angle of a new rotation, in radians: a quarter turn. */
export const DEFAULT_ANGLE = Math.PI / 2;

/** The factor of a new scaling: twice as large, a change that shows and is undone by halving. */
export const DEFAULT_FACTOR = 2;

/** The codes of the errors of the numbers of a motion. */
const NUMBER_FAILURES: ReadonlySet<string> = new Set([
  'Parameter.MotionUndetermined',
  'Parameter.DistanceNegative',
  'Parameter.ScaleNotPositive',
]);

/** The options of the kind of motion. */
const MOTION_KINDS: readonly ChoiceOption<MotionKind>[] = [
  { value: 'translate', label: 'transform.motion.translate' },
  { value: 'along', label: 'transform.motion.along' },
  { value: 'between', label: 'transform.motion.between' },
  { value: 'rotate', label: 'transform.motion.rotate' },
  { value: 'scale', label: 'transform.motion.scale' },
];

/** The field of the bodies to move, each picked by one of its faces; a pick toggles one. */
const BODIES = nameListField<TransformSpec>(
  { id: 'bodies', label: 'transform.bodies', hint: 'transform.bodiesHint', kinds: ['face'] },
  (spec) => spec.bodies,
  (spec, bodies) => ({ ...spec, bodies }),
  (hit, _, state) => pickedBody(hit, state),
);

/** The field of the direction of a translation along a direction; on another motion it holds nothing. */
const DIRECTION = axisChoiceField<TransformSpec>(
  { id: 'direction', label: 'pattern.direction', hint: 'pattern.directionHint' },
  (spec) => (spec.motion.type === 'along' ? spec.motion.direction : DEFAULT_AXIS),
  (spec, direction) => (spec.motion.type === 'along' ? { ...spec, motion: { ...spec.motion, direction } } : spec),
  DEFAULT_AXIS,
);

/** The field of the axis of a rotation; on another motion it holds nothing. */
const AXIS = axisChoiceField<TransformSpec>(
  { id: 'axis', label: 'pattern.axis', hint: 'pattern.axisHint' },
  (spec) => (spec.motion.type === 'rotate' ? spec.motion.axis : DEFAULT_AXIS),
  (spec, axis) => (spec.motion.type === 'rotate' ? { ...spec, motion: { ...spec.motion, axis } } : spec),
  DEFAULT_AXIS,
);

/** The field of one of the points of a translation from one point to another; on another motion it holds the origin. */
function betweenField(end: 'from' | 'to'): SpecField<TransformSpec> {
  return pointChoiceField<TransformSpec>(
    { id: end, label: end === 'from' ? 'transform.from' : 'transform.to' },
    (spec) => (spec.motion.type === 'between' ? spec.motion[end] : DEFAULT_POINT_CHOICE),
    (spec, point: PointPick) =>
      spec.motion.type === 'between' ? { ...spec, motion: { ...spec.motion, [end]: point } } : spec,
  );
}

const FROM = betweenField('from');
const TO = betweenField('to');

/** The field of the point a scaling keeps; on another motion it holds the origin. */
const CENTRE = pointChoiceField<TransformSpec>(
  { id: 'centre', label: 'transform.centre' },
  (spec) => (spec.motion.type === 'scale' ? spec.motion.centre : DEFAULT_POINT_CHOICE),
  (spec, centre: PointPick) => (spec.motion.type === 'scale' ? { ...spec, motion: { ...spec.motion, centre } } : spec),
);

/**
 * The selection fields of the parameters: the bodies, then those of the motion.
 *
 * # Preconditions
 * None.
 */
export function transformFields(spec: TransformSpec): readonly SpecField<TransformSpec>[] {
  switch (spec.motion.type) {
    case 'translate':
      return [BODIES];
    case 'along':
      return [BODIES, DIRECTION];
    case 'between':
      return [BODIES, FROM, TO];
    case 'rotate':
      return [BODIES, AXIS];
    case 'scale':
      return [BODIES, CENTRE];
  }
}

/**
 * The motion of a new kind `kind`: a translation by zero, by `DEFAULT_DISTANCE` along Z, from the origin to the
 * origin, by `DEFAULT_ANGLE` about Z, or a scaling by `DEFAULT_FACTOR` about the origin.
 *
 * # Preconditions
 * None.
 */
export function newMotion(kind: MotionKind): Move {
  switch (kind) {
    case 'translate':
      return { type: 'translate', vector: [0, 0, 0] };
    case 'along':
      return { type: 'along', direction: DEFAULT_AXIS, distance: DEFAULT_DISTANCE, flip: false };
    case 'between':
      return { type: 'between', from: DEFAULT_POINT_CHOICE, to: DEFAULT_POINT_CHOICE };
    case 'rotate':
      return { type: 'rotate', axis: DEFAULT_AXIS, angle: DEFAULT_ANGLE, flip: false };
    case 'scale':
      return { type: 'scale', centre: DEFAULT_POINT_CHOICE, factor: DEFAULT_FACTOR };
  }
}

/** Whether the feature has a body to move. */
export function complete(spec: TransformSpec): boolean {
  return spec.bodies.length > 0;
}

/**
 * The parameters of a new transform: the bodies to start with (`startingBodies`), moved by a translation by zero, not
 * copied.
 *
 * # Preconditions
 * None.
 */
export function newTransform(state: AppState): TransformSpec {
  return { type: 'transform', bodies: startingBodies(state), motion: newMotion('translate'), copy: false };
}

/** The axes of the world, in the order of the components of a vector. */
const COMPONENTS = [
  { index: 0, label: 'transform.dx', axis: 'x' },
  { index: 1, label: 'transform.dy', axis: 'y' },
  { index: 2, label: 'transform.dz', axis: 'z' },
] as const;

/** Properties of the rows of a motion. */
interface MotionRowsProps {
  readonly spec: TransformSpec;
  readonly failure: string | null;
  readonly change: (spec: TransformSpec) => void;
}

/** The rows of the motion of its kind. */
function MotionRows({ spec, failure, change }: MotionRowsProps) {
  const { motion } = spec;
  const invalid = failure !== null && NUMBER_FAILURES.has(failure);
  const set = (next: Move) => change({ ...spec, motion: next });
  switch (motion.type) {
    case 'translate':
      return (
        <>
          {COMPONENTS.map(({ index, label, axis }) => (
            <MeasureField
              key={label}
              label={label}
              number={{ type: 'vector', axis }}
              unit="length"
              range="any"
              value={motion.vector[index]}
              change={(value) => {
                const vector: [number, number, number] = [...motion.vector];
                vector[index] = value;
                set({ ...motion, vector });
              }}
              invalid={invalid}
            />
          ))}
        </>
      );
    case 'along':
      return (
        <>
          <AxisRow
            field={DIRECTION}
            spec={spec}
            change={change}
            axis={motion.direction}
            setAxis={(direction) => set({ ...motion, direction })}
            flip={motion.flip}
            setFlip={(flip) => set({ ...motion, flip })}
          />
          <MeasureField
            label="transform.distance"
            number={{ type: 'distance' }}
            unit="length"
            range="nonNegative"
            value={motion.distance}
            change={(distance) => set({ ...motion, distance })}
            invalid={invalid}
          />
        </>
      );
    case 'between':
      return (
        <>
          <SelectionBox field={FROM} spec={spec} change={change} />
          <SelectionBox field={TO} spec={spec} change={change} />
        </>
      );
    case 'rotate':
      return (
        <>
          <AxisRow
            field={AXIS}
            spec={spec}
            change={change}
            axis={motion.axis}
            setAxis={(axis) => set({ ...motion, axis })}
            flip={motion.flip}
            setFlip={(flip) => set({ ...motion, flip })}
          />
          <MeasureField
            label="transform.angle"
            number={{ type: 'angle' }}
            unit="angle"
            range="any"
            value={motion.angle}
            change={(angle) => set({ ...motion, angle })}
            invalid={invalid}
          />
        </>
      );
    case 'scale':
      return (
        <>
          <SelectionBox field={CENTRE} spec={spec} change={change} />
          <MeasureField
            label="transform.factor"
            number={{ type: 'factor' }}
            unit="factor"
            range="positive"
            value={motion.factor}
            change={(factor) => set({ ...motion, factor })}
            invalid={invalid}
          />
        </>
      );
  }
}

function TransformPage({ spec, failure, change }: FeaturePageProps<'transform'>) {
  return (
    <>
      <Section title="transform.bodiesSection" icon="transform">
        <SelectionBox field={BODIES} spec={spec} change={change} />
        <CheckField label="transform.copy" checked={spec.copy} change={(copy) => change({ ...spec, copy })} />
      </Section>
      <Section title="transform.motionSection" icon="transform">
        <ChoiceField
          label="transform.motion"
          value={spec.motion.type}
          options={MOTION_KINDS}
          change={(kind) => {
            if (kind !== spec.motion.type) {
              change({ ...spec, motion: newMotion(kind) });
            }
          }}
        />
        <MotionRows spec={spec} failure={failure} change={change} />
      </Section>
    </>
  );
}

/**
 * The numbers of a transform: the coordinates of a translation's vector, the distance along a direction, the angle of
 * a rotation, the factor of a scaling; none between two points.
 */
function transformNumbers(spec: TransformSpec): readonly Revived<FeatureParameter>[] {
  switch (spec.motion.type) {
    case 'translate':
      return [
        { type: 'vector', axis: 'x' },
        { type: 'vector', axis: 'y' },
        { type: 'vector', axis: 'z' },
      ];
    case 'along':
      return [{ type: 'distance' }];
    case 'rotate':
      return [{ type: 'angle' }];
    case 'scale':
      return [{ type: 'factor' }];
    case 'between':
      return [];
  }
}

/** The transform feature in the registry. */
export const TRANSFORM_FEATURE: FeatureModule<'transform'> = {
  kind: 'transform',
  icon: 'transform',
  label: 'token.Transform',
  numbers: transformNumbers,
  fields: transformFields,
  previewable: complete,
  previewModes: true,
  kernelDecides: false,
  focus: null,
  complete,
  Page: TransformPage,
  measures: null,
  markers: null,
  manipulator: null,
  commands: [
    command({
      id: 'transform',
      icon: 'transform',
      label: 'token.Transform',
      searchLabel: 'search.transform',
      tip: 'tip.transform',
      enabled: (context) => inModel(context) && hasBody(context.state),
      run: ({ app, ui, state }) => openPage(app, ui, TRANSFORM_FEATURE, newTransform(state), null),
    }),
  ],
  defaultPreview: ghostPreview,
  toolbar: ['transform'],
  group: 'copies',
  tabs: ON_BOTH_TABS,
  treeMenu: [],
  placement: null,
  open: null,
};
