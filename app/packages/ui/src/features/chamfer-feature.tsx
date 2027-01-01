// The chamfer feature: sets of edges (or faces, whose edges are cut) with a measure each, equal offsets, two offsets, or
// an offset and an angle, the side the measure refers to, and whether edges that continue a chosen edge tangentially are
// taken along. The chamfer overflows only by a notch, so it has no choice of the overflow.
import type { ChamferMeasure, ChamferSet, FeatureParameter, Revived } from '@purrametric/protocol';
import type { AppState } from '@purrametric/store';

import { command, hasBody, inModel } from '../commands/command';
import { AddSetButton, newTargets, RemoveSetButton, setField as blendSetField, withSet } from './blend-sets';
import { RIGHT_ANGLE } from './expression';
import {
  CheckField,
  ChoiceField,
  type ChoiceOption,
  DirectionToggle,
  MeasureField,
  Section,
  SelectionBox,
} from './fields';
import {
  type FeatureMeasures,
  type FeatureModule,
  type FeaturePageProps,
  ghostPreview,
  openPage,
  type PickedObject,
  type SelectionField,
  type SpecOf,
  ON_FEATURES_TAB,
} from './feature-module';

type ChamferSpec = SpecOf<'chamfer'>;
type CutSet = Revived<ChamferSet>;
type Measure = Revived<ChamferMeasure>;
type MeasureKind = Measure['type'];

/** The width of a new set in millimetres: a small cut that shows on a part of usual size. */
export const DEFAULT_CHAMFER_WIDTH = 1;

/** The angle of a measure that gets one in radians: 45°, the angle of equal offsets at a right-angled edge. */
export const DEFAULT_CHAMFER_ANGLE = Math.PI / 4;

/** The codes of the errors the angle of a measure is why a chamfer failed: its field is marked. */
const ANGLE_FAILURES: ReadonlySet<string> = new Set([
  'Parameter.ChamferAngleOutOfRange',
  'Operation.Blend.AngleMisses',
]);

const KIND_OPTIONS: readonly ChoiceOption<MeasureKind>[] = [
  { value: 'equal', label: 'chamfer.measure.equal' },
  { value: 'twoOffsets', label: 'chamfer.measure.twoOffsets' },
  { value: 'offsetAngle', label: 'chamfer.measure.offsetAngle' },
];

/**
 * The measure with another kind, keeping what both have: the first length and the side; a new second offset takes the
 * first, a new angle `DEFAULT_CHAMFER_ANGLE`, which both give equal offsets at a right-angled edge.
 *
 * # Preconditions
 * None.
 */
export function measureOfKind(measure: Measure, kind: MeasureKind): Measure {
  const width = measure.type === 'twoOffsets' ? measure.first : measure.width;
  const flip = measure.type === 'equal' ? false : measure.flip;
  switch (kind) {
    case 'equal':
      return { type: 'equal', width };
    case 'twoOffsets':
      return { type: 'twoOffsets', first: width, second: width, flip };
    case 'offsetAngle':
      return { type: 'offsetAngle', width, angle: DEFAULT_CHAMFER_ANGLE, flip };
  }
}

/** The measure with the side swapped; a measure with equal offsets has no side. */
function measureWithFlip(measure: Measure, flip: boolean): Measure {
  return measure.type === 'equal' ? measure : { ...measure, flip };
}

/** The set the kernel's name of a number of a chamfer belongs to, if the number is one of a chamfer. */
function setOf(spec: ChamferSpec, parameter: Revived<FeatureParameter>): CutSet | null {
  return 'set' in parameter ? (spec.sets[parameter.set] ?? null) : null;
}

/** The numbers of the measures of a chamfer: per set its first length and a second length or an angle. */
export const CHAMFER_MEASURES: FeatureMeasures<ChamferSpec> = {
  unit: (parameter) => (parameter.type === 'chamferAngle' ? 'angle' : 'length'),
  range: (parameter) => (parameter.type === 'chamferAngle' ? 'acute' : 'positive'),
  value(spec, parameter) {
    const measure = setOf(spec, parameter)?.measure;
    switch (parameter.type) {
      case 'chamferFirst':
        return measure === undefined ? null : measure.type === 'twoOffsets' ? measure.first : measure.width;
      case 'chamferSecond':
        return measure?.type === 'twoOffsets' ? measure.second : null;
      case 'chamferAngle':
        return measure?.type === 'offsetAngle' ? measure.angle : null;
      case 'extent':
      case 'first':
      case 'second':
      case 'size':
      case 'controlSize':
      case 'controlRho':
      case 'controlFraction':
      case 'distance':
      case 'angle':
      case 'twist':
      case 'holeDiameter':
      case 'holeDepth':
      case 'headDiameter':
      case 'headDepth':
      case 'endOffset':
      case 'startOffset':
      case 'draft':
      case 'secondDraft':
      case 'conicShape':
      case 'curvatureShape':
      case 'headAngle':
      case 'tipAngle':
      case 'threadDiameter':
      case 'threadPitch':
      case 'threadDepth':
      case 'engagement':
      case 'pitch':
      case 'height':
      case 'revolutions':
      case 'taper':
      case 'startAngle':
      case 'spacing':
      case 'count':
      case 'increment':
      case 'upToOffset':
      case 'modifiedPlace':
      case 'thickness':
      case 'secondThickness':
      case 'strength':
      case 'vector':
      case 'factor':
      case 'share':
      case 'degree':
      case 'controlPoints':
      case 'tolerance':
      case 'moveOffset':
      case 'moveWeight':
      case 'width':
      case 'moveRadius':
      case 'softness':
      case 'tension':
      case 'fullness':
        return null;
    }
  },
  withValue(spec, parameter, value) {
    const set = setOf(spec, parameter);
    if (set === null || !('set' in parameter)) {
      return spec;
    }
    const { measure } = set;
    const changed = ((): Measure => {
      if (parameter.type === 'chamferSecond' && measure.type === 'twoOffsets') {
        return { ...measure, second: value };
      }
      if (parameter.type === 'chamferAngle' && measure.type === 'offsetAngle') {
        return { ...measure, angle: value };
      }
      if (parameter.type !== 'chamferFirst') {
        return measure;
      }
      return measure.type === 'twoOffsets' ? { ...measure, first: value } : { ...measure, width: value };
    })();
    return withSet<CutSet, ChamferSpec>(spec, parameter.set, { ...set, measure: changed });
  },
};

/** The selection field of the set at an index. */
function setField(index: number): SelectionField<'chamfer'> {
  return blendSetField<CutSet, ChamferSpec>(index, { label: 'chamfer.targets', hint: 'chamfer.targetsHint' });
}

/** Whether the numbers of a measure are valid: positive lengths and an acute angle. The kernel decides the rest. */
function validMeasure(measure: Measure): boolean {
  switch (measure.type) {
    case 'equal':
      return measure.width > 0;
    case 'twoOffsets':
      return measure.first > 0 && measure.second > 0;
    case 'offsetAngle':
      return measure.width > 0 && measure.angle > 0 && measure.angle < RIGHT_ANGLE;
  }
}

/** Whether every set has targets and a valid measure. */
function complete(spec: ChamferSpec): boolean {
  return spec.sets.length > 0 && spec.sets.every((set) => set.targets.length > 0 && validMeasure(set.measure));
}

/**
 * The parameters of a new chamfer: one set with equal offsets of the default width, taking tangent edges along, with a
 * flat face where three chamfers close a corner, that cuts `on` if it is an edge (e.g. what a context menu was opened
 * on), else the selected edges and faces. The page keeps the corner of a chamfer it edits and does not offer it: the
 * mitre is what a translated part of the earlier application holds.
 *
 * # Preconditions
 * None.
 */
export function newChamfer(state: AppState, on: PickedObject | null = null): ChamferSpec {
  return {
    type: 'chamfer',
    sets: [{ targets: newTargets(state, on), measure: { type: 'equal', width: DEFAULT_CHAMFER_WIDTH } }],
    propagate: true,
    propagatesOver: 'bodyAsRounded',
    corner: 'face',
  };
}

/** Properties of the fields of a measure. */
interface MeasureFieldsProps {
  readonly measure: Measure;
  /** The index of the set the measure belongs to. */
  readonly set: number;
  readonly change: (measure: Measure) => void;
  /** The code of the error with which the kernel failed the chamfer, or none. */
  readonly failure: string | null;
}

/** The numbers of a measure and, in front of the first, the button that swaps its sides. */
function MeasureFields({ measure, set, change, failure }: MeasureFieldsProps) {
  const side =
    measure.type === 'equal' ? undefined : (
      <DirectionToggle
        label="chamfer.flip"
        pressed={measure.flip}
        change={(flip) => change(measureWithFlip(measure, flip))}
      />
    );
  switch (measure.type) {
    case 'equal':
      return (
        <MeasureField
          label="chamfer.width"
          number={{ type: 'chamferFirst', set }}
          unit="length"
          value={measure.width}
          change={(width) => change({ ...measure, width })}
        />
      );
    case 'twoOffsets':
      return (
        <>
          <MeasureField
            label="chamfer.first"
            number={{ type: 'chamferFirst', set }}
            unit="length"
            value={measure.first}
            leading={side}
            change={(first) => change({ ...measure, first })}
          />
          <MeasureField
            label="chamfer.second"
            number={{ type: 'chamferSecond', set }}
            unit="length"
            value={measure.second}
            change={(second) => change({ ...measure, second })}
          />
        </>
      );
    case 'offsetAngle':
      return (
        <>
          <MeasureField
            label="chamfer.width"
            number={{ type: 'chamferFirst', set }}
            unit="length"
            value={measure.width}
            leading={side}
            change={(width) => change({ ...measure, width })}
          />
          <MeasureField
            label="chamfer.angle"
            number={{ type: 'chamferAngle', set }}
            unit="angle"
            range="acute"
            value={measure.angle}
            invalid={failure !== null && ANGLE_FAILURES.has(failure)}
            change={(angle) => change({ ...measure, angle })}
          />
        </>
      );
  }
}

function ChamferPage({ spec, change, failure }: FeaturePageProps<'chamfer'>) {
  const changeMeasure = (index: number, set: CutSet, measure: Measure) =>
    change(withSet<CutSet, ChamferSpec>(spec, index, { ...set, measure }));
  return (
    <>
      {spec.sets.map((set, index) => (
        // The sets have no identity but their position.
        // oxlint-disable-next-line react/no-array-index-key
        <Section key={index} title="chamfer.set" icon="chamfer">
          <SelectionBox field={setField(index)} spec={spec} change={change} />
          <ChoiceField
            label="chamfer.measure"
            value={set.measure.type}
            options={KIND_OPTIONS}
            change={(kind) => changeMeasure(index, set, measureOfKind(set.measure, kind))}
          />
          <MeasureFields
            measure={set.measure}
            set={index}
            failure={failure}
            change={(measure) => changeMeasure(index, set, measure)}
          />
          {spec.sets.length > 1 && (
            <RemoveSetButton
              label="chamfer.removeSet"
              index={index}
              remove={() => change({ ...spec, sets: spec.sets.filter((_, i) => i !== index) })}
            />
          )}
        </Section>
      ))}
      <Section title="chamfer.options" icon="chamfer">
        <AddSetButton
          label="chamfer.addSet"
          index={spec.sets.length}
          add={() =>
            change({
              ...spec,
              sets: [...spec.sets, { targets: [], measure: { type: 'equal', width: DEFAULT_CHAMFER_WIDTH } }],
            })
          }
        />
        <CheckField
          label="chamfer.propagate"
          checked={spec.propagate}
          change={(propagate) => change({ ...spec, propagate })}
        />
      </Section>
    </>
  );
}

/** The numbers of a chamfer: per set its width or first offset, and its second offset or its angle. */
function chamferNumbers(spec: ChamferSpec): readonly Revived<FeatureParameter>[] {
  return spec.sets.flatMap(({ measure }, set): Revived<FeatureParameter>[] => {
    switch (measure.type) {
      case 'equal':
        return [{ type: 'chamferFirst', set }];
      case 'twoOffsets':
        return [
          { type: 'chamferFirst', set },
          { type: 'chamferSecond', set },
        ];
      case 'offsetAngle':
        return [
          { type: 'chamferFirst', set },
          { type: 'chamferAngle', set },
        ];
    }
  });
}

/** The chamfer feature in the registry. */
export const CHAMFER_FEATURE: FeatureModule<'chamfer'> = {
  kind: 'chamfer',
  icon: 'chamfer',
  label: 'token.Chamfer',
  numbers: chamferNumbers,
  fields: (spec) => spec.sets.map((_, index) => setField(index)),
  previewable: complete,
  previewModes: true,
  kernelDecides: false,
  focus: null,
  complete,
  Page: ChamferPage,
  measures: CHAMFER_MEASURES,
  markers: null,
  manipulator: null,
  commands: [
    command({
      id: 'chamfer',
      icon: 'chamfer',
      label: 'token.Chamfer',
      tip: 'tip.chamfer',
      enabled: (context) => inModel(context) && hasBody(context.state),
      run: ({ app, ui, state, uiState }) =>
        openPage(app, ui, CHAMFER_FEATURE, newChamfer(state, uiState.menu?.target ?? null), null),
    }),
  ],
  defaultPreview: ghostPreview,
  toolbar: ['chamfer'],
  group: 'modify',
  tabs: ON_FEATURES_TAB,
  treeMenu: [],
  // Placed on an edge only, as the fillet: a face offers a sketch on it, and its edges are cut by picking it on the page.
  placement: {
    command: 'chamfer',
    spec: (state, on) => (on.kind === 'edge' ? newChamfer(state, on) : null),
  },
  open: null,
};
