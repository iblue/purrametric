// The revolve feature: the profile of a sketch turned about an axis (a line or a circle of a sketch, an edge, a face of
// revolution: what gives a line, which the kernel decides), with how
// far (one side, symmetric, or two sides, each by an angle), the direction of the turn, and what it builds: solids from
// regions, with what happens to them (a new body, added to, removed from or intersected with bodies of a scope), or
// sheets from the contours of regions and curves.
import type { FeatureParameter, NameId, Revived, RevolveExtent } from '@purrametric/protocol';
import { inputView, type AppState, viewObjects } from '@purrametric/store';

import { command, inModel } from '../commands/command';
import { useUiContext } from '../context';
import { ChoiceField, type ChoiceOption, DirectionToggle, MeasureField, Section, SelectionBox } from './fields';
import {
  type FeatureMeasures,
  type FeatureModule,
  type FeaturePageProps,
  openPage,
  optionalNameField,
  type SelectionField,
  type SpecOf,
  ON_BOTH_TABS,
} from './feature-module';
import {
  newResult,
  OperationSection,
  profileComplete,
  profileFields,
  ProfileSection,
  scopeField,
  profilePreview,
  type ResultKind,
  selectedProfile,
  tabResultKind,
  withResultKind,
  resultNumbers,
  ThinSection,
} from './tool-body';

type RevolveSpec = SpecOf<'revolve'>;
type Extent = Revived<RevolveExtent>;

/** How the extent is chosen on the page: as the parameters have it. */
export type ExtentKind = Extent['type'];

/** The angle of a new revolution in radians: a full turn, the revolution of a turned part. */
export const DEFAULT_REVOLVE_ANGLE = 2 * Math.PI;

const EXTENT_OPTIONS: readonly ChoiceOption<ExtentKind>[] = [
  { value: 'oneSide', label: 'extent.blind' },
  { value: 'symmetric', label: 'extent.symmetric' },
  { value: 'twoSides', label: 'extent.twoSides' },
];

/** The total angle an extent turns through, in radians. */
function totalAngle(extent: Extent): number {
  return extent.type === 'twoSides' ? extent.first + extent.second : extent.angle;
}

/**
 * The extent after the user chose another kind: it keeps the total angle, split into equal halves for two sides, so
 * that a full turn stays a full turn.
 *
 * # Preconditions
 * None.
 */
export function withExtentKind(extent: Extent, kind: ExtentKind): Extent {
  const angle = totalAngle(extent);
  switch (kind) {
    case 'oneSide':
      return { type: 'oneSide', angle };
    case 'symmetric':
      return { type: 'symmetric', angle };
    case 'twoSides':
      return { type: 'twoSides', first: angle / 2, second: angle / 2 };
  }
}

/**
 * The extent with the angle a number of the kernel's names stands for set to `angle`: the angle of a one-sided or the
 * total of a symmetric extent (`extent`), or that of one of two sides; none if the extent has no such angle.
 */
function withAngle(extent: Extent, parameter: Revived<FeatureParameter>, angle: number): Extent | null {
  switch (parameter.type) {
    case 'extent':
      return extent.type === 'twoSides' ? null : { type: extent.type, angle };
    case 'first':
    case 'second':
      return extent.type === 'twoSides' ? { ...extent, [parameter.type]: angle } : null;
    case 'size':
    case 'controlSize':
    case 'controlRho':
    case 'controlFraction':
    case 'chamferFirst':
    case 'chamferSecond':
    case 'chamferAngle':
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
}

/** The angles of a revolution: of one side, the total of a symmetric extent, or each of two sides. */
export const REVOLVE_MEASURES: FeatureMeasures<RevolveSpec> = {
  unit: () => 'angle',
  range: () => 'positive',
  value({ extent }, parameter) {
    switch (parameter.type) {
      case 'extent':
        return extent.type === 'twoSides' ? null : extent.angle;
      case 'first':
      case 'second':
        return extent.type === 'twoSides' ? extent[parameter.type] : null;
      case 'size':
      case 'controlSize':
      case 'controlRho':
      case 'controlFraction':
      case 'chamferFirst':
      case 'chamferSecond':
      case 'chamferAngle':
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
  withValue(spec, parameter, angle) {
    const extent = withAngle(spec.extent, parameter, angle);
    return extent === null ? spec : { ...spec, extent };
  },
};

/** Whether an extent's angles are valid: each greater than 0. The kernel bounds them by a full turn. */
function validExtent(extent: Extent): boolean {
  return extent.type === 'twoSides' ? extent.first > 0 && extent.second > 0 : extent.angle > 0;
}

/**
 * Whether a curve of the main view can be the axis: a line or a circle (an arc too) of a sketch or an edge, whose line
 * or axis the kernel turns about. A face can be the axis too where it is a face of revolution, which only the kernel
 * knows: the field of the axis takes faces as they are picked, a selection does not make one the axis.
 *
 * # Preconditions
 * None.
 */
export function isAxis(state: AppState, name: NameId): boolean {
  const object = viewObjects(inputView(state)).get(name);
  return object !== undefined && 'curve' in object && (object.curve === 'line' || object.curve === 'circle');
}

const PROFILE = profileFields<RevolveSpec>();

const SCOPE: SelectionField<'revolve'> = scopeField<RevolveSpec>();

/** The field of the axis: one curve or face, which a new pick replaces. */
const AXIS: SelectionField<'revolve'> = optionalNameField(
  { id: 'axis', label: 'revolve.axis', hint: 'revolve.axisHint', kinds: ['sketchCurve', 'edge', 'face'] },
  (spec) => spec.axis,
  (spec, axis) => ({ ...spec, axis }),
  (hit, _, state) =>
    hit.kind === 'face' || (hit.kind !== 'basePlane' && hit.kind !== 'origin' && isAxis(state, hit.name))
      ? hit.name
      : null,
);

/** Whether the parameters describe a revolution the kernel can build. */
function complete(spec: RevolveSpec): boolean {
  return profileComplete(spec) && spec.axis !== null && validExtent(spec.extent);
}

/**
 * The parameters of a new revolution that builds `kind`: the first selected line or circle as the axis (none if none is
 * selected), what else the selection holds for its profile (see `selectedProfile`), a full turn to one side, and
 * sheets, or solids added to every body of the part, or a new body if it has none (see `newResult`).
 *
 * # Preconditions
 * None.
 */
export function newRevolve(state: AppState, kind: ResultKind): RevolveSpec {
  const axis = state.selection.find((name) => isAxis(state, name)) ?? null;
  return {
    type: 'revolve',
    profile: selectedProfile(state, kind, axis === null ? [] : [axis]),
    axis,
    extent: { type: 'oneSide', angle: DEFAULT_REVOLVE_ANGLE },
    flip: false,
    result: newResult(state, kind),
  };
}

function RevolvePage({ spec, awaiting, failure, change }: FeaturePageProps<'revolve'>) {
  const { app } = useUiContext();
  const { extent } = spec;
  const props = { spec, awaiting, change };
  // The button that reverses the turn stands in front of the first angle; a symmetric extent has no turn to reverse.
  const direction = <DirectionToggle pressed={spec.flip} change={(flip) => change({ ...spec, flip })} />;
  return (
    <>
      <ProfileSection
        {...props}
        fields={PROFILE}
        changeKind={(kind) => change(withResultKind(spec, kind, app.store.getState()))}
      />
      <Section title="revolve.axis" icon="revolve">
        <SelectionBox field={AXIS} spec={spec} change={change} />
      </Section>
      <Section title="revolve.extentSection" icon="revolve">
        <ChoiceField
          label="extent.label"
          value={extent.type}
          options={EXTENT_OPTIONS}
          change={(kind) => change({ ...spec, extent: withExtentKind(extent, kind) })}
        />
        {extent.type === 'oneSide' && (
          <MeasureField
            label="revolve.angle"
            number={{ type: 'extent' }}
            unit="angle"
            value={extent.angle}
            leading={direction}
            change={(angle) => change({ ...spec, extent: { type: 'oneSide', angle } })}
          />
        )}
        {extent.type === 'symmetric' && (
          <MeasureField
            label="revolve.totalAngle"
            number={{ type: 'extent' }}
            unit="angle"
            value={extent.angle}
            change={(angle) => change({ ...spec, extent: { type: 'symmetric', angle } })}
          />
        )}
        {extent.type === 'twoSides' && (
          <>
            <MeasureField
              label="revolve.firstAngle"
              number={{ type: 'first' }}
              unit="angle"
              value={extent.first}
              leading={direction}
              change={(first) => change({ ...spec, extent: { ...extent, first } })}
            />
            <MeasureField
              label="revolve.secondAngle"
              number={{ type: 'second' }}
              unit="angle"
              value={extent.second}
              change={(second) => change({ ...spec, extent: { ...extent, second } })}
            />
          </>
        )}
      </Section>
      <ThinSection {...props} failure={failure} />
      <OperationSection {...props} scope={SCOPE} />
    </>
  );
}

/**
 * The numbers of a revolution: the angle of one side or of both together, or the angle of each of two sides; the
 * thicknesses of a wall (see `resultNumbers`).
 */
function revolveNumbers(spec: RevolveSpec): readonly Revived<FeatureParameter>[] {
  const angles: readonly Revived<FeatureParameter>[] =
    spec.extent.type === 'twoSides' ? [{ type: 'first' }, { type: 'second' }] : [{ type: 'extent' }];
  return [...angles, ...resultNumbers(spec.result)];
}

/** The revolve feature in the registry. */
export const REVOLVE_FEATURE: FeatureModule<'revolve'> = {
  kind: 'revolve',
  icon: 'revolve',
  label: 'token.Revolve',
  numbers: revolveNumbers,
  fields: (spec) => [PROFILE[spec.result.type], AXIS, SCOPE],
  previewable: complete,
  previewModes: true,
  kernelDecides: false,
  focus: null,
  complete,
  Page: RevolvePage,
  measures: REVOLVE_MEASURES,
  markers: null,
  manipulator: null,
  commands: [
    command({
      id: 'revolve',
      icon: 'revolve',
      label: 'token.Revolve',
      tip: 'tip.revolve',
      enabled: inModel,
      run: ({ app, ui, state, uiState }) =>
        openPage(app, ui, REVOLVE_FEATURE, newRevolve(state, tabResultKind(uiState)), null),
    }),
  ],
  defaultPreview: profilePreview,
  toolbar: ['revolve'],
  group: 'shapes',
  tabs: ON_BOTH_TABS,
  treeMenu: [],
  placement: null,
  open: null,
};
