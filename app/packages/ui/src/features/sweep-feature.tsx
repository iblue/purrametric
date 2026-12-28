// The sweep feature: the profile of a sketch swept along a path of sketch curves, edges and construction curves,
// which begins in the plane of the profile, the angle by which the profile twists about the path on the way (a field
// and a mark to drag in the 3D view), the direction that orients the profile along curves of the path in space, or
// instead of both that the profile keeps its direction, and what it builds: solids from regions, with what happens to
// them (a new body, added to, removed from or intersected with bodies of a scope), or sheets from the contours of
// regions and curves.
import type { FeatureParameter, NameId, Revived, SweepOrientation } from '@purrametric/protocol';
import { inputView, type AppState, viewObjects } from '@purrametric/store';

import { command, inModel } from '../commands/command';
import { useUiContext } from '../context';
import { ChoiceField, type ChoiceOption, MeasureField, Section, SelectionBox } from './fields';
import {
  type FeatureMeasures,
  type FeatureModule,
  type FeaturePageProps,
  nameListField,
  openPage,
  type SelectionField,
  type SpecOf,
  ON_BOTH_TABS,
} from './feature-module';
import {
  type CurvePickKind,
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
import { axisChoiceField } from './pattern';

type SweepSpec = SpecOf<'sweep'>;

/**
 * Whether an object of the main view can be part of a path: a line, an arc or a circle, an elliptical arc or an
 * ellipse, a spline of a sketch, an edge or a construction curve.
 *
 * # Preconditions
 * None.
 */
export function isPathCurve(state: AppState, name: NameId): boolean {
  const object = viewObjects(inputView(state)).get(name);
  return (
    object?.kind === 'edge' ||
    object?.kind === 'curve' ||
    (object?.kind === 'sketchCurve' &&
      (object.curve === 'line' || object.curve === 'circle' || object.curve === 'ellipse' || object.curve === 'nurbs'))
  );
}

/** How the profile can move along the path, the kernel's default first. */
const ORIENTATIONS: readonly ChoiceOption<SweepOrientation>[] = [
  { value: 'followsPath', label: 'sweep.orientation.followsPath' },
  { value: 'kept', label: 'sweep.orientation.kept' },
];

/**
 * The sweep `spec` with the profile moved as `orientation` says. A profile that keeps its direction has no twist and no
 * direction for its frames: the sweep drops both, as the kernel does.
 *
 * # Preconditions
 * None.
 */
export function withOrientation(spec: SweepSpec, orientation: SweepOrientation): SweepSpec {
  return orientation === 'kept'
    ? { ...spec, orientation, twist: DEFAULT_SWEEP_TWIST, direction: null }
    : { ...spec, orientation };
}

/** The twist of a new sweep in radians: none, the profile keeps its turn about the path. */
export const DEFAULT_SWEEP_TWIST = 0;

/**
 * The twist of a sweep, the one number the 3D view shows as a mark: an angle of any sign and size, positive
 * counterclockwise looking against the direction of travel.
 */
export const SWEEP_MEASURES: FeatureMeasures<SweepSpec> = {
  unit: () => 'angle',
  range: () => 'any',
  value(spec, parameter) {
    switch (parameter.type) {
      case 'twist':
        return spec.orientation === 'followsPath' ? spec.twist : null;
      case 'extent':
      case 'first':
      case 'second':
      case 'size':
      case 'controlSize':
      case 'controlRho':
      case 'controlFraction':
      case 'chamferFirst':
      case 'chamferSecond':
      case 'chamferAngle':
      case 'distance':
      case 'angle':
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
  withValue: (spec, parameter, twist) => (parameter.type === 'twist' ? { ...spec, twist } : spec),
};

/** The curves the profile of a sweep into sheets takes besides regions: curves of sketches and edges of bodies. */
const PROFILE_CURVES: readonly CurvePickKind[] = ['sketchCurve', 'edge'];

const PROFILE = profileFields<SweepSpec>(
  {
    solid: { label: 'toolBody.regions', hint: 'toolBody.regionsHint' },
    surface: { label: 'toolBody.contours', hint: 'sweep.contoursHint' },
  },
  { curves: PROFILE_CURVES },
);

const SCOPE: SelectionField<'sweep'> = scopeField<SweepSpec>();

/** The field of the path: sketch curves, edges and construction curves, in any order; the kernel chains them. */
const PATH: SelectionField<'sweep'> = nameListField(
  { id: 'path', label: 'sweep.path', hint: 'sweep.pathHint', kinds: ['sketchCurve', 'curve', 'edge'] },
  (spec) => spec.path,
  (spec, path) => ({ ...spec, path }),
  (hit, _, state) =>
    hit.kind !== 'basePlane' && hit.kind !== 'origin' && isPathCurve(state, hit.name) ? hit.name : null,
);

/**
 * The field of the direction that orients the profile along the curves of the path in space without a direction of
 * their own (no plane, no helix): a picked edge, line or circle of a sketch, face or construction plane; empty for the
 * frame that does not turn about the path there.
 */
const DIRECTION: SelectionField<'sweep'> = axisChoiceField<SweepSpec, null>(
  { id: 'direction', label: 'sweep.direction', hint: 'sweep.directionHint' },
  (spec) => spec.direction,
  (spec, direction) => ({ ...spec, direction }),
  null,
);

/** Whether the parameters describe a sweep the kernel can build. */
function complete(spec: SweepSpec): boolean {
  return profileComplete(spec) && spec.path.length > 0;
}

/**
 * The parameters of a new sweep that builds `kind`: the selected curves that can be part of a path (see
 * `isPathCurve`) as the path, what else the selection holds for its profile (see `selectedProfile`), the profile turning
 * with the path, no twist, no direction, and sheets, or solids added to every body of the part, or a new body if it has
 * none (see `newResult`).
 *
 * # Preconditions
 * None.
 */
export function newSweep(state: AppState, kind: ResultKind): SweepSpec {
  // For a sheet, a preselected edge is a profile contour. The path field can still take it explicitly.
  const objects = viewObjects(inputView(state));
  const path = state.selection.filter(
    (name) => (kind !== 'surface' || objects.get(name)?.kind !== 'edge') && isPathCurve(state, name),
  );
  return {
    type: 'sweep',
    profile: selectedProfile(state, kind, path, { curves: PROFILE_CURVES }),
    path,
    twist: DEFAULT_SWEEP_TWIST,
    result: newResult(state, kind),
    direction: null,
    orientation: 'followsPath',
  };
}

function SweepPage({ spec, awaiting, failure, change }: FeaturePageProps<'sweep'>) {
  const { app } = useUiContext();
  const props = { spec, awaiting, change };
  return (
    <>
      <ProfileSection
        {...props}
        fields={PROFILE}
        changeKind={(kind) => change(withResultKind(spec, kind, app.store.getState()))}
      />
      <Section title="sweep.path" icon="sweep">
        <SelectionBox field={PATH} spec={spec} change={change} />
        <ChoiceField
          label="sweep.orientation"
          value={spec.orientation}
          options={ORIENTATIONS}
          change={(orientation) => change(withOrientation(spec, orientation))}
          stacked
        />
        {spec.orientation === 'followsPath' && (
          <>
            <MeasureField
              label="sweep.twist"
              number={{ type: 'twist' }}
              unit="angle"
              range="any"
              value={spec.twist}
              change={(twist) => change({ ...spec, twist })}
            />
            <SelectionBox field={DIRECTION} spec={spec} change={change} />
          </>
        )}
      </Section>
      <ThinSection {...props} failure={failure} />
      <OperationSection {...props} scope={SCOPE} />
    </>
  );
}

/**
 * The numbers of a sweep: its twist where the profile turns with the path, and the thicknesses of a wall (see
 * `resultNumbers`).
 */
function sweepNumbers(spec: SweepSpec): readonly Revived<FeatureParameter>[] {
  const twist: readonly Revived<FeatureParameter>[] = spec.orientation === 'followsPath' ? [{ type: 'twist' }] : [];
  return [...twist, ...resultNumbers(spec.result)];
}

/** The sweep feature in the registry. */
export const SWEEP_FEATURE: FeatureModule<'sweep'> = {
  kind: 'sweep',
  icon: 'sweep',
  label: 'token.Sweep',
  numbers: sweepNumbers,
  fields: (spec) => [
    PROFILE[spec.result.type],
    PATH,
    ...(spec.orientation === 'followsPath' ? [DIRECTION] : []),
    SCOPE,
  ],
  previewable: complete,
  previewModes: true,
  kernelDecides: false,
  focus: null,
  complete,
  Page: SweepPage,
  measures: SWEEP_MEASURES,
  markers: null,
  manipulator: null,
  commands: [
    command({
      id: 'sweep',
      icon: 'sweep',
      label: 'token.Sweep',
      tip: 'tip.sweep',
      enabled: inModel,
      run: ({ app, ui, state, uiState }) =>
        openPage(app, ui, SWEEP_FEATURE, newSweep(state, tabResultKind(uiState)), null),
    }),
  ],
  defaultPreview: profilePreview,
  toolbar: ['sweep'],
  group: 'shapes',
  tabs: ON_BOTH_TABS,
  treeMenu: [],
  placement: null,
  open: null,
};
