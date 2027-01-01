// What the features that build from the profile of a sketch share on their pages (Extrude, Revolve, Sweep, Loft): the
// field of the profile, what the feature builds from it (solids from the areas of the regions, solids from the wall of
// the contours of regions and curves, or sheets from those contours), and for solids the result kind with its scope (a
// new body, or added to, removed from or intersected with bodies), for a wall its thickness. The kernel shares the
// same among them. What a new feature builds follows the tab of features the user works on: solids on Features,
// sheets on Surfaces; a wall only when the user chooses it.
import type {
  FeatureParameter,
  NameId,
  ProfileResult,
  RegionGapView,
  Revived,
  ThinWallSpec,
  ToolOperation,
} from '@purrametric/protocol';
import {
  type AppState,
  bodyNames,
  inputView,
  type PreviewMode,
  sketchCurves,
  sketchOfRegion,
  sketchProfile,
  viewObjects,
} from '@purrametric/store';

import { useAppState, useNameLabel, useTranslate, useUi, useUiContext } from '../context';
import { errorMessage } from '../i18n/errors';
import { type MessageKey, messageText } from '../i18n/i18n';
import type { UiState } from '../ui-store';
import {
  ChoiceField,
  type ChoiceOption,
  type IconChoiceOption,
  IconChoiceField,
  IconSelectField,
  type IconSelectOption,
  MeasureField,
  Section,
  SelectionBox,
} from './fields';
import { canStandOn } from './plane-choice';
import { withinRange } from './expression';
import { nameListField, pickedBody, type SpecField } from './feature-module';
import { DEFAULT_THICKNESS } from './thicken-feature';

type Operation = Revived<ToolOperation>;
type Result = Revived<ProfileResult>;
type Wall = Revived<ThinWallSpec>;

/**
 * What the parameters of a feature that builds solids or sheets from a profile have: the profile in the order chosen
 * (regions, and for sheets also curves of a sketch), and what it builds from it.
 */
export interface ProfileSpec {
  readonly profile: readonly NameId[];
  readonly result: Result;
}

/** The kind of operation. */
export type OperationKind = Operation['type'];

/** What a feature builds from its profile: solids, solids of a wall, or sheets. */
export type ResultKind = Result['type'];

/** On which side of its contours a wall lies: in front, behind, half on each, or a thickness of its own on each. */
export type WallSide = Wall['type'];

/**
 * The texts of the rows of a wall (see `WallRows`): the label of its side with the name of each side, in the order the
 * list offers them, and the labels of its thicknesses. A feature names the sides after what its front is, e.g. the
 * right of a contour for a thin feature, the normal of the sketch for a rib.
 */
export interface WallTexts {
  readonly side: MessageKey;
  readonly sides: readonly ChoiceOption<WallSide>[];
  readonly thickness: MessageKey;
  readonly secondThickness: MessageKey;
}

const OPERATION_OPTIONS: readonly IconChoiceOption<OperationKind>[] = [
  { value: 'newBody', label: 'toolBody.operation.newBody', icon: 'operationNew' },
  { value: 'add', label: 'toolBody.operation.add', icon: 'operationAdd' },
  { value: 'remove', label: 'toolBody.operation.remove', icon: 'operationRemove' },
  { value: 'intersect', label: 'operation.intersect', icon: 'operationIntersect' },
];

const RESULT_OPTIONS: readonly IconSelectOption<ResultKind>[] = [
  { value: 'solid', label: 'toolBody.result.solid', tip: 'toolBody.result.solidTip', icon: 'solidBody' },
  { value: 'thin', label: 'toolBody.result.thin', tip: 'toolBody.result.thinTip', icon: 'thicken' },
  { value: 'surface', label: 'toolBody.result.surface', tip: 'toolBody.result.surfaceTip', icon: 'sheetBody' },
];

/** What a loft can build of its sections: solids or sheets; a loft has no wall. */
export const LOFT_RESULTS: readonly ResultKind[] = ['solid', 'surface'];

/** The texts of the wall of a thin feature, whose front lies right of its contours. */
const THIN_TEXTS: WallTexts = {
  side: 'thin.side',
  sides: [
    { value: 'front', label: 'thin.side.front' },
    { value: 'back', label: 'thin.side.back' },
    { value: 'symmetric', label: 'thin.side.symmetric' },
    { value: 'twoSides', label: 'thin.side.twoSides' },
  ],
  thickness: 'thin.thickness',
  secondThickness: 'thin.secondThickness',
};

/** The wall of a feature that newly builds one: `DEFAULT_THICKNESS` in front of its contours. */
export const DEFAULT_WALL: Wall = { type: 'front', thickness: DEFAULT_THICKNESS };

/** The code of the error of a thickness that is not above zero. */
const THICKNESS_FAILURE = 'Parameter.LengthNotPositive';

/**
 * What a new feature builds by default: sheets while the user works on the Surfaces tab, solids on the Features tab
 * (see `UiState.featureTab`).
 *
 * # Preconditions
 * None.
 */
export function tabResultKind(ui: Pick<UiState, 'featureTab'>): ResultKind {
  return ui.featureTab === 'surfaces' ? 'surface' : 'solid';
}

/**
 * The display mode of a page for parameters that build `spec.result`: sheets in full, since they are new bodies that
 * change none of the input; solids as a ghost over the input they are added to or cut from.
 *
 * # Preconditions
 * None.
 */
export function profilePreview(spec: ProfileSpec): PreviewMode {
  return spec.result.type === 'surface' ? 'full' : 'ghost';
}

/** The operation of the solids the parameters build, of regions or of a wall; none while they build sheets. */
function solidOperation(spec: ProfileSpec): Operation | null {
  return spec.result.type === 'surface' ? null : spec.result.operation;
}

/** The scope of an operation, empty for a new body. */
function scopeOf(operation: Operation | null): readonly NameId[] {
  return operation === null || operation.type === 'newBody' ? [] : operation.scope;
}

/**
 * The operation of a kind on a scope.
 *
 * # Preconditions
 * None.
 */
export function operationOf(kind: OperationKind, scope: readonly NameId[]): Operation {
  return kind === 'newBody' ? { type: 'newBody' } : { type: kind, scope };
}

/**
 * The operation after the user chose another kind: it keeps its scope, and an empty scope (a new body has none) is
 * filled with `bodies`, every body of the part, so that the operation acts on all of them until the user narrows it.
 *
 * # Preconditions
 * None.
 */
export function withOperationKind(operation: Operation, kind: OperationKind, bodies: readonly NameId[]): Operation {
  const scope = scopeOf(operation);
  return operationOf(kind, scope.length > 0 ? scope : bodies);
}

/**
 * The operation of a new feature: added to every body of the part if it has one, else a new body. The scope is always
 * an explicit list of bodies in the parameters, never "all bodies" by convention: a new feature on a part with bodies
 * lists every body, as does a change to an operation with a scope while the scope is empty (see `withOperationKind`),
 * and the user narrows it.
 *
 * # Preconditions
 * None.
 */
export function newOperation(state: AppState): Operation {
  const bodies = bodyNames(state);
  return bodies.length > 0 ? operationOf('add', bodies) : operationOf('newBody', bodies);
}

/**
 * What a new feature builds from its profile: sheets, or solids, of regions or of a wall of `DEFAULT_WALL`, with the
 * operation of a new feature (see `newOperation`).
 *
 * # Preconditions
 * None.
 */
export function newResult(state: AppState, kind: ResultKind): Result {
  switch (kind) {
    case 'surface':
      return { type: 'surface' };
    case 'solid':
      return { type: 'solid', operation: newOperation(state) };
    case 'thin':
      return { type: 'thin', operation: newOperation(state), wall: DEFAULT_WALL };
  }
}

/**
 * The parameters after the user chose what the feature builds. The profile keeps what the new kind takes of it (see
 * `profileTakes`): sheets keep it whole, solids of regions keep the regions, a wall the regions and the curves of
 * sketches. Sheets drop the operation and the wall; solids of regions keep the operation of a wall; a wall keeps the
 * operation of solids and takes `DEFAULT_WALL`. Where the parameters have no operation, the one of a new feature (see
 * `newOperation`). Parameters that build the kind already stay as they are.
 *
 * # Preconditions
 * None.
 */
export function withResultKind<S extends ProfileSpec>(
  spec: S,
  kind: ResultKind,
  state: AppState,
  options: ProfileOptions = {},
): S {
  if (spec.result.type === kind) {
    return spec;
  }
  const operation = solidOperation(spec) ?? newOperation(state);
  switch (kind) {
    case 'surface':
      return { ...spec, result: { type: 'surface' } };
    case 'thin':
      return {
        ...spec,
        profile: spec.profile.filter(profileTakes(state, kind)),
        result: { type: 'thin', operation, wall: DEFAULT_WALL },
      };
    case 'solid':
      return {
        ...spec,
        profile: spec.profile.filter(profileTakes(state, kind, options)),
        result: { type: 'solid', operation },
      };
  }
}

/**
 * The wall after the user chose another side: the one thickness stays (for both sides the total), and two sides take
 * it for each; from two sides the one in front stays.
 *
 * # Preconditions
 * None.
 */
export function withWallSide(wall: Wall, side: WallSide): Wall {
  if (wall.type === side) {
    return wall;
  }
  const thickness = wall.type === 'twoSides' ? wall.front : wall.thickness;
  return side === 'twoSides' ? { type: 'twoSides', front: thickness, back: thickness } : { type: side, thickness };
}

/**
 * The numbers of what a feature builds: the thickness of a wall, and of two sides the second one; none for solids of
 * regions and for sheets.
 *
 * # Preconditions
 * None.
 */
export function resultNumbers(result: Result): readonly Revived<FeatureParameter>[] {
  return result.type === 'thin' ? wallNumbers(result.wall) : [];
}

/**
 * The numbers of a wall: its thickness, and of two sides the second one.
 *
 * # Preconditions
 * None.
 */
export function wallNumbers(wall: Wall): readonly Revived<FeatureParameter>[] {
  return wall.type === 'twoSides' ? [{ type: 'thickness' }, { type: 'secondThickness' }] : [{ type: 'thickness' }];
}

/**
 * The curves the profile of a feature that builds sheets takes besides regions, unless it says otherwise; those of a
 * wall, which lies in the plane of its sketch.
 */
const SURFACE_CURVES: readonly CurvePickKind[] = ['sketchCurve'];

/**
 * Whether the profile of a feature that builds `kind` takes an object: a region always; besides, for solids of regions
 * nothing, for a wall the curves of sketches, for sheets the curves of the kinds in `options.curves`.
 *
 * # Cost
 * O(objects of the view) to set up, then O(regions of the view's sketches) per object.
 */
function profileTakes(state: AppState, kind: ResultKind, options: ProfileOptions = {}): (name: NameId) => boolean {
  const view = inputView(state);
  const objects = viewObjects(view);
  const taken = ((): readonly CurvePickKind[] => {
    switch (kind) {
      case 'solid':
        return [];
      case 'thin':
        return SURFACE_CURVES;
      case 'surface':
        return options.curves ?? SURFACE_CURVES;
    }
  })();
  return (name) => {
    if (sketchOfRegion(view, name) !== null) {
      return true;
    }
    const object = objects.get(name);
    if (object?.kind === 'face') {
      return kind !== 'thin' && options.planarFaces === true && canStandOn(state, { kind: 'face', name });
    }
    return object !== undefined && taken.some((curve) => curve === object.kind);
  };
}

/**
 * The kinds of curves a profile of sheets may take: the curves of sketches, and for some features edges of bodies and
 * construction curves.
 */
export type CurvePickKind = 'sketchCurve' | 'edge' | 'curve';

/** The kinds accepted alongside Sketch regions when collecting a profile. */
export interface ProfileOptions {
  /** Curves a sheet can follow. Defaults to Sketch curves. */
  readonly curves?: readonly CurvePickKind[];
  /** A whole planar Face supplies one section with all its holes, for a solid or a sheet. */
  readonly planarFaces?: boolean;
}

/**
 * What a new feature that builds `kind` takes of the selection as its profile, in the order selected: what a profile
 * of the kind takes (see `profileTakes`; for sheets the curves of the kinds in `options.curves`, by default the curves of
 * sketches) that no other field of the feature takes (`taken`, e.g. the axis of a revolution or the path of a sweep). A
 * selected sketch stands for its profile as a whole, or, if it encloses no region, for its curves.
 *
 * # Preconditions
 * None.
 */
export function selectedProfile(
  state: AppState,
  kind: ResultKind,
  taken: readonly NameId[] = [],
  options: ProfileOptions = {},
): readonly NameId[] {
  const takes = profileTakes(state, kind, options);
  const view = inputView(state);
  const selected = state.selection.flatMap((name) => {
    const regions = sketchProfile(view, name);
    const parts = regions.length > 0 ? regions : sketchCurves(view, name);
    return parts.length > 0 ? parts : [name];
  });
  return [...new Set(selected)].filter((name) => takes(name) && !taken.includes(name));
}

/** Whether the scope of the operation is set where it needs one. */
export function operationComplete(operation: Operation): boolean {
  return operation.type === 'newBody' || operation.scope.length > 0;
}

/**
 * Whether the profile and the result of a feature are complete: a profile of at least one object, and for solids and
 * walls the scope of their operation.
 *
 * # Preconditions
 * None.
 */
export function profileComplete(spec: ProfileSpec): boolean {
  return spec.profile.length > 0 && (spec.result.type === 'surface' || operationComplete(spec.result.operation));
}

/** The texts of a field of the profile: its label and what to pick. */
export interface FieldTexts {
  readonly label: MessageKey;
  readonly hint: MessageKey;
}

/** The texts of the fields of the profile, per kind of result. */
export interface ProfileTexts {
  readonly solid: FieldTexts;
  readonly surface: FieldTexts;
}

/** The texts of one profile that is swept, which most features take. */
const PROFILE_TEXTS: ProfileTexts = {
  solid: { label: 'toolBody.regions', hint: 'toolBody.regionsHint' },
  surface: { label: 'toolBody.contours', hint: 'toolBody.contoursHint' },
};

/** The id of the field of the profile, the same whatever the feature builds, so that it stays the active field. */
const PROFILE_FIELD = 'regions';

/**
 * The fields of the profile of a feature that builds solids, walls or sheets, one per kind of result: regions for
 * solids, whose areas are swept; regions and curves of a sketch for walls and sheets, the boundaries of the regions
 * and the chains of the curves. They share their id, so that the field stays active when the kind changes.
 */
export interface ProfileFields<S> {
  readonly solid: SpecField<S>;
  readonly thin: SpecField<S>;
  readonly surface: SpecField<S>;
}

/**
 * The fields of the profile of a feature that builds solids, walls or sheets, labelled by `texts`: by default one
 * profile; a feature that reads the profile otherwise says so (e.g. the sections of a loft, one per sketch of regions and
 * per chain of curves or edges). For sheets the field takes regions and the curves of the kinds in `options.curves`, by default the curves of sketches;
 * for a wall, which lies in the plane of a sketch, regions and the curves of sketches, labelled as for sheets.
 *
 * # Preconditions
 * None.
 */
export function profileFields<S extends ProfileSpec>(
  texts: ProfileTexts = PROFILE_TEXTS,
  options: ProfileOptions = {},
): ProfileFields<S> {
  const profile = (spec: S): readonly NameId[] => spec.profile;
  const withProfile = (spec: S, names: readonly NameId[]): S => ({ ...spec, profile: names });
  const section = (kind: 'solid' | 'surface'): SpecField<S> => {
    const curves = kind === 'surface' ? (options.curves ?? SURFACE_CURVES) : [];
    const field = nameListField<S>(
      {
        id: PROFILE_FIELD,
        ...texts[kind],
        kinds: options.planarFaces === true ? ['region', 'face', ...curves] : ['region', ...curves],
      },
      profile,
      withProfile,
    );
    if (options.planarFaces !== true) return field;
    return {
      ...field,
      pick: (spec, hit, state) =>
        hit.kind === 'face' && !canStandOn(state, hit) ? null : field.pick(spec, hit, state),
    };
  };
  return {
    solid: section('solid'),
    thin: nameListField(
      { id: PROFILE_FIELD, ...texts.surface, kinds: ['region', ...SURFACE_CURVES] },
      profile,
      withProfile,
    ),
    surface: section('surface'),
  };
}

/**
 * The field of the bodies an operation of parameters of type `S` acts on, picked by their faces, where `get` finds the
 * operation (none where the parameters have none, e.g. while they build sheets) and `set` stores it; it takes nothing
 * while there is no operation or it makes a new body.
 *
 * # Preconditions
 * `set` stores the operation so that `get` returns it.
 */
export function operationScopeField<S>(
  get: (spec: S) => Operation | null,
  set: (spec: S, operation: Operation) => S,
): SpecField<S> {
  const scoped = (spec: S): Operation | null => {
    const operation = get(spec);
    return operation === null || operation.type === 'newBody' ? null : operation;
  };
  return nameListField(
    { id: 'scope', label: 'toolBody.scope', hint: 'toolBody.scopeHint', kinds: ['face'] },
    (spec) => scopeOf(get(spec)),
    (spec, scope) => {
      const operation = scoped(spec);
      return operation === null ? spec : set(spec, operationOf(operation.type, scope));
    },
    (hit, spec, state) => (scoped(spec) === null ? null : pickedBody(hit, state)),
  );
}

/**
 * The field of the bodies the solids of a feature act on (`operationScopeField`); it takes nothing while the feature
 * builds sheets or a new body.
 *
 * # Preconditions
 * None.
 */
export function scopeField<S extends ProfileSpec>(): SpecField<S> {
  return operationScopeField<S>(solidOperation, withOperation);
}

/** The parameters with the operation of their solids set: a wall stays a wall, anything else builds solids then. */
function withOperation<S extends ProfileSpec>(spec: S, operation: Operation): S {
  const result: Result = spec.result.type === 'thin' ? { ...spec.result, operation } : { type: 'solid', operation };
  return { ...spec, result };
}

/** Properties of a section of a feature with a tool body. */
interface ToolSectionProps<S> {
  readonly spec: S;
  readonly change: (spec: S) => void;
}

/** Properties of the section of the profile of a feature that builds solids or sheets. */
interface ProfileSectionProps<S extends ProfileSpec> extends ToolSectionProps<S> {
  /** The fields of the profile, the module's own. */
  readonly fields: ProfileFields<S>;
  /** Changes what the feature builds; the page decides what else of its parameters follows the kind. */
  readonly changeKind: (kind: ResultKind) => void;
  /** The title of the section; by default the profile. */
  readonly title?: MessageKey;
  /** What the feature can build of this profile; every kind by default. */
  readonly kinds?: readonly ResultKind[];
}

/**
 * The section of the profile, or of what the feature makes of it (`title`): whether the feature builds solids, a wall
 * or sheets, chosen in a list with an icon and a name per kind, and the regions, or for a wall and for sheets the
 * regions and curves, that form the profile.
 */
export function ProfileSection<S extends ProfileSpec>({
  spec,
  change,
  fields,
  changeKind,
  title = 'toolBody.regionsSection',
  kinds,
}: ProfileSectionProps<S>) {
  const options =
    kinds === undefined ? RESULT_OPTIONS : RESULT_OPTIONS.filter((option) => kinds.includes(option.value));
  return (
    <Section title={title} icon="sketch">
      <IconSelectField label="toolBody.result" value={spec.result.type} options={options} change={changeKind} />
      <SelectionBox field={fields[spec.result.type]} spec={spec} change={change} />
      {spec.profile.length === 0 && <RegionGaps />}
    </Section>
  );
}

/** Why curves of a 3D sketch bound no regions, with the sketch. */
interface SketchGap {
  readonly sketch: NameId;
  readonly gap: Revived<RegionGapView>;
}

/**
 * Why the 3D sketches a new feature could take regions of have none where the user may expect some: every contour that
 * is closed but not flat, or whose regions cannot be formed; and that a sketch closes no contour only where no sketch
 * has a region to pick, since most curves in space are drawn to be a path.
 *
 * # Preconditions
 * None.
 */
export function gapsToTell(sketches: AppState['views']['Main']['sketches']): readonly SketchGap[] {
  const none = sketches.every((sketch) => sketch.regions.length === 0);
  return sketches.flatMap(({ feature, regionGaps }) =>
    regionGaps.filter((gap) => gap.type !== 'notClosed' || none).map((gap) => ({ sketch: feature, gap })),
  );
}

/** The gaps in the regions of the 3D sketches (see `gapsToTell`), a note per gap. */
function RegionGaps() {
  const t = useTranslate();
  const nameLabel = useNameLabel();
  const locale = useUi((state) => state.locale);
  const sketches = useAppState((state) => inputView(state).sketches);
  return gapsToTell(sketches).map(({ sketch, gap }) => {
    const of = { sketch: nameLabel(sketch) };
    const text = ((): string => {
      switch (gap.type) {
        case 'notClosed':
          return t('toolBody.gap.notClosed', of);
        case 'notFlat':
          return t('toolBody.gap.notFlat', { ...of, distance: gap.deviation });
        case 'failed':
          return t('toolBody.gap.failed', {
            ...of,
            error: messageText(errorMessage(locale, gap.error, nameLabel)),
          });
      }
    })();
    // The gaps of one sketch differ in their entities, except that a sketch that closes nothing has a single gap.
    const entities = gap.type === 'notClosed' ? [] : gap.entities;
    return (
      <div key={[sketch, gap.type, ...entities].join(' ')} className="pm-note">
        {text}
      </div>
    );
  });
}

/** Properties of the section of a wall. */
interface ThinSectionProps<S extends ProfileSpec> extends ToolSectionProps<S> {
  /** The code of the error the feature failed with, if it did. */
  readonly failure: string | null;
}

/**
 * The section of a wall of a thin feature (`WallRows`, with the sides named after the contours). Nothing while the
 * parameters build no wall.
 */
export function ThinSection<S extends ProfileSpec>({ spec, change, failure }: ThinSectionProps<S>) {
  const { result } = spec;
  if (result.type !== 'thin') {
    return null;
  }
  return (
    <Section title="thin.section" icon="thicken">
      <WallRows
        wall={result.wall}
        setWall={(wall) => change({ ...spec, result: { ...result, wall } })}
        failure={failure}
        texts={THIN_TEXTS}
      />
    </Section>
  );
}

/** Properties of the rows of a wall. */
export interface WallRowsProps {
  readonly wall: Wall;
  /** Stores another wall in the parameters. */
  readonly setWall: (wall: Wall) => void;
  /** The code of the error the feature failed with, if it did. */
  readonly failure: string | null;
  /** The texts of the rows, the feature's own. */
  readonly texts: WallTexts;
}

/**
 * The rows of a wall: the side it lies on, its thickness, and for two sides the thickness behind. A thickness is marked
 * while the feature fails for a length not above zero and the thickness lies outside the range of lengths (see
 * `withinRange`), as another length of the feature may be the one that failed.
 */
export function WallRows({ wall, setWall, failure, texts }: WallRowsProps) {
  const invalid = (thickness: number) => failure === THICKNESS_FAILURE && !withinRange('positive', thickness);
  const first = wall.type === 'twoSides' ? wall.front : wall.thickness;
  return (
    <>
      <ChoiceField
        label={texts.side}
        value={wall.type}
        options={texts.sides}
        change={(side) => setWall(withWallSide(wall, side))}
      />
      <MeasureField
        label={texts.thickness}
        number={{ type: 'thickness' }}
        unit="length"
        value={first}
        change={(thickness) =>
          setWall(wall.type === 'twoSides' ? { ...wall, front: thickness } : { type: wall.type, thickness })
        }
        invalid={invalid(first)}
      />
      {wall.type === 'twoSides' && (
        <MeasureField
          label={texts.secondThickness}
          number={{ type: 'secondThickness' }}
          unit="length"
          value={wall.back}
          change={(back) => setWall({ ...wall, back })}
          invalid={invalid(wall.back)}
        />
      )}
    </>
  );
}

/** Properties of the section of the result. */
interface OperationSectionProps<S> extends ToolSectionProps<S> {
  /** The field of the scope, the module's own, so that the page and the module share one. */
  readonly scope: SpecField<S>;
}

/**
 * The section of the result of solids, of regions or of a wall: the operation and the bodies it acts on
 * (`OperationRows`). Nothing while the parameters build sheets, which are always new bodies.
 */
export function OperationSection<S extends ProfileSpec>({ spec, change, scope }: OperationSectionProps<S>) {
  const operation = solidOperation(spec);
  if (operation === null) {
    return null;
  }
  return (
    <Section title="toolBody.operationSection" icon="part">
      <OperationRows
        operation={operation}
        setOperation={(next) => change(withOperation(spec, next))}
        scope={scope}
        spec={spec}
        change={change}
      />
    </Section>
  );
}

/** Properties of the rows of an operation. */
export interface OperationRowsProps<S> extends ToolSectionProps<S> {
  readonly operation: Operation;
  /** Stores another operation in the parameters. */
  readonly setOperation: (operation: Operation) => void;
  /** The field of the scope (`operationScopeField`), the module's own. */
  readonly scope: SpecField<S>;
}

/**
 * The rows of an operation on tool bodies: its kind chosen by icon, and for any but a new body the bodies it acts on.
 * A kind with a scope that has none yet acts on every body of the part (`withOperationKind`).
 */
export function OperationRows<S>({ operation, setOperation, scope, spec, change }: OperationRowsProps<S>) {
  const { app } = useUiContext();
  return (
    <>
      <IconChoiceField
        label="toolBody.operation"
        value={operation.type}
        options={OPERATION_OPTIONS}
        change={(kind) => setOperation(withOperationKind(operation, kind, bodyNames(app.store.getState())))}
      />
      {operation.type !== 'newBody' && <SelectionBox field={scope} spec={spec} change={change} />}
    </>
  );
}
