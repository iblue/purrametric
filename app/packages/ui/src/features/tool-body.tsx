// What the features that sweep the profile of a sketch share on their pages (Extrude, Revolve, Sweep, Loft): the field
// of the regions, what the feature builds from its profile (solids from the areas of the regions, or sheets from the
// contours of regions and curves), and for solids the result kind with its scope (a new body, or added to, removed
// from or intersected with bodies). The kernel shares the same among them.
import type { NameId, ProfileResult, Revived, ToolOperation } from '@purrametric/protocol';
import { inputView, type AppState, bodyNames, sketchOfRegion, viewObjects } from '@purrametric/store';

import { useUiContext } from '../context';
import type { MessageKey } from '../i18n/i18n';
import { type IconChoiceOption, IconChoiceField, Section, SelectionBox } from './fields';
import { nameListField, pickedBody, type SpecField } from './feature-module';

type Operation = Revived<ToolOperation>;
type Result = Revived<ProfileResult>;

/** What the parameters of a feature that builds solids alone have: the regions of the profile, and the operation. */
export interface ToolSpec {
  readonly regions: readonly NameId[];
  readonly operation: Operation;
}

/**
 * What the parameters of a feature that sweeps a profile into solids or into sheets have: the profile in the order
 * chosen (regions, and for sheets also curves of a sketch), and what it builds from it.
 */
export interface ProfileSpec {
  readonly profile: readonly NameId[];
  readonly result: Result;
}

/** The kind of operation. */
export type OperationKind = Operation['type'];

/** What a feature builds from its profile: solids or sheets. */
export type ResultKind = Result['type'];

const OPERATION_OPTIONS: readonly IconChoiceOption<OperationKind>[] = [
  { value: 'newBody', label: 'toolBody.operation.newBody', icon: 'operationNew' },
  { value: 'add', label: 'toolBody.operation.add', icon: 'operationAdd' },
  { value: 'remove', label: 'toolBody.operation.remove', icon: 'operationRemove' },
  { value: 'intersect', label: 'operation.intersect', icon: 'operationIntersect' },
];

const RESULT_OPTIONS: readonly IconChoiceOption<ResultKind>[] = [
  { value: 'solid', label: 'toolBody.result.solid', icon: 'solidBody' },
  { value: 'surface', label: 'toolBody.result.surface', icon: 'sheetBody' },
];

/**
 * How parameters of type `S` hold the operation of the solids they build: the loft holds it itself, a feature that
 * builds solids or sheets holds it in its result, and has none while it builds sheets.
 */
export interface OperationAccess<S> {
  /** The operation, or none where the parameters build no solids. */
  get(spec: S): Operation | null;
  /** The parameters with the operation set; they build solids then. */
  set(spec: S, operation: Operation): S;
}

/**
 * The operation of a feature that builds solids alone.
 *
 * # Preconditions
 * None.
 */
export function toolOperation<S extends ToolSpec>(): OperationAccess<S> {
  return {
    get: (spec) => spec.operation,
    set: (spec, operation) => ({ ...spec, operation }),
  };
}

/**
 * The operation of a feature that builds solids or sheets: that of its solids, none for sheets.
 *
 * # Preconditions
 * None.
 */
export function profileOperation<S extends ProfileSpec>(): OperationAccess<S> {
  return {
    get: (spec) => (spec.result.type === 'solid' ? spec.result.operation : null),
    set: (spec, operation) => ({ ...spec, result: { type: 'solid', operation } }),
  };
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
 * What a new feature builds from its profile: solids, with the operation of a new feature (see `newOperation`).
 *
 * # Preconditions
 * None.
 */
export function newResult(state: AppState): Result {
  return { type: 'solid', operation: newOperation(state) };
}

/**
 * The parameters after the user chose what the feature builds: sheets of the same profile, or solids with the
 * operation of a new feature and without the curves of the profile, which bound no area. Parameters that build the
 * kind already stay as they are.
 *
 * # Preconditions
 * None.
 */
export function withResultKind<S extends ProfileSpec>(spec: S, kind: ResultKind, state: AppState): S {
  if (spec.result.type === kind) {
    return spec;
  }
  if (kind === 'surface') {
    return { ...spec, result: { type: 'surface' } };
  }
  const view = inputView(state);
  const regions = spec.profile.filter((name) => sketchOfRegion(view, name) !== null);
  return { ...spec, profile: regions, result: newResult(state) };
}

/**
 * The selected regions, which a new feature takes as its profile.
 *
 * # Preconditions
 * None.
 */
export function selectedRegions(state: AppState): readonly NameId[] {
  return state.selection.filter((name) => sketchOfRegion(inputView(state), name) !== null);
}

/**
 * The selected curves of sketches, which a new feature that builds sheets takes as its profile.
 *
 * # Preconditions
 * None.
 */
export function selectedCurves(state: AppState): readonly NameId[] {
  const objects = viewObjects(inputView(state));
  return state.selection.filter((name) => objects.get(name)?.kind === 'sketchCurve');
}

/** Whether the scope of the operation is set where it needs one. */
export function operationComplete(operation: Operation): boolean {
  return operation.type === 'newBody' || operation.scope.length > 0;
}

/**
 * Whether the profile and the result of a feature are complete: a profile of at least one object, and for solids the
 * scope of their operation.
 *
 * # Preconditions
 * None.
 */
export function profileComplete(spec: ProfileSpec): boolean {
  return spec.profile.length > 0 && (spec.result.type === 'surface' || operationComplete(spec.result.operation));
}

/** The texts of the field of the regions: its label and what to pick. */
export interface RegionsTexts {
  readonly label: MessageKey;
  readonly hint: MessageKey;
}

/** The texts of the regions of one profile, which most features with a tool body take. */
const PROFILE_TEXTS: RegionsTexts = { label: 'toolBody.regions', hint: 'toolBody.regionsHint' };

/** The id of the field of the profile, the same whatever the feature builds, so that it stays the active field. */
const PROFILE_FIELD = 'regions';

/**
 * The field of the regions of a feature with a tool body, labelled by `texts`: by default the regions of one profile;
 * a feature that reads them otherwise says so (e.g. the sections of a loft, one per sketch).
 *
 * # Preconditions
 * None.
 */
export function regionsField<S extends { readonly regions: readonly NameId[] }>(
  texts: RegionsTexts = PROFILE_TEXTS,
): SpecField<S> {
  return nameListField(
    { id: PROFILE_FIELD, label: texts.label, hint: texts.hint, kinds: ['region'] },
    (spec) => spec.regions,
    (spec, regions) => ({ ...spec, regions }),
  );
}

/**
 * The fields of the profile of a feature that builds solids or sheets, one per kind of result: regions for solids,
 * whose areas are swept; regions and curves of a sketch for sheets, the boundaries of the regions and the chains of
 * the curves. They share their id, so that the field stays active when the kind changes.
 */
export interface ProfileFields<S> {
  readonly solid: SpecField<S>;
  readonly surface: SpecField<S>;
}

/**
 * The fields of the profile of a feature that builds solids or sheets.
 *
 * # Preconditions
 * None.
 */
export function profileFields<S extends ProfileSpec>(): ProfileFields<S> {
  const profile = (spec: S): readonly NameId[] => spec.profile;
  const withProfile = (spec: S, names: readonly NameId[]): S => ({ ...spec, profile: names });
  return {
    solid: nameListField(
      { id: PROFILE_FIELD, label: PROFILE_TEXTS.label, hint: PROFILE_TEXTS.hint, kinds: ['region'] },
      profile,
      withProfile,
    ),
    surface: nameListField(
      {
        id: PROFILE_FIELD,
        label: 'toolBody.contours',
        hint: 'toolBody.contoursHint',
        kinds: ['region', 'sketchCurve'],
      },
      profile,
      withProfile,
    ),
  };
}

/**
 * The field of the bodies a feature with a tool body acts on, picked by their faces; `access` says where the
 * parameters hold the operation.
 *
 * # Preconditions
 * None.
 */
export function scopeField<S>(access: OperationAccess<S>): SpecField<S> {
  const scoped = (spec: S): Operation | null => {
    const operation = access.get(spec);
    return operation === null || operation.type === 'newBody' ? null : operation;
  };
  return nameListField(
    { id: 'scope', label: 'toolBody.scope', hint: 'toolBody.scopeHint', kinds: ['face'] },
    (spec) => scopeOf(access.get(spec)),
    (spec, scope) => {
      const operation = scoped(spec);
      return operation === null ? spec : access.set(spec, operationOf(operation.type, scope));
    },
    (hit, spec, state) => (scoped(spec) === null ? null : pickedBody(hit, state)),
  );
}

/** Properties of a section of a feature with a tool body. */
interface ToolSectionProps<S> {
  readonly spec: S;
  readonly change: (spec: S) => void;
}

/** Properties of the section of the regions. */
interface RegionsSectionProps<S> extends ToolSectionProps<S> {
  /** The field of the regions, the module's own, so that the page and the module share one. */
  readonly field: SpecField<S>;
  /** The title of the section; by default the profile. */
  readonly title?: MessageKey;
}

/** The section of the regions that form the profile, or what the feature makes of them (`title`). */
export function RegionsSection<S>({ spec, change, field, title = 'toolBody.regionsSection' }: RegionsSectionProps<S>) {
  return (
    <Section title={title} icon="sketch">
      <SelectionBox field={field} spec={spec} change={change} />
    </Section>
  );
}

/** Properties of the section of the profile of a feature that builds solids or sheets. */
interface ProfileSectionProps<S extends ProfileSpec> extends ToolSectionProps<S> {
  /** The fields of the profile, the module's own. */
  readonly fields: ProfileFields<S>;
  /** Changes what the feature builds; the page decides what else of its parameters follows the kind. */
  readonly changeKind: (kind: ResultKind) => void;
}

/**
 * The section of the profile: whether the feature builds solids or sheets, chosen by icon, and the regions, or for
 * sheets the regions and curves, that form the profile.
 */
export function ProfileSection<S extends ProfileSpec>({ spec, change, fields, changeKind }: ProfileSectionProps<S>) {
  return (
    <Section title="toolBody.regionsSection" icon="sketch">
      <IconChoiceField label="toolBody.result" value={spec.result.type} options={RESULT_OPTIONS} change={changeKind} />
      <SelectionBox field={fields[spec.result.type]} spec={spec} change={change} />
    </Section>
  );
}

/** Properties of the section of the result. */
interface OperationSectionProps<S> extends ToolSectionProps<S> {
  /** The field of the scope, the module's own, so that the page and the module share one. */
  readonly scope: SpecField<S>;
  /** Where the parameters hold the operation. */
  readonly access: OperationAccess<S>;
}

/**
 * The section of the result of solids: the operation chosen by icon, and the bodies it acts on. Nothing while the
 * parameters build sheets, which are always new bodies.
 */
export function OperationSection<S>({ spec, change, scope, access }: OperationSectionProps<S>) {
  const { app } = useUiContext();
  const operation = access.get(spec);
  if (operation === null) {
    return null;
  }
  return (
    <Section title="toolBody.operationSection" icon="part">
      <IconChoiceField
        label="toolBody.operation"
        value={operation.type}
        options={OPERATION_OPTIONS}
        change={(kind) => change(access.set(spec, withOperationKind(operation, kind, bodyNames(app.store.getState()))))}
      />
      {operation.type !== 'newBody' && <SelectionBox field={scope} spec={spec} change={change} />}
    </Section>
  );
}
