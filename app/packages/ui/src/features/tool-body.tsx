// What the features that make tool bodies of regions of sketches share on their pages (Extrude, Revolve, Sweep, Loft):
// the field of the regions, and the result kind with its scope (a new body, or added to, removed from or intersected
// with bodies). The kernel shares the same result kind among them.
import type { NameId, Revived, ToolOperation } from '@purrametric/protocol';
import { inputView, type AppState, bodyNames, sketchOfRegion } from '@purrametric/store';

import { useUiContext } from '../context';
import type { MessageKey } from '../i18n/i18n';
import { type IconChoiceOption, IconChoiceField, Section, SelectionBox } from './fields';
import { nameListField, pickedBody, type SpecField } from './feature-module';

type Operation = Revived<ToolOperation>;

/** What the parameters of every feature with a tool body have: the regions of the profile, and the operation. */
export interface ToolSpec {
  readonly regions: readonly NameId[];
  readonly operation: Operation;
}

/** The kind of operation. */
export type OperationKind = Operation['type'];

const OPERATION_OPTIONS: readonly IconChoiceOption<OperationKind>[] = [
  { value: 'newBody', label: 'toolBody.operation.newBody', icon: 'operationNew' },
  { value: 'add', label: 'toolBody.operation.add', icon: 'operationAdd' },
  { value: 'remove', label: 'toolBody.operation.remove', icon: 'operationRemove' },
  { value: 'intersect', label: 'operation.intersect', icon: 'operationIntersect' },
];

/** The scope of an operation, empty for a new body. */
function scopeOf(operation: Operation): readonly NameId[] {
  return operation.type === 'newBody' ? [] : operation.scope;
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
 * The selected regions, which a new feature takes as its profile.
 *
 * # Preconditions
 * None.
 */
export function selectedRegions(state: AppState): readonly NameId[] {
  return state.selection.filter((name) => sketchOfRegion(inputView(state), name) !== null);
}

/** Whether the scope of the operation is set where it needs one. */
export function operationComplete(operation: Operation): boolean {
  return operation.type === 'newBody' || operation.scope.length > 0;
}

/** The texts of the field of the regions: its label and what to pick. */
export interface RegionsTexts {
  readonly label: MessageKey;
  readonly hint: MessageKey;
}

/** The texts of the regions of one profile, which most features with a tool body take. */
const PROFILE_TEXTS: RegionsTexts = { label: 'toolBody.regions', hint: 'toolBody.regionsHint' };

/**
 * The field of the regions of a feature with a tool body, labelled by `texts`: by default the regions of one profile;
 * a feature that reads them otherwise says so (e.g. the sections of a loft, one per sketch).
 *
 * # Preconditions
 * None.
 */
export function regionsField<S extends ToolSpec>(texts: RegionsTexts = PROFILE_TEXTS): SpecField<S> {
  return nameListField(
    { id: 'regions', label: texts.label, hint: texts.hint, kinds: ['region'] },
    (spec) => spec.regions,
    (spec, regions) => ({ ...spec, regions }),
  );
}

/**
 * The field of the bodies a feature with a tool body acts on, picked by their faces.
 *
 * # Preconditions
 * None.
 */
export function scopeField<S extends ToolSpec>(): SpecField<S> {
  return nameListField(
    { id: 'scope', label: 'toolBody.scope', hint: 'toolBody.scopeHint', kinds: ['face'] },
    (spec) => scopeOf(spec.operation),
    (spec, scope) =>
      spec.operation.type === 'newBody' ? spec : { ...spec, operation: operationOf(spec.operation.type, scope) },
    (hit, spec, state) => (spec.operation.type === 'newBody' ? null : pickedBody(hit, state)),
  );
}

/** Properties of a section of a feature with a tool body. */
interface ToolSectionProps<S extends ToolSpec> {
  readonly spec: S;
  readonly change: (spec: S) => void;
}

/** Properties of the section of the regions. */
interface RegionsSectionProps<S extends ToolSpec> extends ToolSectionProps<S> {
  /** The field of the regions, the module's own, so that the page and the module share one. */
  readonly field: SpecField<S>;
  /** The title of the section; by default the profile. */
  readonly title?: MessageKey;
}

/** The section of the regions that form the profile, or what the feature makes of them (`title`). */
export function RegionsSection<S extends ToolSpec>({
  spec,
  change,
  field,
  title = 'toolBody.regionsSection',
}: RegionsSectionProps<S>) {
  return (
    <Section title={title} icon="sketch">
      <SelectionBox field={field} spec={spec} change={change} />
    </Section>
  );
}

/** Properties of the section of the result. */
interface OperationSectionProps<S extends ToolSpec> extends ToolSectionProps<S> {
  /** The field of the scope, the module's own, so that the page and the module share one. */
  readonly scope: SpecField<S>;
}

/** The section of the result: the operation chosen by icon, and the bodies it acts on. */
export function OperationSection<S extends ToolSpec>({ spec, change, scope }: OperationSectionProps<S>) {
  const { app } = useUiContext();
  const { operation } = spec;
  return (
    <Section title="toolBody.operationSection" icon="part">
      <IconChoiceField
        label="toolBody.operation"
        value={operation.type}
        options={OPERATION_OPTIONS}
        change={(kind) =>
          change({ ...spec, operation: withOperationKind(operation, kind, bodyNames(app.store.getState())) })
        }
      />
      {operation.type !== 'newBody' && <SelectionBox field={scope} spec={spec} change={change} />}
    </Section>
  );
}
