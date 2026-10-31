// What the features that sweep regions of a sketch into tool bodies share on their pages (Extrude, Revolve, Sweep):
// the field of the regions, and the result kind with its scope (a new body, or added to, removed from or intersected
// with bodies). The kernel shares the same result kind among the three.
import type { NameId, Revived, ToolOperation } from '@purrametric/protocol';
import { type AppState, bodyNames, bodyOfFace, sketchOfRegion, toggled } from '@purrametric/store';

import { useUiContext } from '../context';
import { type IconChoiceOption, IconChoiceField, Section, SelectionBox } from './fields';
import { nameItems, type SpecField } from './feature-module';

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
  { value: 'intersect', label: 'toolBody.operation.intersect', icon: 'operationIntersect' },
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
 * The operation of a new feature: a new body, or (for a cut) removing from every body of the part. The scope is always
 * an explicit list of bodies in the parameters, never "all bodies" by convention: a new cut lists every body, as does a
 * change to an operation with a scope while the scope is empty (see `withOperationKind`), and the user narrows it.
 *
 * # Preconditions
 * None.
 */
export function newOperation(state: AppState, kind: 'newBody' | 'remove'): Operation {
  return operationOf(kind, bodyNames(state));
}

/**
 * The selected regions, which a new feature takes as its profile.
 *
 * # Preconditions
 * None.
 */
export function selectedRegions(state: AppState): readonly NameId[] {
  return state.selection.filter((name) => sketchOfRegion(state.views.Main, name) !== null);
}

/** Whether the scope of the operation is set where it needs one. */
export function operationComplete(operation: Operation): boolean {
  return operation.type === 'newBody' || operation.scope.length > 0;
}

/**
 * The field of the regions of a feature with a tool body.
 *
 * # Preconditions
 * None.
 */
export function regionsField<S extends ToolSpec>(): SpecField<S> {
  return {
    id: 'regions',
    label: 'toolBody.regions',
    hint: 'toolBody.regionsHint',
    kinds: ['region'],
    items: (spec) => nameItems(spec.regions),
    pick: (spec, hit) => (hit.kind === 'region' ? { ...spec, regions: toggled(spec.regions, hit.name) } : null),
    remove: (spec, item) =>
      item.kind === 'name' ? { ...spec, regions: spec.regions.filter((r) => r !== item.name) } : spec,
    renamed: (spec, rename) => ({ ...spec, regions: spec.regions.map(rename) }),
  };
}

/**
 * The field of the bodies a feature with a tool body acts on, picked by their faces.
 *
 * # Preconditions
 * None.
 */
export function scopeField<S extends ToolSpec>(): SpecField<S> {
  return {
    id: 'scope',
    label: 'toolBody.scope',
    hint: 'toolBody.scopeHint',
    kinds: ['face'],
    items: (spec) => nameItems(scopeOf(spec.operation)),
    pick(spec, hit, state) {
      const body = hit.kind === 'face' ? bodyOfFace(state.views.Main, hit.name) : null;
      if (body === null || spec.operation.type === 'newBody') {
        return null;
      }
      return { ...spec, operation: operationOf(spec.operation.type, toggled(spec.operation.scope, body)) };
    },
    remove(spec, item) {
      if (item.kind !== 'name' || spec.operation.type === 'newBody') {
        return spec;
      }
      const scope = spec.operation.scope.filter((b) => b !== item.name);
      return { ...spec, operation: operationOf(spec.operation.type, scope) };
    },
    renamed: (spec, rename) =>
      spec.operation.type === 'newBody'
        ? spec
        : { ...spec, operation: operationOf(spec.operation.type, spec.operation.scope.map(rename)) },
  };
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
}

/** The section of the regions that form the profile. */
export function RegionsSection<S extends ToolSpec>({ spec, change, field }: RegionsSectionProps<S>) {
  return (
    <Section title="toolBody.regionsSection" icon="sketch">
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
