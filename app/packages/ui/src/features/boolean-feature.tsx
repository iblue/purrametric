// The boolean feature: bodies united, subtracted or intersected. Unite and intersect treat all bodies alike; subtract
// removes the tools from every target and can keep the tools as bodies. Bodies are picked by one of their faces.
import type { BooleanOperation, NameId, Revived } from '@purrametric/protocol';
import { type AppState, bodyOfFace } from '@purrametric/store';

import { command, hasBody, inModel } from '../commands/command';
import { CheckField, IconChoiceField, type IconChoiceOption, Section, SelectionBox } from './fields';
import {
  type FeatureModule,
  type FeaturePageProps,
  nameItems,
  openPage,
  type SelectionField,
  type SpecOf,
  toggled,
} from './feature-module';

type BooleanSpec = SpecOf<'boolean'>;
type Operation = Revived<BooleanOperation>;

/** The kind of operation. */
export type BooleanKind = Operation['type'];

const KIND_OPTIONS: readonly IconChoiceOption<BooleanKind>[] = [
  { value: 'unite', label: 'boolean.operation.unite', icon: 'operationAdd' },
  { value: 'subtract', label: 'boolean.operation.subtract', icon: 'operationRemove' },
  { value: 'intersect', label: 'boolean.operation.intersect', icon: 'operationIntersect' },
];

/** The lists of bodies an operation has: the bodies, or the targets and the tools. */
interface Lists {
  readonly first: readonly NameId[];
  readonly tools: readonly NameId[];
}

/** The lists of an operation. */
function listsOf(operation: Operation): Lists {
  return operation.type === 'subtract'
    ? { first: operation.targets, tools: operation.tools }
    : { first: operation.bodies, tools: [] };
}

/**
 * The operation of a kind with the lists, keeping the bodies when the kind changes: subtracting takes the first body
 * as target and the others as tools, uniting or intersecting takes all of them.
 */
export function operationOf(kind: BooleanKind, lists: Lists, keepTools: boolean): Operation {
  if (kind === 'subtract') {
    const all = [...lists.first, ...lists.tools];
    const targets = lists.tools.length > 0 ? lists.first : all.slice(0, 1);
    const tools = lists.tools.length > 0 ? lists.tools : all.slice(1);
    return { type: 'subtract', targets, tools, keepTools };
  }
  return { type: kind, bodies: [...new Set([...lists.first, ...lists.tools])] };
}

/** A selection field of bodies, picked by a face: the bodies of a union or an intersection, or the targets or tools. */
function bodiesField(slot: 'first' | 'tools', label: 'boolean.bodies' | 'boolean.targets' | 'boolean.tools') {
  const field: SelectionField<'boolean'> = {
    id: label,
    label,
    hint: 'boolean.bodiesHint',
    kinds: ['face'],
    items: (spec) => nameItems(listsOf(spec.operation)[slot]),
    pick(spec, hit, state) {
      const body = hit.kind === 'face' ? bodyOfFace(state.views.Main, hit.name) : null;
      return body === null ? null : withList(spec, slot, (list) => toggled(list, body));
    },
    remove: (spec, item) =>
      item.kind === 'name' ? withList(spec, slot, (list) => list.filter((b) => b !== item.name)) : spec,
    renamed: (spec, rename) => withList(spec, slot, (list) => list.map(rename)),
  };
  return field;
}

/** The parameters with one list of bodies changed. */
function withList(
  spec: BooleanSpec,
  slot: 'first' | 'tools',
  change: (list: readonly NameId[]) => readonly NameId[],
): BooleanSpec {
  const { operation } = spec;
  if (operation.type === 'subtract') {
    return slot === 'first'
      ? { ...spec, operation: { ...operation, targets: change(operation.targets) } }
      : { ...spec, operation: { ...operation, tools: change(operation.tools) } };
  }
  return slot === 'first' ? { ...spec, operation: { ...operation, bodies: change(operation.bodies) } } : spec;
}

const BODIES = bodiesField('first', 'boolean.bodies');
const TARGETS = bodiesField('first', 'boolean.targets');
const TOOLS = bodiesField('tools', 'boolean.tools');

/** Whether the bodies suffice: two for a union or an intersection, a target and another tool for a subtraction. */
export function complete(spec: BooleanSpec): boolean {
  const { operation } = spec;
  if (operation.type === 'subtract') {
    return (
      operation.targets.length > 0 &&
      operation.tools.length > 0 &&
      !operation.targets.some((target) => operation.tools.includes(target))
    );
  }
  return operation.bodies.length >= 2;
}

/**
 * The parameters of a new boolean: a union of the bodies of the selected faces.
 *
 * # Preconditions
 * None.
 */
export function newBoolean(state: AppState): BooleanSpec {
  const view = state.views.Main;
  const bodies = state.selection.map((name) => bodyOfFace(view, name)).filter((body): body is NameId => body !== null);
  return { type: 'boolean', operation: { type: 'unite', bodies: [...new Set(bodies)] } };
}

function BooleanPage({ spec, change }: FeaturePageProps<'boolean'>) {
  const { operation } = spec;
  const keepTools = operation.type === 'subtract' && operation.keepTools;
  return (
    <Section title="boolean.section" icon="boolean">
      <IconChoiceField
        label="boolean.operation"
        value={operation.type}
        options={KIND_OPTIONS}
        change={(kind) => change({ ...spec, operation: operationOf(kind, listsOf(operation), keepTools) })}
      />
      {operation.type === 'subtract' ? (
        <>
          <SelectionBox field={TARGETS} spec={spec} change={change} />
          <SelectionBox field={TOOLS} spec={spec} change={change} />
          <CheckField
            label="boolean.keepTools"
            checked={operation.keepTools}
            change={(keep) => change({ ...spec, operation: { ...operation, keepTools: keep } })}
          />
        </>
      ) : (
        <SelectionBox field={BODIES} spec={spec} change={change} />
      )}
    </Section>
  );
}

/** The boolean feature in the registry. */
export const BOOLEAN_FEATURE: FeatureModule<'boolean'> = {
  kind: 'boolean',
  icon: 'boolean',
  label: 'feature.boolean',
  fields: (spec) => (spec.operation.type === 'subtract' ? [TARGETS, TOOLS] : [BODIES]),
  previewable: complete,
  complete,
  Page: BooleanPage,
  measures: null,
  commands: [
    command({
      id: 'boolean',
      icon: 'boolean',
      label: 'command.boolean',
      tip: 'tip.boolean',
      enabled: (context) => inModel(context) && hasBody(context.state),
      run: ({ app, ui, state }) => openPage(app, ui, BOOLEAN_FEATURE, newBoolean(state), null),
    }),
  ],
  toolbar: ['boolean'],
  treeMenu: [],
  placement: null,
  open: null,
};
