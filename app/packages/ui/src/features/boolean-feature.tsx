// The boolean feature: bodies united, subtracted or intersected. Unite and intersect treat all bodies alike; subtract
// removes the tools from every target and can keep the tools as bodies. Bodies are picked by one of their faces.
import type { BooleanOperation, NameId, Revived } from '@purrametric/protocol';
import { inputView, type AppState, bodyOfFace } from '@purrametric/store';

import { command, hasBody, inModel } from '../commands/command';
import { CheckField, IconChoiceField, type IconChoiceOption, Section, SelectionBox } from './fields';
import {
  type FeatureModule,
  type FeaturePageProps,
  ghostPreview,
  nameListField,
  noNumbers,
  ON_BOTH_TABS,
  openPage,
  pickedBody,
  type SelectionField,
  type SpecOf,
} from './feature-module';
import { type ResultKind, tabResultKind } from './tool-body';

type BooleanSpec = SpecOf<'boolean'>;
type Operation = Revived<BooleanOperation>;

/** The kind of operation. */
export type BooleanKind = Operation['type'];

const KIND_OPTIONS: readonly IconChoiceOption<BooleanKind>[] = [
  { value: 'unite', label: 'boolean.operation.unite', icon: 'operationAdd' },
  { value: 'subtract', label: 'boolean.operation.subtract', icon: 'operationRemove' },
  { value: 'intersect', label: 'operation.intersect', icon: 'operationIntersect' },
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
  const field: SelectionField<'boolean'> = nameListField(
    { id: label, label, hint: 'boolean.bodiesHint', kinds: ['face'] },
    (spec) => listsOf(spec.operation)[slot],
    (spec, list) => withList(spec, slot, list),
    (hit, _, state) => pickedBody(hit, state),
  );
  return field;
}

/** The parameters with one list of bodies replaced. */
function withList(spec: BooleanSpec, slot: 'first' | 'tools', list: readonly NameId[]): BooleanSpec {
  const { operation } = spec;
  if (operation.type === 'subtract') {
    return slot === 'first'
      ? { ...spec, operation: { ...operation, targets: list } }
      : { ...spec, operation: { ...operation, tools: list } };
  }
  return slot === 'first' ? { ...spec, operation: { ...operation, bodies: list } } : spec;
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
 * The parameters of a new boolean of the bodies of the selected faces: a union where new features build solids
 * (`kind`); where they build sheets a subtraction of the others from the first (see `operationOf`), since the kernel
 * unites no sheet, and cuts a solid with a sheet or a sheet with a solid.
 *
 * # Preconditions
 * None.
 */
export function newBoolean(state: AppState, kind: ResultKind): BooleanSpec {
  const view = inputView(state);
  const bodies = state.selection.map((name) => bodyOfFace(view, name)).filter((body): body is NameId => body !== null);
  const lists = { first: [...new Set(bodies)], tools: [] };
  return { type: 'boolean', operation: operationOf(kind === 'solid' ? 'unite' : 'subtract', lists, false) };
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
  label: 'token.Boolean',
  numbers: noNumbers,
  fields: (spec) => (spec.operation.type === 'subtract' ? [TARGETS, TOOLS] : [BODIES]),
  previewable: complete,
  previewModes: true,
  kernelDecides: false,
  focus: null,
  complete,
  Page: BooleanPage,
  measures: null,
  markers: null,
  manipulator: null,
  commands: [
    command({
      id: 'boolean',
      icon: 'boolean',
      label: 'token.Boolean',
      tip: 'tip.boolean',
      enabled: (context) => inModel(context) && hasBody(context.state),
      run: ({ app, ui, state, uiState }) =>
        openPage(app, ui, BOOLEAN_FEATURE, newBoolean(state, tabResultKind(uiState)), null),
    }),
  ],
  defaultPreview: ghostPreview,
  toolbar: ['boolean'],
  group: 'combine',
  tabs: ON_BOTH_TABS,
  treeMenu: [],
  placement: null,
  open: null,
};
