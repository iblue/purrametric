// The extrude feature: regions of a sketch extruded perpendicular to its plane, with how far (blind, up to a vertex,
// symmetric, or two sides), the direction, and what happens to the bodies (a new body, added to, removed from or
// intersected with bodies of a scope). Cutting is an extrusion that removes; there is no feature of its own, so that
// references to the extrusion's faces survive switching between adding and removing.
import type { EndCondition, ExtrudeExtent, ExtrudeOperation, NameId, Revived } from '@purrametric/protocol';
import { type AppState, bodyNames, bodyOfFace, sketchOfRegion } from '@purrametric/store';
import type { ReactNode } from 'react';

import { command, hasBody, inModel, key } from '../commands/command';
import { useUiContext } from '../context';
import type { MessageKey } from '../i18n/i18n';
import {
  ChoiceField,
  type ChoiceOption,
  IconChoiceField,
  type IconChoiceOption,
  LengthField,
  Section,
  SelectionBox,
  ToggleButton,
} from './fields';
import {
  type FeatureModule,
  type FeaturePageProps,
  nameItems,
  openPage,
  type SelectionField,
  type SpecOf,
  toggled,
} from './feature-module';

type ExtrudeSpec = SpecOf<'extrude'>;
type Extent = Revived<ExtrudeExtent>;
type End = Revived<EndCondition>;
type Operation = Revived<ExtrudeOperation>;

/**
 * The length of a new extrusion in millimetres: visible against a sketch of usual size (tens of millimetres) without
 * reaching far beyond it.
 */
export const DEFAULT_EXTRUDE_LENGTH = 10;

/** How the extent is chosen on the page. */
export type ExtentKind = 'blind' | 'upToVertex' | 'symmetric' | 'twoSides';

/** How one end of a two-sided extent is chosen. */
export type EndKind = 'blind' | 'upToVertex';

/** The kind of operation. */
export type OperationKind = Operation['type'];

const EXTENT_OPTIONS: readonly ChoiceOption<ExtentKind>[] = [
  { value: 'blind', label: 'extrude.extent.blind' },
  { value: 'upToVertex', label: 'extrude.extent.upToVertex' },
  { value: 'symmetric', label: 'extrude.extent.symmetric' },
  { value: 'twoSides', label: 'extrude.extent.twoSides' },
];

const END_OPTIONS: readonly ChoiceOption<EndKind>[] = [
  { value: 'blind', label: 'extrude.extent.blind' },
  { value: 'upToVertex', label: 'extrude.extent.upToVertex' },
];

const OPERATION_OPTIONS: readonly IconChoiceOption<OperationKind>[] = [
  { value: 'newBody', label: 'extrude.operation.newBody', icon: 'operationNew' },
  { value: 'add', label: 'extrude.operation.add', icon: 'operationAdd' },
  { value: 'remove', label: 'extrude.operation.remove', icon: 'operationRemove' },
  { value: 'intersect', label: 'extrude.operation.intersect', icon: 'operationIntersect' },
];

/** A length the extent has, to keep when its kind changes. */
function lengthOf(extent: Extent): number {
  if (extent.type === 'symmetric') {
    return extent.length;
  }
  const ends = extent.type === 'oneSide' ? [extent.end] : [extent.first, extent.second];
  for (const end of ends) {
    if (end.type === 'blind') {
      return end.length;
    }
  }
  return DEFAULT_EXTRUDE_LENGTH;
}

/**
 * The extent after the user chose another kind. An extent up to a vertex keeps the extent it has until a vertex is
 * picked, as a blind one if it was not one-sided: the parameters have no extent waiting for its vertex, so the page
 * awaits the vertex's field instead (see `awaitedEnds`).
 */
export function withExtentKind(extent: Extent, kind: ExtentKind): Extent {
  const length = lengthOf(extent);
  const blind: End = { type: 'blind', length };
  switch (kind) {
    case 'blind':
      return { type: 'oneSide', end: blind };
    case 'upToVertex':
      return extent.type === 'oneSide' ? extent : { type: 'oneSide', end: blind };
    case 'symmetric':
      return { type: 'symmetric', length };
    case 'twoSides':
      return { type: 'twoSides', first: extent.type === 'oneSide' ? extent.end : blind, second: blind };
  }
}

/** The ends of an extent the user can pick a vertex for, by field id. */
type EndSlot = 'end' | 'first' | 'second';

/** The slots of a one-sided extent, and of one with two sides. */
const ONE_SIDE_SLOTS: readonly EndSlot[] = ['end'];
const TWO_SIDES_SLOTS: readonly EndSlot[] = ['first', 'second'];

/**
 * The fields of the vertices the page awaits after the user chose the extent kind `kind`: that of a one-sided extent
 * up to a vertex until its vertex is picked, else none.
 */
export function awaitedEnds(extent: Extent, kind: ExtentKind): readonly EndSlot[] {
  return kind === 'upToVertex' && endAt(extent, 'end')?.type !== 'upToVertex' ? ONE_SIDE_SLOTS : [];
}

/**
 * How an end is chosen on the page: up to a vertex while the draft awaits its field (the end is blind until the vertex
 * is picked), else as the parameters have it.
 */
export function endKind(extent: Extent, slot: EndSlot, awaiting: readonly string[]): EndKind {
  return awaiting.includes(slot) ? 'upToVertex' : (endAt(extent, slot)?.type ?? 'blind');
}

/**
 * How the extent is chosen on the page: as the parameters have it, or up to a vertex while the draft awaits the vertex
 * of a one-sided extent.
 */
export function extentKind(extent: Extent, awaiting: readonly string[]): ExtentKind {
  return extent.type === 'oneSide' ? endKind(extent, 'end', awaiting) : extent.type;
}

/** The fields of every end, by id. */
const END_SLOTS: ReadonlySet<string> = new Set([...ONE_SIDE_SLOTS, ...TWO_SIDES_SLOTS]);

/** The awaited fields with those of the ends of the extent replaced by `ends`. */
function withAwaitedEnds(awaiting: readonly string[], ends: readonly EndSlot[]): readonly string[] {
  return [...awaiting.filter((id) => !END_SLOTS.has(id)), ...ends];
}

function endAt(extent: Extent, slot: EndSlot): End | null {
  if (slot === 'end') {
    return extent.type === 'oneSide' ? extent.end : null;
  }
  return extent.type === 'twoSides' ? extent[slot] : null;
}

function withEnd(extent: Extent, slot: EndSlot, end: End): Extent {
  if (slot === 'end') {
    return { type: 'oneSide', end };
  }
  const first = extent.type === 'twoSides' ? extent.first : end;
  const second = extent.type === 'twoSides' ? extent.second : end;
  return slot === 'first' ? { type: 'twoSides', first: end, second } : { type: 'twoSides', first, second: end };
}

/** The scope of an operation, empty for a new body. */
function scopeOf(operation: Operation): readonly NameId[] {
  return operation.type === 'newBody' ? [] : operation.scope;
}

/** The operation of a kind on a scope. */
function operationOf(kind: OperationKind, scope: readonly NameId[]): Operation {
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

const REGIONS: SelectionField<'extrude'> = {
  id: 'regions',
  label: 'extrude.regions',
  hint: 'extrude.regionsHint',
  kinds: ['region'],
  items: (spec) => nameItems(spec.regions),
  pick: (spec, hit) => (hit.kind === 'region' ? { ...spec, regions: toggled(spec.regions, hit.name) } : null),
  remove: (spec, item) =>
    item.kind === 'name' ? { ...spec, regions: spec.regions.filter((r) => r !== item.name) } : spec,
  renamed: (spec, rename) => ({ ...spec, regions: spec.regions.map(rename) }),
};

const SCOPE: SelectionField<'extrude'> = {
  id: 'scope',
  label: 'extrude.scope',
  hint: 'extrude.scopeHint',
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
    return {
      ...spec,
      operation: operationOf(
        spec.operation.type,
        spec.operation.scope.filter((b) => b !== item.name),
      ),
    };
  },
  renamed: (spec, rename) =>
    spec.operation.type === 'newBody'
      ? spec
      : { ...spec, operation: operationOf(spec.operation.type, spec.operation.scope.map(rename)) },
};

/** The field of the vertex an end goes up to. */
function vertexField(slot: EndSlot, label: MessageKey): SelectionField<'extrude'> {
  return {
    id: slot,
    label,
    hint: 'extrude.vertexHint',
    kinds: ['vertex'],
    items(spec) {
      const end = endAt(spec.extent, slot);
      return end?.type === 'upToVertex' ? [{ kind: 'name', name: end.vertex }] : [];
    },
    pick: (spec, hit) =>
      hit.kind === 'vertex'
        ? { ...spec, extent: withEnd(spec.extent, slot, { type: 'upToVertex', vertex: hit.name }) }
        : null,
    remove: (spec) => ({
      ...spec,
      extent: withEnd(spec.extent, slot, { type: 'blind', length: DEFAULT_EXTRUDE_LENGTH }),
    }),
    renamed(spec, rename) {
      const end = endAt(spec.extent, slot);
      return end?.type === 'upToVertex'
        ? { ...spec, extent: withEnd(spec.extent, slot, { type: 'upToVertex', vertex: rename(end.vertex) }) }
        : spec;
    },
  };
}

const END_VERTEX = vertexField('end', 'extrude.vertex');
const FIRST_VERTEX = vertexField('first', 'extrude.firstVertex');
const SECOND_VERTEX = vertexField('second', 'extrude.secondVertex');

/** Whether an end is valid: up to a vertex always (it has its vertex), blind with a positive length. */
function positive(end: End): boolean {
  return end.type === 'upToVertex' || end.length > 0;
}

/** Whether an extent's lengths are valid. */
function validExtent(extent: Extent): boolean {
  switch (extent.type) {
    case 'oneSide':
      return positive(extent.end);
    case 'twoSides':
      return positive(extent.first) && positive(extent.second);
    case 'symmetric':
      return extent.length > 0;
  }
}

/** Whether the parameters describe an extrusion the kernel can build. */
function complete(spec: ExtrudeSpec): boolean {
  return (
    spec.regions.length > 0 &&
    validExtent(spec.extent) &&
    (spec.operation.type === 'newBody' || spec.operation.scope.length > 0)
  );
}

/**
 * The parameters of a new extrusion: the selected regions, one side blind by the default length, and either a new
 * body or (for a cut) removing from every body of the part. The scope is always an explicit list of bodies in the
 * parameters, never "all bodies" by convention: a new cut lists every body, as does a change to an operation with a
 * scope while the scope is empty (see `withOperationKind`), and the user narrows it.
 *
 * # Preconditions
 * None.
 */
export function newExtrude(state: AppState, operation: 'newBody' | 'remove'): ExtrudeSpec {
  const regions = state.selection.filter((name) => sketchOfRegion(state.views.Main, name) !== null);
  return {
    type: 'extrude',
    regions,
    extent: { type: 'oneSide', end: { type: 'blind', length: DEFAULT_EXTRUDE_LENGTH } },
    flip: false,
    operation: operationOf(operation, bodyNames(state)),
  };
}

/** Properties of the editor of one end. */
interface EndEditorProps extends FeaturePageProps<'extrude'> {
  readonly slot: EndSlot;
  /** Whether the user chooses how the end is given; else the extent's kind decides it. */
  readonly choosable: boolean;
  /** The control in front of the end's length, if it has one (see `directionShownAtLength`). */
  readonly leading?: ReactNode;
}

/**
 * The editor of one end: blind with its length, or up to a vertex. Choosing a vertex, and removing the picked one,
 * makes the draft await the vertex's field; picking one ends that.
 */
function EndEditor({ spec, awaiting, change, slot, choosable, leading }: EndEditorProps) {
  const { ui } = useUiContext();
  const end = endAt(spec.extent, slot);
  const kind = endKind(spec.extent, slot, awaiting);
  const field = slot === 'end' ? END_VERTEX : slot === 'first' ? FIRST_VERTEX : SECOND_VERTEX;
  const others = awaiting.filter((id) => id !== slot);
  return (
    <>
      {choosable && (
        <ChoiceField
          label={slot === 'first' ? 'extrude.firstEnd' : 'extrude.secondEnd'}
          value={kind}
          options={END_OPTIONS}
          change={(next) => {
            if (next === 'blind') {
              const blind: End = { type: 'blind', length: lengthOf(spec.extent) };
              change({ ...spec, extent: withEnd(spec.extent, slot, blind) }, others);
            } else {
              ui.setState({ activeField: slot });
              change(spec, end?.type === 'upToVertex' ? others : [...others, slot]);
            }
          }}
        />
      )}
      {kind === 'blind' && end?.type === 'blind' && (
        <LengthField
          label="extrude.length"
          value={end.length}
          leading={leading}
          change={(length) => change({ ...spec, extent: withEnd(spec.extent, slot, { type: 'blind', length }) })}
        />
      )}
      {kind === 'upToVertex' && (
        <SelectionBox field={field} spec={spec} change={(next) => change(next, [...others, slot])} />
      )}
    </>
  );
}

/**
 * Whether the button that reverses the direction stands in front of a length: that of the end in the direction (the
 * one end of a one-sided extent, the first of two sides) if the end is blind; else it stands in front of the extent's
 * choice. A symmetric extent has no direction to reverse and shows no button.
 */
export function directionShownAtLength(extent: Extent, awaiting: readonly string[]): boolean {
  const kind = extentKind(extent, awaiting);
  if (kind === 'symmetric') {
    return false;
  }
  const slot: EndSlot = kind === 'twoSides' ? 'first' : 'end';
  return endKind(extent, slot, awaiting) === 'blind' && endAt(extent, slot)?.type === 'blind';
}

function ExtrudePage({ spec, awaiting, change }: FeaturePageProps<'extrude'>) {
  const { ui } = useUiContext();
  const { extent } = spec;
  const kind = extentKind(extent, awaiting);
  const props = { spec, awaiting, change };
  const atLength = directionShownAtLength(extent, awaiting);
  const direction = (
    <ToggleButton icon="flip" label="extrude.flip" pressed={spec.flip} change={(flip) => change({ ...spec, flip })} />
  );
  return (
    <>
      <Section title="extrude.regionsSection" icon="sketch">
        <SelectionBox field={REGIONS} spec={spec} change={change} />
      </Section>
      <Section title="extrude.extentSection" icon="extrude">
        <ChoiceField
          label="extrude.extent"
          value={kind}
          options={EXTENT_OPTIONS}
          leading={kind !== 'symmetric' && !atLength ? direction : undefined}
          change={(next) => {
            if (next === 'upToVertex') {
              ui.setState({ activeField: 'end' });
            }
            const nextExtent = withExtentKind(extent, next);
            change({ ...spec, extent: nextExtent }, withAwaitedEnds(awaiting, awaitedEnds(nextExtent, next)));
          }}
        />
        {(kind === 'blind' || kind === 'upToVertex') && (
          <EndEditor {...props} slot="end" choosable={false} leading={atLength ? direction : undefined} />
        )}
        {kind === 'symmetric' && extent.type === 'symmetric' && (
          <LengthField
            label="extrude.totalLength"
            value={extent.length}
            change={(length) => change({ ...spec, extent: { type: 'symmetric', length } })}
          />
        )}
        {kind === 'twoSides' && (
          <>
            <EndEditor {...props} slot="first" choosable leading={atLength ? direction : undefined} />
            <EndEditor {...props} slot="second" choosable />
          </>
        )}
      </Section>
      <OperationSection {...props} />
    </>
  );
}

function OperationSection({ spec, change }: FeaturePageProps<'extrude'>) {
  const { app } = useUiContext();
  const { operation } = spec;
  return (
    <Section title="extrude.operationSection" icon="part">
      <IconChoiceField
        label="extrude.operation"
        value={operation.type}
        options={OPERATION_OPTIONS}
        change={(kind) =>
          change({ ...spec, operation: withOperationKind(operation, kind, bodyNames(app.store.getState())) })
        }
      />
      {operation.type !== 'newBody' && <SelectionBox field={SCOPE} spec={spec} change={change} />}
    </Section>
  );
}

/** The extrude feature in the registry. */
export const EXTRUDE_FEATURE: FeatureModule<'extrude'> = {
  kind: 'extrude',
  icon: 'extrude',
  label: 'feature.extrude',
  fields: () => [REGIONS, END_VERTEX, FIRST_VERTEX, SECOND_VERTEX, SCOPE],
  previewable: complete,
  complete,
  Page: ExtrudePage,
  commands: [
    command({
      id: 'extrude',
      icon: 'extrude',
      label: 'command.extrude',
      tip: 'tip.extrude',
      shortcut: key('e'),
      enabled: inModel,
      run: ({ app, ui, state }) => openPage(app, ui, EXTRUDE_FEATURE, newExtrude(state, 'newBody'), null),
    }),
    command({
      id: 'cut',
      icon: 'cut',
      label: 'command.cut',
      tip: 'tip.cut',
      enabled: (context) => inModel(context) && hasBody(context.state),
      run: ({ app, ui, state }) => openPage(app, ui, EXTRUDE_FEATURE, newExtrude(state, 'remove'), null),
    }),
  ],
  toolbar: ['extrude', 'cut'],
  treeMenu: [],
  placement: null,
  open: null,
};
