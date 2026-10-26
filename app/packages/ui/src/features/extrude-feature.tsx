// The extrude feature: regions of a sketch extruded perpendicular to its plane, with how far (blind, up to a vertex,
// symmetric, or two sides), the direction, and what happens to the bodies (a new body, added to, removed from or
// intersected with bodies of a scope). Cutting is an extrusion that removes; there is no feature of its own, so that
// references to the extrusion's faces survive switching between adding and removing.
import type { EndCondition, ExtrudeExtent, ExtrudeOperation, NameId, Revived } from '@purrametric/protocol';
import { type AppState, bodyNames, bodyOfFace, sketchOfRegion } from '@purrametric/store';
import { useState } from 'react';

import { useUiContext } from '../context';
import type { MessageKey } from '../i18n/i18n';
import { CheckField, ChoiceField, type ChoiceOption, NumberField, Section, SelectionBox } from './fields';
import {
  type FeatureModule,
  type FeaturePageProps,
  nameItems,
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

const OPERATION_OPTIONS: readonly ChoiceOption<OperationKind>[] = [
  { value: 'newBody', label: 'extrude.operation.newBody' },
  { value: 'add', label: 'extrude.operation.add' },
  { value: 'remove', label: 'extrude.operation.remove' },
  { value: 'intersect', label: 'extrude.operation.intersect' },
];

/** The extent kind the parameters have. */
export function extentKind(extent: Extent): ExtentKind {
  if (extent.type === 'oneSide') {
    return extent.end.type;
  }
  return extent.type;
}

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
 * picked (the protocol has no extent waiting for its vertex), as a blind one if it was not one-sided.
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
 * body or (for a cut) removing from every body of the part. A scope is never filled implicitly elsewhere: which
 * bodies are affected is always explicit.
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

/** The editor of one end: blind with its length, or up to a vertex. */
function EndEditor({
  spec,
  change,
  slot,
  kind,
  setKind,
}: FeaturePageProps<'extrude'> & {
  readonly slot: EndSlot;
  readonly kind: EndKind;
  readonly setKind: ((kind: EndKind) => void) | null;
}) {
  const { ui } = useUiContext();
  const end = endAt(spec.extent, slot);
  const field = slot === 'end' ? END_VERTEX : slot === 'first' ? FIRST_VERTEX : SECOND_VERTEX;
  return (
    <>
      {setKind && (
        <ChoiceField
          label={slot === 'first' ? 'extrude.firstEnd' : 'extrude.secondEnd'}
          value={kind}
          options={END_OPTIONS}
          change={(next) => {
            setKind(next);
            if (next === 'blind') {
              change({ ...spec, extent: withEnd(spec.extent, slot, { type: 'blind', length: lengthOf(spec.extent) }) });
            } else {
              ui.setState({ activeField: slot });
            }
          }}
        />
      )}
      {kind === 'blind' && end?.type === 'blind' && (
        <NumberField
          label="extrude.length"
          value={end.length}
          unit="mm"
          change={(length) => change({ ...spec, extent: withEnd(spec.extent, slot, { type: 'blind', length }) })}
        />
      )}
      {kind === 'upToVertex' && <SelectionBox field={field} spec={spec} change={change} />}
    </>
  );
}

function ExtrudePage({ spec, change }: FeaturePageProps<'extrude'>) {
  const { ui } = useUiContext();
  const { extent } = spec;
  const [kind, setKind] = useState<ExtentKind>(() => extentKind(extent));
  const [firstKind, setFirstKind] = useState<EndKind>(() => (extent.type === 'twoSides' ? extent.first.type : 'blind'));
  const [secondKind, setSecondKind] = useState<EndKind>(() =>
    extent.type === 'twoSides' ? extent.second.type : 'blind',
  );
  const props = { spec, change };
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
          change={(next) => {
            setKind(next);
            const nextExtent = withExtentKind(extent, next);
            if (nextExtent.type === 'twoSides') {
              setFirstKind(nextExtent.first.type);
              setSecondKind(nextExtent.second.type);
            }
            if (next === 'upToVertex') {
              ui.setState({ activeField: 'end' });
            }
            change({ ...spec, extent: nextExtent });
          }}
        />
        {(kind === 'blind' || kind === 'upToVertex') && <EndEditor {...props} slot="end" kind={kind} setKind={null} />}
        {kind === 'symmetric' && extent.type === 'symmetric' && (
          <NumberField
            label="extrude.totalLength"
            value={extent.length}
            unit="mm"
            change={(length) => change({ ...spec, extent: { type: 'symmetric', length } })}
          />
        )}
        {kind === 'twoSides' && (
          <>
            <EndEditor {...props} slot="first" kind={firstKind} setKind={setFirstKind} />
            <EndEditor {...props} slot="second" kind={secondKind} setKind={setSecondKind} />
          </>
        )}
        <CheckField label="extrude.flip" checked={spec.flip} change={(flip) => change({ ...spec, flip })} />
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
      <ChoiceField
        label="extrude.operation"
        value={operation.type}
        options={OPERATION_OPTIONS}
        change={(kind) => {
          const scope = scopeOf(operation);
          const filled = scope.length > 0 ? scope : bodyNames(app.store.getState());
          change({ ...spec, operation: operationOf(kind, filled) });
        }}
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
};
