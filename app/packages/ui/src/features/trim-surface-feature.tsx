// The trim surface feature: surface bodies trimmed at a tool, bodies or a plane, of which the pieces in front of the
// tool or behind it remain; the tool stays as it is. Bodies are picked by one of their faces. The tool has one field
// on the page, whatever its kind: a base plane or a construction plane picked into it is the plane to trim at, and a
// face stands for its body or, once the tool is a plane, for the plane it lies in.
import type { NameId } from '@purrametric/protocol';
import { type AppState, bodyOfFace, inputView } from '@purrametric/store';

import { command, hasBody, inModel } from '../commands/command';
import { ChoiceField, type ChoiceOption, Section, SelectionBox } from './fields';
import {
  type FeatureModule,
  type FeaturePageProps,
  fullPreview,
  nameListField,
  noNumbers,
  ON_SURFACES_TAB,
  openPage,
  pickedBody,
  type PickedObject,
  type SelectionField,
  type SpecOf,
} from './feature-module';
import { DEFAULT_PLANE_CHOICE, pickedChoice, planeChoiceField } from './plane-choice';

type TrimSpec = SpecOf<'trimSurface'>;

/** What a trim is made at: bodies or a plane. */
type ToolKind = TrimSpec['tool']['type'];

/** Which pieces remain. */
type Keep = TrimSpec['keep'];

/**
 * The surface body a picked face belongs to, or none for a face of a solid and for any other object.
 *
 * # Preconditions
 * None.
 */
export function pickedSheet(hit: PickedObject, state: AppState): NameId | null {
  const body = pickedBody(hit, state);
  const solid = inputView(state).bodies.find((candidate) => candidate.name === body)?.solid;
  return solid === false ? body : null;
}

/** The field of the surface bodies to trim, each picked by one of its faces; a pick toggles one. */
const TARGETS = nameListField<TrimSpec>(
  { id: 'targets', label: 'trimSurface.targets', hint: 'trimSurface.targetsHint', kinds: ['face'] },
  (spec) => spec.targets,
  (spec, targets) => ({ ...spec, targets }),
  (hit, _, state) => pickedSheet(hit, state),
);

/**
 * The id of the field of the tool, of either kind: the field stays the active one when the kind of the tool changes.
 */
const TOOL_FIELD = 'tool';

/** The bodies trimmed at as a list of names, each picked by one of its faces. */
const TOOL_BODY_NAMES = nameListField<TrimSpec>(
  {
    id: TOOL_FIELD,
    label: 'trimSurface.toolBodies',
    hint: 'trimSurface.toolBodiesHint',
    kinds: ['face', 'basePlane', 'plane'],
  },
  (spec) => (spec.tool.type === 'bodies' ? spec.tool.bodies : []),
  (spec, bodies) => ({ ...spec, tool: { type: 'bodies', bodies } }),
  (hit, _, state) => pickedBody(hit, state),
);

/**
 * The field of the bodies trimmed at, solids or surfaces, each picked by one of its faces. A base plane or a
 * construction plane picked into it is no body: the tool becomes that plane.
 */
const TOOL_BODIES: SelectionField<'trimSurface'> = {
  ...TOOL_BODY_NAMES,
  pick(spec, hit, state) {
    const plane = hit.kind === 'basePlane' || hit.kind === 'plane' ? pickedChoice(hit) : null;
    return plane === null ? TOOL_BODY_NAMES.pick(spec, hit, state) : { ...spec, tool: { type: 'plane', plane } };
  },
};

/** The field of the plane trimmed at: one base plane, planar face or construction plane. */
const TOOL_PLANE = planeChoiceField<TrimSpec>(
  { id: TOOL_FIELD, label: 'trimSurface.toolPlane' },
  (spec) => (spec.tool.type === 'plane' ? spec.tool.plane : DEFAULT_PLANE_CHOICE),
  (spec, plane) => ({ ...spec, tool: { type: 'plane', plane } }),
);

/** The field of the tool of the parameters: its bodies or its plane. */
function toolField(spec: TrimSpec): SelectionField<'trimSurface'> {
  return spec.tool.type === 'bodies' ? TOOL_BODIES : TOOL_PLANE;
}

const TOOL_KINDS: readonly ChoiceOption<ToolKind>[] = [
  { value: 'bodies', label: 'trimSurface.tool.bodies' },
  { value: 'plane', label: 'trimSurface.tool.plane' },
];

const KEEPS: readonly ChoiceOption<Keep>[] = [
  { value: 'front', label: 'trimSurface.keep.front' },
  { value: 'behind', label: 'trimSurface.keep.behind' },
];

/**
 * The parameters with a tool of `kind`: unchanged if the tool is of that kind already, else with no body or with the
 * default plane.
 *
 * # Preconditions
 * None.
 */
export function withToolKind(spec: TrimSpec, kind: ToolKind): TrimSpec {
  if (spec.tool.type === kind) {
    return spec;
  }
  return {
    ...spec,
    tool: kind === 'bodies' ? { type: 'bodies', bodies: [] } : { type: 'plane', plane: DEFAULT_PLANE_CHOICE },
  };
}

/** Whether the trim has a surface to trim and something to trim it at. */
export function complete(spec: TrimSpec): boolean {
  return spec.targets.length > 0 && (spec.tool.type === 'plane' || spec.tool.bodies.length > 0);
}

/**
 * The parameters of a new trim: of the surface bodies of the selected faces, each once, at bodies still to pick,
 * keeping what lies in front of them.
 *
 * # Preconditions
 * None.
 */
export function newTrimSurface(state: AppState): TrimSpec {
  const view = inputView(state);
  const sheets = new Set(view.bodies.filter((body) => !body.solid).map((body) => body.name));
  const targets = state.selection
    .map((name) => bodyOfFace(view, name))
    .filter((body): body is NameId => body !== null && sheets.has(body));
  return { type: 'trimSurface', targets: [...new Set(targets)], tool: { type: 'bodies', bodies: [] }, keep: 'front' };
}

function TrimSurfacePage({ spec, change }: FeaturePageProps<'trimSurface'>) {
  return (
    <Section title="trimSurface.section" icon="trimSurface">
      <SelectionBox field={TARGETS} spec={spec} change={change} />
      <ChoiceField
        label="trimSurface.tool"
        value={spec.tool.type}
        options={TOOL_KINDS}
        change={(kind) => change(withToolKind(spec, kind))}
      />
      <SelectionBox field={toolField(spec)} spec={spec} change={change} />
      <ChoiceField
        label="trimSurface.keep"
        value={spec.keep}
        options={KEEPS}
        change={(keep) => change({ ...spec, keep })}
      />
    </Section>
  );
}

/** The trim surface feature in the registry. */
export const TRIM_SURFACE_FEATURE: FeatureModule<'trimSurface'> = {
  kind: 'trimSurface',
  icon: 'trimSurface',
  label: 'token.TrimSurface',
  numbers: noNumbers,
  fields: (spec) => [TARGETS, toolField(spec)],
  previewable: complete,
  previewModes: true,
  kernelDecides: false,
  focus: null,
  complete,
  Page: TrimSurfacePage,
  measures: null,
  markers: null,
  manipulator: null,
  commands: [
    command({
      id: 'trimSurface',
      icon: 'trimSurface',
      label: 'token.TrimSurface',
      tip: 'tip.trimSurface',
      enabled: (context) => inModel(context) && hasBody(context.state),
      run: ({ app, ui, state }) => openPage(app, ui, TRIM_SURFACE_FEATURE, newTrimSurface(state), null),
    }),
  ],
  defaultPreview: fullPreview,
  toolbar: ['trimSurface'],
  group: 'modify',
  tabs: ON_SURFACES_TAB,
  treeMenu: [],
  placement: null,
  open: null,
};
