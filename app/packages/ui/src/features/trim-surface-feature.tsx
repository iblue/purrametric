// The trim surface feature: surface bodies trimmed at a tool, bodies or a plane, of which the pieces in front of the
// tool or behind it remain; the tool stays as it is. Bodies are picked by one of their faces; the fields of the tool
// are those of `trim-tool`.
import type { NameId } from '@purrametric/protocol';
import { type AppState, inputView } from '@purrametric/store';

import { command, hasBody, inModel } from '../commands/command';
import { Section, SelectionBox } from './fields';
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
  selectedBodies,
  type SpecOf,
} from './feature-module';
import { hasTool, TrimToolPart, trimToolFields, type TrimToolTexts } from './trim-tool';

type TrimSpec = SpecOf<'trimSurface'>;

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

/** The texts of the fields of the tool of a trim. */
const TOOL_TEXTS: TrimToolTexts = {
  kind: 'trimSurface.tool',
  bodies: 'trimSurface.toolBodies',
  bodiesHint: 'trimSurface.toolBodiesHint',
  plane: 'trimSurface.toolPlane',
};

/** The fields of the tool of a trim. */
const TOOL = trimToolFields<TrimSpec>(TOOL_TEXTS);

/** Whether the trim has a surface to trim and something to trim it at. */
export function complete(spec: TrimSpec): boolean {
  return spec.targets.length > 0 && hasTool(spec);
}

/**
 * The parameters of a new trim: of the surface bodies of the selected faces, each once, at bodies still to pick,
 * keeping what lies in front of them.
 *
 * # Preconditions
 * None.
 */
export function newTrimSurface(state: AppState): TrimSpec {
  return {
    type: 'trimSurface',
    targets: selectedBodies(state, false),
    tool: { type: 'bodies', bodies: [] },
    keep: 'front',
  };
}

function TrimSurfacePage({ spec, change }: FeaturePageProps<'trimSurface'>) {
  return (
    <Section title="trimSurface.section" icon="trimSurface">
      <SelectionBox field={TARGETS} spec={spec} change={change} />
      <TrimToolPart spec={spec} change={change} fields={TOOL} texts={TOOL_TEXTS} />
    </Section>
  );
}

/** The trim surface feature in the registry. */
export const TRIM_SURFACE_FEATURE: FeatureModule<'trimSurface'> = {
  kind: 'trimSurface',
  icon: 'trimSurface',
  label: 'token.TrimSurface',
  numbers: noNumbers,
  fields: (spec) => [TARGETS, TOOL.of(spec)],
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
