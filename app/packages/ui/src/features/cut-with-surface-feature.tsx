// The cut with surface feature: solids cut at a tool, bodies or a plane, of which the part in front of the tool or
// behind it remains, closed by the pieces of the tool inside it; the tool stays as it is. Solids are picked by one of
// their faces; the fields of the tool are those of `trim-tool`.
import type { AppState } from '@purrametric/store';

import { command, hasBody, inModel } from '../commands/command';
import { Section, SelectionBox } from './fields';
import {
  type FeatureModule,
  type FeaturePageProps,
  fullPreview,
  nameListField,
  noNumbers,
  ON_BOTH_TABS,
  openPage,
  pickedSolid,
  selectedBodies,
  type SpecOf,
} from './feature-module';
import { hasTool, TrimToolPart, trimToolFields, type TrimToolTexts } from './trim-tool';

type CutSpec = SpecOf<'cutWithSurface'>;

/** The field of the solids to cut, each picked by one of its faces; a pick toggles one. */
const TARGETS = nameListField<CutSpec>(
  { id: 'targets', label: 'cutWithSurface.targets', hint: 'cutWithSurface.targetsHint', kinds: ['face'] },
  (spec) => spec.targets,
  (spec, targets) => ({ ...spec, targets }),
  (hit, _, state) => pickedSolid(hit, state),
);

/** The texts of the fields of the tool of a cut. */
const TOOL_TEXTS: TrimToolTexts = {
  kind: 'cutWithSurface.tool',
  bodies: 'cutWithSurface.toolBodies',
  bodiesHint: 'cutWithSurface.toolBodiesHint',
  plane: 'cutWithSurface.toolPlane',
};

/** The fields of the tool of a cut. */
const TOOL = trimToolFields<CutSpec>(TOOL_TEXTS);

/** Whether the cut has a solid to cut and something to cut it at. */
export function complete(spec: CutSpec): boolean {
  return spec.targets.length > 0 && hasTool(spec);
}

/**
 * The parameters of a new cut: of the solids of the selected faces, each once, at bodies still to pick, keeping what
 * lies in front of them.
 *
 * # Preconditions
 * None.
 */
export function newCutWithSurface(state: AppState): CutSpec {
  return {
    type: 'cutWithSurface',
    targets: selectedBodies(state, true),
    tool: { type: 'bodies', bodies: [] },
    keep: 'front',
  };
}

function CutWithSurfacePage({ spec, change }: FeaturePageProps<'cutWithSurface'>) {
  return (
    <Section title="cutWithSurface.section" icon="cutWithSurface">
      <SelectionBox field={TARGETS} spec={spec} change={change} />
      <TrimToolPart spec={spec} change={change} fields={TOOL} texts={TOOL_TEXTS} />
    </Section>
  );
}

/** The cut with surface feature in the registry. */
export const CUT_WITH_SURFACE_FEATURE: FeatureModule<'cutWithSurface'> = {
  kind: 'cutWithSurface',
  icon: 'cutWithSurface',
  label: 'token.CutWithSurface',
  numbers: noNumbers,
  fields: (spec) => [TARGETS, TOOL.of(spec)],
  previewable: complete,
  previewModes: true,
  kernelDecides: false,
  focus: null,
  complete,
  Page: CutWithSurfacePage,
  measures: null,
  markers: null,
  manipulator: null,
  commands: [
    command({
      id: 'cutWithSurface',
      icon: 'cutWithSurface',
      label: 'token.CutWithSurface',
      tip: 'tip.cutWithSurface',
      enabled: (context) => inModel(context) && hasBody(context.state),
      run: ({ app, ui, state }) => openPage(app, ui, CUT_WITH_SURFACE_FEATURE, newCutWithSurface(state), null),
    }),
  ],
  defaultPreview: fullPreview,
  toolbar: ['cutWithSurface'],
  group: 'combine',
  tabs: ON_BOTH_TABS,
  treeMenu: [],
  placement: null,
  open: null,
};
