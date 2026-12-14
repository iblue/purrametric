// The pipe cut feature: a strip cut out of solids and surface bodies along edges, the zone a ball of a radius sweeps as
// it runs along them. The edges picked and every edge of the faces picked are cut along; what is left are surface
// bodies. How the strip ends at a vertex and where the bodies fall apart the kernel decides.
import type { AppState } from '@purrametric/store';

import { command, hasBody, inModel } from '../commands/command';
import { withinRange } from './expression';
import { MeasureField, Section, SelectionBox } from './fields';
import {
  type FeatureModule,
  type FeaturePageProps,
  ghostPreview,
  nameListField,
  noNumbers,
  ON_BOTH_TABS,
  openPage,
  selectedEdges,
  selectedFaces,
  type SpecOf,
} from './feature-module';

type PipeCutSpec = SpecOf<'pipeCut'>;

/** The radius of a new pipe cut in millimetres: a strip that shows on a part of usual size. */
export const DEFAULT_PIPE_RADIUS = 2;

/** The code of the error of a radius that is not above zero. */
const RADIUS_FAILURE = 'Parameter.LengthNotPositive';

/** The field of the edges to cut along; a pick toggles one. */
const EDGES = nameListField<PipeCutSpec>(
  { id: 'edges', label: 'pipeCut.edges', hint: 'pipeCut.edgesHint', kinds: ['edge'] },
  (spec) => spec.edges,
  (spec, edges) => ({ ...spec, edges }),
);

/** The field of the faces, of any body, along every edge of which the cut runs; a pick toggles one. */
const FACES = nameListField<PipeCutSpec>(
  { id: 'faces', label: 'pipeCut.faces', hint: 'pipeCut.facesHint', kinds: ['face'] },
  (spec) => spec.faces,
  (spec, faces) => ({ ...spec, faces }),
);

/** Whether the feature has an edge or a face to cut along. */
function complete(spec: PipeCutSpec): boolean {
  return spec.edges.length > 0 || spec.faces.length > 0;
}

/**
 * The parameters of a new pipe cut feature: the selected edges and the selected faces, of solids and of surface bodies,
 * cut along with a ball of `DEFAULT_PIPE_RADIUS`.
 *
 * # Preconditions
 * None.
 */
export function newPipeCut(state: AppState): PipeCutSpec {
  return {
    type: 'pipeCut',
    edges: selectedEdges(state),
    faces: selectedFaces(state),
    radius: DEFAULT_PIPE_RADIUS,
  };
}

function PipeCutPage({ spec, failure, change }: FeaturePageProps<'pipeCut'>) {
  return (
    <Section title="pipeCut.section" icon="pipeCut">
      <SelectionBox field={EDGES} spec={spec} change={change} />
      <SelectionBox field={FACES} spec={spec} change={change} />
      <MeasureField
        label="pipeCut.radius"
        unit="length"
        value={spec.radius}
        change={(radius) => change({ ...spec, radius })}
        invalid={failure === RADIUS_FAILURE && !withinRange('positive', spec.radius)}
      />
    </Section>
  );
}

/** The pipe cut feature in the registry. */
export const PIPE_CUT_FEATURE: FeatureModule<'pipeCut'> = {
  kind: 'pipeCut',
  icon: 'pipeCut',
  label: 'token.PipeCut',
  numbers: noNumbers,
  fields: () => [EDGES, FACES],
  previewable: complete,
  previewModes: true,
  kernelDecides: false,
  focus: null,
  complete,
  Page: PipeCutPage,
  measures: null,
  markers: null,
  manipulator: null,
  commands: [
    command({
      id: 'pipeCut',
      icon: 'pipeCut',
      label: 'token.PipeCut',
      tip: 'tip.pipeCut',
      enabled: (context) => inModel(context) && hasBody(context.state),
      run: ({ app, ui, state }) => openPage(app, ui, PIPE_CUT_FEATURE, newPipeCut(state), null),
    }),
  ],
  defaultPreview: ghostPreview,
  toolbar: ['pipeCut'],
  group: 'modify',
  tabs: ON_BOTH_TABS,
  treeMenu: [],
  placement: null,
  open: null,
};
