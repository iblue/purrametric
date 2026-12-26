// The planar surface feature: curves that close in one plane bound planar faces, each a surface body of its own. What
// is chosen is the boundary: regions and curves of sketches, edges of bodies and pieces of either, also mixed. Which
// curves join into chains, which chains lie inside which and where the plane lies the kernel decides.
import { type AppState, inputView, sketchOfRegion } from '@purrametric/store';

import { command, inModel } from '../commands/command';
import { Section, SelectionBox } from './fields';
import {
  CURVE_OR_PIECE_KINDS,
  type FeatureModule,
  type FeaturePageProps,
  fullPreview,
  nameListField,
  noNumbers,
  ON_SURFACES_TAB,
  openPage,
  selectedCurvesOrPieces,
  type SpecOf,
} from './feature-module';

type PlanarSpec = SpecOf<'planarSurface'>;

/**
 * The field of the boundary: regions and curves of sketches and edges of bodies, in the order picked; a pick toggles
 * one. Where points of a sketch cut a curve or an edge, the piece under the pointer is picked. The first tells which
 * way the faces face.
 */
const BOUNDARY = nameListField<PlanarSpec>(
  {
    id: 'boundary',
    label: 'planarSurface.boundary',
    hint: 'planarSurface.boundaryHint',
    kinds: ['region', ...CURVE_OR_PIECE_KINDS],
  },
  (spec) => spec.boundary,
  (spec, boundary) => ({ ...spec, boundary }),
);

/** Whether the feature has something that could bound a face. */
function complete(spec: PlanarSpec): boolean {
  return spec.boundary.length > 0;
}

/**
 * The parameters of a new planar surface: what the selection holds of regions, of curves of sketches, of edges and of
 * pieces of either, in the order selected.
 *
 * # Preconditions
 * None.
 */
export function newPlanarSurface(state: AppState): PlanarSpec {
  const view = inputView(state);
  const curves = new Set(selectedCurvesOrPieces(state));
  return {
    type: 'planarSurface',
    boundary: state.selection.filter((name) => sketchOfRegion(view, name) !== null || curves.has(name)),
  };
}

function PlanarSurfacePage({ spec, change }: FeaturePageProps<'planarSurface'>) {
  return (
    <Section title="planarSurface.section" icon="planarSurface">
      <SelectionBox field={BOUNDARY} spec={spec} change={change} />
    </Section>
  );
}

/** The planar surface feature in the registry. */
export const PLANAR_SURFACE_FEATURE: FeatureModule<'planarSurface'> = {
  kind: 'planarSurface',
  icon: 'planarSurface',
  label: 'token.PlanarSurface',
  numbers: noNumbers,
  fields: () => [BOUNDARY],
  previewable: complete,
  previewModes: true,
  kernelDecides: false,
  focus: null,
  complete,
  Page: PlanarSurfacePage,
  measures: null,
  markers: null,
  manipulator: null,
  commands: [
    command({
      id: 'planarSurface',
      icon: 'planarSurface',
      label: 'token.PlanarSurface',
      tip: 'tip.planarSurface',
      enabled: inModel,
      run: ({ app, ui, state }) => openPage(app, ui, PLANAR_SURFACE_FEATURE, newPlanarSurface(state), null),
    }),
  ],
  defaultPreview: fullPreview,
  toolbar: ['planarSurface'],
  group: 'boundaries',
  tabs: ON_SURFACES_TAB,
  treeMenu: [],
  placement: null,
  open: null,
};
