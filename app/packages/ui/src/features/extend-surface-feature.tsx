// The extend surface feature: boundary edges of surface bodies moved outward by a distance, measured along the surface
// of their face, which grows up to them. Which edges are boundary edges and how what joins them runs on the kernel
// decides.
import type { FeatureParameter, Revived } from '@purrametric/protocol';
import { type AppState, inputView, viewObjects } from '@purrametric/store';

import { command, hasBody, inModel } from '../commands/command';
import { MeasureField, Section, SelectionBox } from './fields';
import {
  type FeatureModule,
  type FeaturePageProps,
  ghostPreview,
  nameListField,
  ON_SURFACES_TAB,
  openPage,
  type SpecOf,
} from './feature-module';

type ExtendSpec = SpecOf<'extendSurface'>;

/** The distance of a new extension in millimetres: a strip that shows on a part of usual size. */
export const DEFAULT_EXTEND_DISTANCE = 5;

/** The code of the error of a distance that is not above zero. */
const DISTANCE_FAILURE = 'Parameter.LengthNotPositive';

/** The field of the edges to move; a pick toggles one. */
const EDGES = nameListField<ExtendSpec>(
  { id: 'edges', label: 'extendSurface.edges', hint: 'extendSurface.edgesHint', kinds: ['edge'] },
  (spec) => spec.edges,
  (spec, edges) => ({ ...spec, edges }),
);

/** Whether the feature has an edge to move. */
function complete(spec: ExtendSpec): boolean {
  return spec.edges.length > 0;
}

/**
 * The parameters of a new extend surface feature: the selected edges, moved by `DEFAULT_EXTEND_DISTANCE`.
 *
 * # Preconditions
 * None.
 */
export function newExtendSurface(state: AppState): ExtendSpec {
  const objects = viewObjects(inputView(state));
  return {
    type: 'extendSurface',
    edges: state.selection.filter((name) => objects.get(name)?.kind === 'edge'),
    distance: DEFAULT_EXTEND_DISTANCE,
  };
}

function ExtendSurfacePage({ spec, failure, change }: FeaturePageProps<'extendSurface'>) {
  return (
    <Section title="extendSurface.section" icon="extendSurface">
      <SelectionBox field={EDGES} spec={spec} change={change} />
      <MeasureField
        label="extendSurface.distance"
        number={{ type: 'distance' }}
        unit="length"
        value={spec.distance}
        change={(distance) => change({ ...spec, distance })}
        invalid={failure === DISTANCE_FAILURE}
      />
    </Section>
  );
}

/** The numbers of an extended sheet: the distance its boundary moves. */
const DISTANCE_NUMBERS: readonly Revived<FeatureParameter>[] = [{ type: 'distance' }];

/** The extend surface feature in the registry. */
export const EXTEND_SURFACE_FEATURE: FeatureModule<'extendSurface'> = {
  kind: 'extendSurface',
  icon: 'extendSurface',
  label: 'token.ExtendSurface',
  numbers: () => DISTANCE_NUMBERS,
  fields: () => [EDGES],
  previewable: complete,
  previewModes: true,
  kernelDecides: false,
  focus: null,
  complete,
  Page: ExtendSurfacePage,
  measures: null,
  markers: null,
  manipulator: null,
  commands: [
    command({
      id: 'extendSurface',
      icon: 'extendSurface',
      label: 'token.ExtendSurface',
      tip: 'tip.extendSurface',
      enabled: (context) => inModel(context) && hasBody(context.state),
      run: ({ app, ui, state }) => openPage(app, ui, EXTEND_SURFACE_FEATURE, newExtendSurface(state), null),
    }),
  ],
  defaultPreview: ghostPreview,
  toolbar: ['extendSurface'],
  group: 'modify',
  tabs: ON_SURFACES_TAB,
  treeMenu: [],
  placement: null,
  open: null,
};
