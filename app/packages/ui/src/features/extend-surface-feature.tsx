// The extend surface feature: surface bodies extended at boundary edges. With the type Same surface the edges move
// outward by a distance, measured along the surface of their face, which grows up to them; with Linear and Soft each
// edge gets a new face beside it, by a distance or up to a plane. Which edges are boundary edges, how what joins them
// runs on and where a new face ends the kernel decides.
import type { ExtendEnd, ExtendShape, FeatureParameter, Revived } from '@purrametric/protocol';
import type { AppState } from '@purrametric/store';

import { command, hasBody, inModel } from '../commands/command';
import { ChoiceField, type ChoiceOption, MeasureField, Section, SelectionBox } from './fields';
import {
  type FeatureModule,
  type FeaturePageProps,
  ghostPreview,
  nameListField,
  ON_SURFACES_TAB,
  openPage,
  selectedEdges,
  type SpecOf,
} from './feature-module';
import { DEFAULT_PLANE_CHOICE, planeChoiceField } from './plane-choice';

type ExtendSpec = SpecOf<'extendSurface'>;

/** The distance of a new extension in millimetres: a strip that shows on a part of usual size. */
export const DEFAULT_EXTEND_DISTANCE = 5;

/** The code of the error of a distance that is not above zero. */
const DISTANCE_FAILURE = 'Parameter.LengthNotPositive';

/** The field of the edges to extend; a pick toggles one. */
const EDGES = nameListField<ExtendSpec>(
  { id: 'edges', label: 'extendSurface.edges', hint: 'extendSurface.edgesHint', kinds: ['edge'] },
  (spec) => spec.edges,
  (spec, edges) => ({ ...spec, edges }),
);

/**
 * The field of the plane an end up to a surface reaches: a base plane, planar face or construction plane. It holds
 * the default plane while the end lies at a distance, which a pick then turns into an end up to the plane picked.
 */
const TARGET = planeChoiceField<ExtendSpec>(
  { id: 'target', label: 'extendSurface.target', hint: 'extendSurface.targetHint' },
  (spec) => (spec.end.type === 'upToSurface' ? spec.end.plane : DEFAULT_PLANE_CHOICE),
  (spec, plane) => ({ ...spec, end: { type: 'upToSurface', plane } }),
);

const SHAPES: readonly ChoiceOption<ExtendShape>[] = [
  { value: 'sameSurface', label: 'extendSurface.shape.sameSurface' },
  { value: 'linear', label: 'extendSurface.shape.linear' },
  { value: 'soft', label: 'extendSurface.shape.soft' },
];

/** The kinds of end; up to a surface only for the shapes that add faces, see `endsOf`. */
type EndKind = ExtendEnd['type'];

const ENDS: readonly ChoiceOption<EndKind>[] = [
  { value: 'distance', label: 'extendSurface.end.distance' },
  { value: 'upToSurface', label: 'extendSurface.end.upToSurface' },
];

/** The ends the shape `shape` offers: Same surface grows the faces by a distance only. */
function endsOf(shape: ExtendShape): readonly ChoiceOption<EndKind>[] {
  return shape === 'sameSurface' ? ENDS.filter((end) => end.value === 'distance') : ENDS;
}

/** The end of the kind `kind`, keeping what `spec` has where it is of that kind already. */
function endOfKind(spec: ExtendSpec, kind: EndKind): ExtendEnd {
  if (spec.end.type === kind) {
    return spec.end;
  }
  return kind === 'distance'
    ? { type: 'distance', distance: DEFAULT_EXTEND_DISTANCE }
    : { type: 'upToSurface', plane: DEFAULT_PLANE_CHOICE };
}

/** `spec` with the shape `shape`: an end up to a surface becomes one at a distance where the shape offers none. */
function withShape(spec: ExtendSpec, shape: ExtendShape): ExtendSpec {
  const end = endsOf(shape).some((option) => option.value === spec.end.type) ? spec.end : endOfKind(spec, 'distance');
  return { ...spec, shape, end };
}

/** Whether the feature has an edge to extend. */
function complete(spec: ExtendSpec): boolean {
  return spec.edges.length > 0;
}

/**
 * The parameters of a new extend surface feature: the selected edges, extended on the same surface by
 * `DEFAULT_EXTEND_DISTANCE`.
 *
 * # Preconditions
 * None.
 */
export function newExtendSurface(state: AppState): ExtendSpec {
  return {
    type: 'extendSurface',
    edges: selectedEdges(state),
    shape: 'sameSurface',
    end: { type: 'distance', distance: DEFAULT_EXTEND_DISTANCE },
  };
}

function ExtendSurfacePage({ spec, failure, change }: FeaturePageProps<'extendSurface'>) {
  const end = spec.end;
  return (
    <Section title="extendSurface.section" icon="extendSurface">
      <SelectionBox field={EDGES} spec={spec} change={change} />
      <ChoiceField
        label="extendSurface.shape"
        value={spec.shape}
        options={SHAPES}
        change={(shape) => change(withShape(spec, shape))}
      />
      <ChoiceField
        label="extendSurface.end"
        value={end.type}
        options={endsOf(spec.shape)}
        change={(kind) => change({ ...spec, end: endOfKind(spec, kind) })}
      />
      {end.type === 'distance' ? (
        <MeasureField
          label="extendSurface.distance"
          number={DISTANCE}
          unit="length"
          value={end.distance}
          change={(distance) => change({ ...spec, end: { type: 'distance', distance } })}
          invalid={failure === DISTANCE_FAILURE}
        />
      ) : (
        <SelectionBox field={TARGET} spec={spec} change={change} />
      )}
    </Section>
  );
}

/** The number of the distance. */
const DISTANCE: Revived<FeatureParameter> = { type: 'distance' };

/** The numbers of an extension by a distance: the distance. */
const DISTANCE_NUMBERS: readonly Revived<FeatureParameter>[] = [DISTANCE];

/** No numbers: an extension up to a surface has none to type. */
const NO_NUMBERS: readonly Revived<FeatureParameter>[] = [];

/** The extend surface feature in the registry. */
export const EXTEND_SURFACE_FEATURE: FeatureModule<'extendSurface'> = {
  kind: 'extendSurface',
  icon: 'extendSurface',
  label: 'token.ExtendSurface',
  numbers: (spec) => (spec.end.type === 'distance' ? DISTANCE_NUMBERS : NO_NUMBERS),
  fields: (spec) => (spec.end.type === 'upToSurface' ? [EDGES, TARGET] : [EDGES]),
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
