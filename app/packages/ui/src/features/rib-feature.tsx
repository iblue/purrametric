// The rib feature: material grown from chains of curves of one planar sketch, in its plane, to one side up to the
// solids that close it off, as a slab of a thickness about the plane, added to the solids. The page takes the curves,
// the solids, the thickness with its side about the plane, and the side of the chains the material grows to; where the
// chains, extended straight at their ends, meet the solids and which pieces they close off, the kernel decides.
import type { NameId } from '@purrametric/protocol';
import { type AppState, inputView, selectedFeature, sketchCurves, solidNames, viewObjects } from '@purrametric/store';

import { command, hasSolid, inModel } from '../commands/command';
import { CheckField, Section, SelectionBox } from './fields';
import {
  type FeatureModule,
  type FeaturePageProps,
  ghostPreview,
  nameListField,
  ON_FEATURES_TAB,
  openPage,
  pickedSolid,
  type SpecOf,
} from './feature-module';
import { DEFAULT_THICKNESS } from './thicken-feature';
import { type WallTexts, WallRows, wallNumbers } from './tool-body';

type RibSpec = SpecOf<'rib'>;

/** The field of the curves the ribs grow from, of one sketch; a pick toggles one. */
const CURVES = nameListField<RibSpec>(
  { id: 'curves', label: 'rib.curves', hint: 'rib.curvesHint', kinds: ['sketchCurve'] },
  (spec) => spec.profile,
  (spec, profile) => ({ ...spec, profile }),
);

/** The field of the solids the ribs are added to and that close them off, each picked by one of its faces. */
const BODIES = nameListField<RibSpec>(
  { id: 'bodies', label: 'rib.bodies', hint: 'rib.bodiesHint', kinds: ['face'] },
  (spec) => spec.scope,
  (spec, scope) => ({ ...spec, scope }),
  (hit, _, state) => pickedSolid(hit, state),
);

/** The texts of the wall of a rib, whose front lies along the normal of its sketch; both sides first. */
const WALL_TEXTS: WallTexts = {
  side: 'rib.side',
  sides: [
    { value: 'symmetric', label: 'rib.side.symmetric' },
    { value: 'front', label: 'rib.side.front' },
    { value: 'back', label: 'rib.side.back' },
    { value: 'twoSides', label: 'rib.side.twoSides' },
  ],
  thickness: 'rib.thickness',
  secondThickness: 'rib.secondThickness',
};

/** Whether the feature has a curve to grow from and a solid to grow up to. */
function complete(spec: RibSpec): boolean {
  return spec.profile.length > 0 && spec.scope.length > 0;
}

/**
 * The curves a new rib grows from: the selected curves of sketches in the order selected, or, where none is selected
 * and the selected feature is a sketch in a plane, every curve of that sketch (see `sketchCurves`).
 *
 * # Cost
 * O(objects of the view) to look the selection up.
 */
function selectedCurves(state: AppState): readonly NameId[] {
  const view = inputView(state);
  const objects = viewObjects(view);
  const curves = state.selection.filter((name) => objects.get(name)?.kind === 'sketchCurve');
  const feature = selectedFeature(state)?.feature;
  return curves.length === 0 && feature?.spec.type === 'sketch' ? sketchCurves(view, feature.name) : curves;
}

/**
 * The parameters of a new rib: the curves of the selection (see `selectedCurves`), on every solid of the part,
 * `DEFAULT_THICKNESS` on both sides of the plane of the sketch, growing to the front of the chains.
 *
 * # Preconditions
 * None.
 */
export function newRib(state: AppState): RibSpec {
  return {
    type: 'rib',
    profile: selectedCurves(state),
    wall: { type: 'symmetric', thickness: DEFAULT_THICKNESS },
    flip: false,
    scope: solidNames(state),
  };
}

function RibPage({ spec, failure, change }: FeaturePageProps<'rib'>) {
  return (
    <Section title="rib.section" icon="rib">
      <SelectionBox field={CURVES} spec={spec} change={change} />
      <SelectionBox field={BODIES} spec={spec} change={change} />
      <WallRows wall={spec.wall} setWall={(wall) => change({ ...spec, wall })} failure={failure} texts={WALL_TEXTS} />
      <CheckField label="rib.flip" checked={spec.flip} change={(flip) => change({ ...spec, flip })} />
    </Section>
  );
}

/** The rib feature in the registry. */
export const RIB_FEATURE: FeatureModule<'rib'> = {
  kind: 'rib',
  icon: 'rib',
  label: 'token.Rib',
  numbers: (spec) => wallNumbers(spec.wall),
  fields: () => [CURVES, BODIES],
  previewable: complete,
  previewModes: true,
  kernelDecides: false,
  focus: null,
  complete,
  Page: RibPage,
  measures: null,
  markers: null,
  manipulator: null,
  commands: [
    command({
      id: 'rib',
      icon: 'rib',
      label: 'token.Rib',
      tip: 'tip.rib',
      enabled: (context) => inModel(context) && hasSolid(context.state),
      run: ({ app, ui, state }) => openPage(app, ui, RIB_FEATURE, newRib(state), null),
    }),
  ],
  defaultPreview: ghostPreview,
  toolbar: ['rib'],
  group: 'shapes',
  tabs: ON_FEATURES_TAB,
  treeMenu: [],
  placement: null,
  open: null,
};
