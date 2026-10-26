// The sketch feature: where a sketch lies (a base plane or a planar face) and from which side it looks at its plane.
// Its content is edited in the sketcher, not on this page.
import type { AppState } from '@purrametric/store';

import { CheckField, SelectionBox, Section } from './fields';
import type { FeatureModule, FeaturePageProps, SelectionField, SpecOf } from './feature-module';

type SketchSpec = SpecOf<'sketch'>;

/** The plane a new sketch lies on when nothing is selected: Top, the ground plane of most parts. */
export const DEFAULT_SKETCH_PLANE = 'Top';

/** The field of the placement: one base plane or one face. */
const PLACEMENT: SelectionField<'sketch'> = {
  id: 'placement',
  label: 'sketch.placement',
  hint: 'sketch.placementHint',
  kinds: ['basePlane', 'face'],
  items(spec) {
    const { placement } = spec;
    return placement.type === 'base'
      ? [{ kind: 'basePlane', plane: placement.plane }]
      : [{ kind: 'name', name: placement.face }];
  },
  pick(spec, hit) {
    if (hit.kind === 'basePlane') {
      return { ...spec, placement: { type: 'base', plane: hit.plane } };
    }
    return hit.kind === 'face' ? { ...spec, placement: { type: 'onFace', face: hit.name } } : null;
  },
  // The placement cannot be empty: removing it falls back to the default plane.
  remove: (spec) => ({ ...spec, placement: { type: 'base', plane: DEFAULT_SKETCH_PLANE } }),
};

/**
 * The parameters of a new sketch: on the selected face if exactly one face is selected, else on the default plane.
 * Whether the face is planar is the kernel's decision; it reports `NotPlanarFace` otherwise.
 *
 * # Preconditions
 * None.
 */
export function newSketch(state: AppState): SketchSpec {
  const [face] = state.selection;
  if (state.selection.length === 1 && face !== undefined && state.views.Main.faces.has(face)) {
    return { type: 'sketch', placement: { type: 'onFace', face }, flip: false };
  }
  return { type: 'sketch', placement: { type: 'base', plane: DEFAULT_SKETCH_PLANE }, flip: false };
}

function SketchPage({ spec, change }: FeaturePageProps<'sketch'>) {
  return (
    <Section title="sketch.placementSection" icon="plane">
      <SelectionBox field={PLACEMENT} spec={spec} change={change} />
      <CheckField label="sketch.flip" checked={spec.flip} change={(flip) => change({ ...spec, flip })} />
    </Section>
  );
}

/** The sketch feature in the registry. */
export const SKETCH_FEATURE: FeatureModule<'sketch'> = {
  kind: 'sketch',
  icon: 'sketch',
  label: 'feature.sketch',
  fields: () => [PLACEMENT],
  // A sketch's geometry comes from its content, which the page does not change; there is nothing to preview.
  previewable: () => false,
  complete: () => true,
  Page: SketchPage,
};
