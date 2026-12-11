// The mirror feature: the mirror images of features or bodies in a plane (a base plane, a planar face or a construction
// plane). Images of bodies are bodies of their own, or the tools of an operation, e.g. added to their originals (merge
// solids); images of features are the features regenerated again in the mirror image. Bodies are picked by one of their faces, features by their rows in the tree.
import type { AppState } from '@purrametric/store';

import { command, hasBody, inModel } from '../commands/command';
import { Section, SelectionBox } from './fields';
import {
  type FeatureModule,
  type FeaturePageProps,
  ghostPreview,
  noNumbers,
  ON_BOTH_TABS,
  openPage,
  type SpecOf,
} from './feature-module';
import { planeChoiceField, startingChoice } from './plane-choice';
import { allSeedFields, SeedRows, seedComplete, seedFields, startingSeed } from './seed';
import { type ResultKind, tabResultKind } from './tool-body';

type MirrorSpec = SpecOf<'mirror'>;

/** The field of the mirror plane: one base plane, planar face or construction plane. */
const PLANE = planeChoiceField<MirrorSpec>(
  { id: 'plane', label: 'mirror.plane' },
  (spec) => spec.plane,
  (spec, plane) => ({ ...spec, plane }),
);

/** The fields of what to mirror: features or bodies. */
const SEED = seedFields<MirrorSpec>(
  (spec) => spec.seed,
  (spec, seed) => ({ ...spec, seed }),
);

/** Whether the mirror has something to mirror; its plane it always has. */
export function complete(spec: MirrorSpec): boolean {
  return seedComplete(spec.seed);
}

/**
 * The parameters of a new mirror: in the one selected face or construction plane, else in the default plane; of the
 * selected features, else of the bodies of the selected faces, or of the one body of the part if nothing of a body is
 * selected (`startingSeed`). So a selected planar face mirrors its body in that face. Where new features build solids
 * (`kind`), the images of bodies are added to their originals (merge solids), as a body mirrored in one of its own
 * faces is meant in most cases; where they build sheets, the images stay bodies of their own, since a sheet often
 * lies apart from the plane, and Add, which knits sheets along the edges they share, is chosen by the user.
 *
 * # Preconditions
 * None.
 */
export function newMirror(state: AppState, kind: ResultKind): MirrorSpec {
  const seed = startingSeed(state);
  return {
    type: 'mirror',
    plane: startingChoice(state, null),
    seed:
      seed.type === 'bodies' && kind === 'solid' ? { ...seed, operation: { type: 'add', scope: seed.bodies } } : seed,
    propagate: false,
  };
}

function MirrorPage({ spec, change }: FeaturePageProps<'mirror'>) {
  return (
    <Section title="mirror.section" icon="mirror">
      <SelectionBox field={PLANE} spec={spec} change={change} />
      <SeedRows
        fields={SEED}
        spec={spec}
        seed={spec.seed}
        change={change}
        setSeed={(seed) => change({ ...spec, seed })}
        propagate={spec.propagate}
        setPropagate={(propagate) => change({ ...spec, propagate })}
      />
    </Section>
  );
}

/** The mirror feature in the registry. */
export const MIRROR_FEATURE: FeatureModule<'mirror'> = {
  kind: 'mirror',
  icon: 'mirror',
  label: 'token.Mirror',
  numbers: noNumbers,
  fields: () => [PLANE, ...allSeedFields(SEED)],
  previewable: complete,
  previewModes: true,
  kernelDecides: false,
  focus: null,
  complete,
  Page: MirrorPage,
  measures: null,
  markers: null,
  manipulator: null,
  commands: [
    command({
      id: 'mirror',
      icon: 'mirror',
      label: 'token.Mirror',
      tip: 'tip.mirror',
      enabled: (context) => inModel(context) && hasBody(context.state),
      run: ({ app, ui, state, uiState }) =>
        openPage(app, ui, MIRROR_FEATURE, newMirror(state, tabResultKind(uiState)), null),
    }),
  ],
  defaultPreview: ghostPreview,
  toolbar: ['mirror'],
  group: 'copies',
  tabs: ON_BOTH_TABS,
  treeMenu: [],
  placement: null,
  open: null,
};
