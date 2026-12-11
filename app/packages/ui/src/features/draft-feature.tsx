// The draft feature: faces of solids tilted to a draft angle against a pull direction, about where they cross a neutral
// plane, so that the part can leave a mould along the pull. The pull is the normal of the neutral plane, away from the
// material for a planar face, and reversed on request. The faces around them follow, and every face keeps its name;
// which faces can be drafted and where they meet again, the kernel decides.
import type { FeatureParameter, Revived } from '@purrametric/protocol';
import type { AppState } from '@purrametric/store';

import { command, hasBody, inModel } from '../commands/command';
import { DEFAULT_DRAFT_ANGLE } from './extrude-feature';
import { CheckField, DirectionToggle, MeasureField, Section, SelectionBox } from './fields';
import {
  type FeatureModule,
  type FeaturePageProps,
  ghostPreview,
  nameListField,
  ON_FEATURES_TAB,
  openPage,
  pickedSolid,
  selectedSolidFaces,
  type SpecOf,
} from './feature-module';
import { DEFAULT_PLANE_CHOICE, planeChoiceField } from './plane-choice';

type DraftSpec = SpecOf<'draft'>;

/** The code of the error of a draft angle outside (0°, 90°). */
const ANGLE_FAILURE = 'Parameter.DraftAngleOutOfRange';

/** The field of the neutral plane: one base plane, planar face or construction plane. */
const NEUTRAL = planeChoiceField<DraftSpec>(
  { id: 'neutral', label: 'draft.neutral', hint: 'draft.neutralHint' },
  (spec) => spec.neutral,
  (spec, neutral) => ({ ...spec, neutral }),
);

/** The field of the faces to draft, of solids only; a pick toggles one. */
const FACES = nameListField<DraftSpec>(
  { id: 'faces', label: 'draft.faces', hint: 'draft.facesHint', kinds: ['face'] },
  (spec) => spec.faces,
  (spec, faces) => ({ ...spec, faces }),
  (hit, _, state) => (hit.kind === 'face' && pickedSolid(hit, state) !== null ? hit.name : null),
);

/** Whether the feature has a face to draft; its neutral plane it always has. */
function complete(spec: DraftSpec): boolean {
  return spec.faces.length > 0;
}

/**
 * The parameters of a new draft: the selected faces of solids, drafted by `DEFAULT_DRAFT_ANGLE` about the default plane,
 * with the pull along its normal and without propagation. The neutral plane is chosen on the page, since a selected face
 * is one to draft.
 *
 * # Preconditions
 * None.
 */
export function newDraft(state: AppState): DraftSpec {
  const faces = selectedSolidFaces(state);
  return {
    type: 'draft',
    neutral: DEFAULT_PLANE_CHOICE,
    faces,
    angle: DEFAULT_DRAFT_ANGLE,
    flip: false,
    propagate: false,
  };
}

function DraftPage({ spec, failure, change }: FeaturePageProps<'draft'>) {
  return (
    <Section title="draft.section" icon="draft">
      <SelectionBox field={NEUTRAL} spec={spec} change={change} />
      <SelectionBox field={FACES} spec={spec} change={change} />
      <MeasureField
        label="draft.angle"
        number={DRAFT}
        unit="angle"
        range="acute"
        value={spec.angle}
        change={(angle) => change({ ...spec, angle })}
        invalid={failure === ANGLE_FAILURE}
        leading={
          <DirectionToggle label="draft.reversePull" pressed={spec.flip} change={(flip) => change({ ...spec, flip })} />
        }
      />
      <CheckField
        label="draft.propagate"
        checked={spec.propagate}
        change={(propagate) => change({ ...spec, propagate })}
      />
    </Section>
  );
}

/** The number of the draft angle. */
const DRAFT: Revived<FeatureParameter> = { type: 'draft' };

/** The numbers of a draft: its angle. */
const ANGLE_NUMBERS: readonly Revived<FeatureParameter>[] = [DRAFT];

/** The draft feature in the registry. */
export const DRAFT_FEATURE: FeatureModule<'draft'> = {
  kind: 'draft',
  icon: 'draft',
  label: 'token.Draft',
  numbers: () => ANGLE_NUMBERS,
  fields: () => [NEUTRAL, FACES],
  previewable: complete,
  previewModes: true,
  kernelDecides: false,
  focus: null,
  complete,
  Page: DraftPage,
  measures: null,
  markers: null,
  manipulator: null,
  commands: [
    command({
      id: 'draft',
      icon: 'draft',
      label: 'token.Draft',
      tip: 'tip.draft',
      enabled: (context) => inModel(context) && hasBody(context.state),
      run: ({ app, ui, state }) => openPage(app, ui, DRAFT_FEATURE, newDraft(state), null),
    }),
  ],
  defaultPreview: ghostPreview,
  toolbar: ['draft'],
  group: 'modify',
  tabs: ON_FEATURES_TAB,
  treeMenu: [],
  placement: null,
  open: null,
};
