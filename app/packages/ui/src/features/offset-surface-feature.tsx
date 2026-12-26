// The offset surface feature: faces moved by a distance along their normals, as a new surface body with their
// topology. Where the offsets of the faces meet and whether they still do, the kernel decides.
import type { FeatureParameter, Revived } from '@purrametric/protocol';
import { type AppState, inputView, viewObjects } from '@purrametric/store';

import { command, hasBody, inModel } from '../commands/command';
import { DirectionToggle, MeasureField, Section, SelectionBox } from './fields';
import {
  type FeatureModule,
  type FeaturePageProps,
  ghostPreview,
  nameListField,
  ON_SURFACES_TAB,
  openPage,
  type SpecOf,
} from './feature-module';

type OffsetSpec = SpecOf<'offsetSurface'>;

/** The distance of a new offset in millimetres: a gap that shows on a part of usual size. */
export const DEFAULT_OFFSET_DISTANCE = 5;

/** The code of the error of a distance below zero; at zero the offset is a copy of the faces. */
const DISTANCE_FAILURE = 'Parameter.DistanceNegative';

/** The field of the faces to offset; a pick toggles one. */
const FACES = nameListField<OffsetSpec>(
  { id: 'faces', label: 'offsetSurface.faces', hint: 'offsetSurface.facesHint', kinds: ['face'] },
  (spec) => spec.faces,
  (spec, faces) => ({ ...spec, faces }),
);

/** Whether the feature has a face to offset. */
function complete(spec: OffsetSpec): boolean {
  return spec.faces.length > 0;
}

/**
 * The parameters of a new offset surface feature: the selected faces, offset by `DEFAULT_OFFSET_DISTANCE` to the side
 * they face.
 *
 * # Preconditions
 * None.
 */
export function newOffsetSurface(state: AppState): OffsetSpec {
  const objects = viewObjects(inputView(state));
  return {
    type: 'offsetSurface',
    faces: state.selection.filter((name) => objects.get(name)?.kind === 'face'),
    distance: DEFAULT_OFFSET_DISTANCE,
    flip: false,
  };
}

function OffsetSurfacePage({ spec, failure, change }: FeaturePageProps<'offsetSurface'>) {
  return (
    <Section title="offsetSurface.section" icon="offsetSurface">
      <SelectionBox field={FACES} spec={spec} change={change} />
      <MeasureField
        label="offsetSurface.distance"
        number={{ type: 'distance' }}
        unit="length"
        range="nonNegative"
        value={spec.distance}
        change={(distance) => change({ ...spec, distance })}
        invalid={failure === DISTANCE_FAILURE}
      />
      <DirectionToggle pressed={spec.flip} change={(flip) => change({ ...spec, flip })} />
    </Section>
  );
}

/** The numbers of an offset sheet: its distance. */
const DISTANCE_NUMBERS: readonly Revived<FeatureParameter>[] = [{ type: 'distance' }];

/** The offset surface feature in the registry. */
export const OFFSET_SURFACE_FEATURE: FeatureModule<'offsetSurface'> = {
  kind: 'offsetSurface',
  icon: 'offsetSurface',
  label: 'token.OffsetSurface',
  numbers: () => DISTANCE_NUMBERS,
  fields: () => [FACES],
  previewable: complete,
  previewModes: true,
  kernelDecides: false,
  focus: null,
  complete,
  Page: OffsetSurfacePage,
  measures: null,
  markers: null,
  manipulator: null,
  commands: [
    command({
      id: 'offsetSurface',
      icon: 'offsetSurface',
      label: 'token.OffsetSurface',
      tip: 'tip.offsetSurface',
      enabled: (context) => inModel(context) && hasBody(context.state),
      run: ({ app, ui, state }) => openPage(app, ui, OFFSET_SURFACE_FEATURE, newOffsetSurface(state), null),
    }),
  ],
  defaultPreview: ghostPreview,
  toolbar: ['offsetSurface'],
  group: 'modify',
  tabs: ON_SURFACES_TAB,
  treeMenu: [],
  placement: null,
  open: null,
};
