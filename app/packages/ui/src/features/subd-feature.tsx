// The Subd feature: the bodies of the surface of a control cage, a solid where the cage closes and a sheet where it has
// a boundary. The cage is edited in a mode of its own, not on this page; the page holds the option of the feature, whether
// the faces of the bodies may reach across the edges of the cage.
import { ChoiceField, type ChoiceOption, Section } from './fields';
import { type FeatureModule, type FeaturePageProps, fullPreview, type SpecOf } from './feature-module';

type SubdSpec = SpecOf<'subd'>;

/** Which faces the bodies of the feature have: see `FeatureSpec.Subd` of the protocol. */
type Faces = SubdSpec['faces'];

const FACES: readonly ChoiceOption<Faces>[] = [
  { value: 'merged', label: 'subd.faces.merged' },
  { value: 'perCageFace', label: 'subd.faces.perCageFace' },
];

function SubdPage({ spec, change }: FeaturePageProps<'subd'>) {
  return (
    <Section title="subd.section" icon="subd">
      <ChoiceField
        label="subd.faces"
        value={spec.faces}
        options={FACES}
        change={(faces) => change({ ...spec, faces })}
      />
    </Section>
  );
}

/**
 * The Subd feature in the registry. It has no command yet: a Subd feature is created by the tools of the mode of the
 * cage, and a part that holds one opens, shows and regenerates it, and takes its option on this page.
 */
export const SUBD_FEATURE: FeatureModule<'subd'> = {
  kind: 'subd',
  icon: 'subd',
  label: 'token.Subd',
  fields: () => [],
  previewable: () => true,
  previewModes: true,
  kernelDecides: false,
  focus: null,
  complete: () => true,
  Page: SubdPage,
  measures: null,
  markers: null,
  commands: [],
  defaultPreview: fullPreview,
  toolbar: [],
  tabs: [],
  treeMenu: [],
  placement: null,
  open: null,
};
