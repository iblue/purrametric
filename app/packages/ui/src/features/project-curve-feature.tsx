// The Project Curve feature: curves of sketches or construction curves projected along the normal of a plane onto
// Faces, a construction curve on the Faces, exact or rebuilt as B-splines of a degree within a tolerance. Its page
// (the source, the plane and the sense of the direction, the Faces, the rebuild, and what the kernel reports of the
// curve), its numbers (the degree and the tolerance of the rebuild) and its command; hiding and showing it are the
// commands of every curve feature.
import type { FeatureParameter, NameId, ProjectionRebuild, ProjectionSense, Revived } from '@purrametric/protocol';

import { command, inModel } from '../commands/command';
import { useTranslate } from '../context';
import { MAX_SPLINE_DEGREE } from '../modes/sketch/tools';
import { CurveReportRows } from './curve-report';
import {
  CheckField,
  ChoiceField,
  type ChoiceOption,
  DirectionToggle,
  MeasureField,
  Section,
  SelectionBox,
  ValueRow,
  WholeNumberField,
} from './fields';
import {
  type FeatureModule,
  type FeaturePageProps,
  ghostPreview,
  nameListField,
  ON_BOTH_TABS,
  openPage,
  type PickedObject,
  type SelectionField,
  type SpecOf,
} from './feature-module';
import { optionalPlaneChoiceField } from './plane-choice';

type ProjectCurveSpec = SpecOf<'projectCurve'>;

/** The lowest degree of a rebuilt curve, as the kernel takes it: 2, a quadratic, the lowest degree that bends. */
export const MIN_REBUILD_DEGREE = 2;

/** The degree of a projection when the page turns its rebuild on: 3, that of the earlier application. */
export const DEFAULT_PROJECTION_DEGREE = 3;

/**
 * The tolerance of a projection when the page turns its rebuild on, in millimetres: 0.001, that of the earlier
 * application, ten times the linear resolution of the kernel.
 */
export const DEFAULT_PROJECTION_TOLERANCE = 0.001;

/** The rebuild a projection gets when the page turns it on. */
const NEW_REBUILD: ProjectionRebuild = { degree: DEFAULT_PROJECTION_DEGREE, tolerance: DEFAULT_PROJECTION_TOLERANCE };

/** The codes of the errors of the degree and of the tolerance of a rebuild. */
export const DEGREE_FAILURE = 'Curve.DegreeOutOfRange';
export const TOLERANCE_FAILURE = 'Curve.ToleranceBelowResolution';

/** The senses of a projection, as the page offers them. */
const SENSES: readonly ChoiceOption<ProjectionSense>[] = [
  { value: 'both', label: 'projectCurve.sense.both' },
  { value: 'along', label: 'projectCurve.sense.along' },
  { value: 'against', label: 'projectCurve.sense.against' },
];

/** The field of the curves to project: curves of sketches and construction curves, which a pick toggles. */
const SOURCE: SelectionField<'projectCurve'> = nameListField(
  { id: 'source', label: 'projectCurve.source', hint: 'projectCurve.sourceHint', kinds: ['sketchCurve', 'curve'] },
  (spec) => spec.source,
  (spec, source) => ({ ...spec, source }),
);

/**
 * The field of the plane whose normal is the direction: a base plane, a planar Face or a construction plane; empty for
 * the plane of the source.
 */
const ALONG: SelectionField<'projectCurve'> = optionalPlaneChoiceField(
  { id: 'along', label: 'projectCurve.along', hint: 'projectCurve.alongHint' },
  (spec) => spec.along,
  (spec, along) => ({ ...spec, along }),
);

/** No Faces: one array, so that a new projection and the toggle of the page share it. */
const NO_FACES: readonly NameId[] = [];

/** The field of the Faces projected onto, which a pick toggles; only while the projection does not take every Face. */
const FACES: SelectionField<'projectCurve'> = nameListField(
  { id: 'faces', label: 'projectCurve.faces', hint: 'projectCurve.facesHint', kinds: ['face'] },
  (spec) => spec.faces ?? NO_FACES,
  (spec, faces) => ({ ...spec, faces }),
);

/**
 * Whether the parameters can make a projection as far as the page sees: a curve to project, and every Face or at least
 * one chosen. Whether the curves join, which plane they lie in and what they meet is the kernel's decision.
 *
 * # Preconditions
 * None.
 */
export function projectCurveComplete({ source, faces }: ProjectCurveSpec): boolean {
  return source.length > 0 && (faces === null || faces.length > 0);
}

/**
 * The parameters of a new projection: of `on` if it is a curve of a sketch or a construction curve (e.g. the curve a
 * context menu was opened on), else awaiting its curves; along the normal of the plane of its source, both ways, onto
 * Faces still to be picked.
 *
 * # Preconditions
 * None.
 */
export function newProjectCurve(on: PickedObject | null = null): ProjectCurveSpec {
  const source = on !== null && (on.kind === 'sketchCurve' || on.kind === 'curve') ? [on.name] : [];
  return { type: 'projectCurve', source, along: null, faces: NO_FACES, sense: 'both', rebuild: null };
}

/**
 * The numbers of a projection: the degree and the tolerance of its rebuild, none for an exact curve.
 *
 * # Preconditions
 * None.
 */
export function projectCurveNumbers(spec: ProjectCurveSpec): readonly Revived<FeatureParameter>[] {
  return spec.rebuild === null ? [] : [{ type: 'degree' }, { type: 'tolerance' }];
}

/**
 * The parameters with the sense reversed: along the normal against it and back; both ways stay both ways.
 *
 * # Preconditions
 * None.
 */
export function flippedSense(spec: ProjectCurveSpec): ProjectCurveSpec {
  switch (spec.sense) {
    case 'both':
      return spec;
    case 'along':
      return { ...spec, sense: 'against' };
    case 'against':
      return { ...spec, sense: 'along' };
  }
}

/** Properties of the section of the rebuild. */
interface RebuildRowsProps {
  readonly spec: ProjectCurveSpec;
  readonly failure: string | null;
  readonly change: (spec: ProjectCurveSpec) => void;
}

/** The section of the rebuild: whether the curve is rebuilt, and its degree and tolerance while it is. */
function RebuildRows({ spec, failure, change }: RebuildRowsProps) {
  const { rebuild } = spec;
  const changeRebuild = (next: ProjectionRebuild | null) => change({ ...spec, rebuild: next });
  return (
    <Section title="projectCurve.rebuildSection" icon="projectCurve">
      <CheckField
        label="projectCurve.rebuild"
        checked={rebuild !== null}
        change={(on) => changeRebuild(on ? NEW_REBUILD : null)}
      />
      {rebuild !== null && (
        <>
          <WholeNumberField
            label="curve.degree"
            number={{ type: 'degree' }}
            value={rebuild.degree}
            min={MIN_REBUILD_DEGREE}
            max={MAX_SPLINE_DEGREE}
            change={(degree) => changeRebuild({ ...rebuild, degree })}
            invalid={failure === DEGREE_FAILURE}
          />
          <MeasureField
            label="curve.tolerance"
            number={{ type: 'tolerance' }}
            unit="length"
            value={rebuild.tolerance}
            change={(tolerance) => changeRebuild({ ...rebuild, tolerance })}
            invalid={failure === TOLERANCE_FAILURE}
          />
        </>
      )}
    </Section>
  );
}

function ProjectCurvePage({ spec, failure, change }: FeaturePageProps<'projectCurve'>) {
  const t = useTranslate();
  const every = spec.faces === null;
  return (
    <>
      <Section title="projectCurve.sourceSection" icon="projectCurve">
        <SelectionBox field={SOURCE} spec={spec} change={change} />
      </Section>
      <Section title="projectCurve.directionSection" icon="projectCurve">
        <SelectionBox field={ALONG} spec={spec} change={change} />
        {spec.along === null && <ValueRow label="projectCurve.along" value={t('projectCurve.alongDefault')} />}
        <ChoiceField
          label="projectCurve.sense"
          value={spec.sense}
          options={SENSES}
          change={(sense) => change({ ...spec, sense })}
          leading={
            spec.sense === 'both' ? undefined : (
              <DirectionToggle pressed={spec.sense === 'against'} change={() => change(flippedSense(spec))} />
            )
          }
        />
      </Section>
      <Section title="projectCurve.facesSection" icon="projectCurve">
        <CheckField
          label="projectCurve.allFaces"
          checked={every}
          change={(all) => change({ ...spec, faces: all ? null : NO_FACES })}
        />
        {!every && <SelectionBox field={FACES} spec={spec} change={change} />}
      </Section>
      <RebuildRows spec={spec} failure={failure} change={change} />
      <CurveReportRows icon="projectCurve" deviation="curve.deviation" />
    </>
  );
}

/** The Project Curve feature in the registry. */
export const PROJECT_CURVE_FEATURE: FeatureModule<'projectCurve'> = {
  kind: 'projectCurve',
  icon: 'projectCurve',
  label: 'token.ProjectCurve',
  numbers: projectCurveNumbers,
  fields: (spec) => (spec.faces === null ? [SOURCE, ALONG] : [SOURCE, ALONG, FACES]),
  previewable: projectCurveComplete,
  // A projection has a curve to show once its source and Faces are picked.
  previewModes: true,
  kernelDecides: false,
  focus: null,
  complete: projectCurveComplete,
  Page: ProjectCurvePage,
  measures: null,
  markers: null,
  manipulator: null,
  commands: [
    command({
      id: 'projectCurve',
      icon: 'projectCurve',
      label: 'token.ProjectCurve',
      tip: 'tip.projectCurve',
      enabled: inModel,
      run: ({ app, ui, uiState }) =>
        openPage(app, ui, PROJECT_CURVE_FEATURE, newProjectCurve(uiState.menu?.target ?? null), null),
    }),
  ],
  defaultPreview: ghostPreview,
  toolbar: ['projectCurve'],
  group: 'reference',
  tabs: ON_BOTH_TABS,
  // The commands that hide and show every curve feature are the helix's.
  treeMenu: ['hideCurve', 'showCurve'],
  placement: null,
  open: null,
};
