// The Project Curve feature: curves of sketches or construction curves projected along the normal of a plane onto
// Faces, a construction curve on the Faces. Its page (the source, the plane and the sense of the direction, the Faces,
// and what the kernel reports of the curve) and its command; hiding and showing it are the commands of every curve
// feature.
import type { CurvePreviewView, NameId, ProjectionSense, Revived } from '@purrametric/protocol';
import { type AppState, shownAnswer } from '@purrametric/store';

import { command, inModel } from '../commands/command';
import { useAppState, useTranslate, useUi } from '../context';
import { formatNumber } from '../i18n/i18n';
import { CheckField, ChoiceField, type ChoiceOption, DirectionToggle, Section, SelectionBox, ValueRow } from './fields';
import {
  type FeatureModule,
  type FeaturePageProps,
  ghostPreview,
  nameListField,
  noNumbers,
  ON_BOTH_TABS,
  openPage,
  type PickedObject,
  type SelectionField,
  type SpecOf,
} from './feature-module';
import { optionalPlaneChoiceField } from './plane-choice';

type ProjectCurveSpec = SpecOf<'projectCurve'>;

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
  return { type: 'projectCurve', source, along: null, faces: NO_FACES, sense: 'both' };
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

/**
 * What the kernel reported of the curve with the preview shown (or the one still in view while the next is pending);
 * none without a page, a preview or a curve feature.
 *
 * # Preconditions
 * None.
 */
export function curveReportOf(state: Pick<AppState, 'mode'>): Revived<CurvePreviewView> | null {
  const { mode } = state;
  const answer = mode.kind === 'editFeature' ? shownAnswer(mode.draft.preview) : null;
  return answer?.status === 'shown' ? answer.curve : null;
}

/** The rows of what the kernel reports of the curve: its pieces, corners and length, and whether it closes. */
function CurveReportRows() {
  const t = useTranslate();
  const locale = useUi((state) => state.locale);
  const report = useAppState(curveReportOf);
  if (report === null || report.pieces === 0) {
    return null;
  }
  return (
    <Section title="curve.resultSection" icon="projectCurve">
      <ValueRow label="curve.pieces" value={formatNumber(locale, report.pieces)} />
      <ValueRow label="curve.corners" value={formatNumber(locale, report.corners)} />
      {report.length !== null && (
        <ValueRow label="curve.length" value={t('curve.lengthValue', { n0: formatNumber(locale, report.length) })} />
      )}
      <ValueRow label="curve.closed" value={t(report.closed ? 'curve.closedYes' : 'curve.closedNo')} />
    </Section>
  );
}

function ProjectCurvePage({ spec, change }: FeaturePageProps<'projectCurve'>) {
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
      <CurveReportRows />
    </>
  );
}

/** The Project Curve feature in the registry. */
export const PROJECT_CURVE_FEATURE: FeatureModule<'projectCurve'> = {
  kind: 'projectCurve',
  icon: 'projectCurve',
  label: 'token.ProjectCurve',
  numbers: noNumbers,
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
