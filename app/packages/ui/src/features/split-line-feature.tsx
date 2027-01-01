// The split line feature: faces split along curves that lie on them. Either the curves of a sketch, which split the faces
// of a Surface Sketch (or of a copy on Faces), or the flat faces in the plane of a sketch, the sketch picked in the tree,
// or by one of its curves or regions in the 3D view; or one face split along a line of its surface, on which one of its
// parameters is constant, at a place moved by a slider.
import type { NameId, Revived, FeatureParameter, SurfaceParameter } from '@purrametric/protocol';
import { type AppState, inputView, liesInSpace } from '@purrametric/store';

import { command, inModel } from '../commands/command';
import { useTranslate, useUi } from '../context';
import { formatNumber } from '../i18n/i18n';
import { PERCENT_PER_SHARE } from './expression';
import { ChoiceField, type ChoiceOption, MeasureField, Section, SelectionBox, SliderField } from './fields';
import {
  type FeatureModule,
  type FeaturePageProps,
  fullPreview,
  ON_BOTH_TABS,
  openPage,
  optionalNameField,
  type PickedObject,
  selectedFaces,
  type SpecOf,
} from './feature-module';
import { pickedSketch, selectedOf, showsSketch } from './hiding';

type SplitLineSpec = SpecOf<'splitLine'>;
type SurfaceLineSpec = NonNullable<SplitLineSpec['line']>;

/** What a split line splits along: the curves of a sketch, or a line of the surface of a face. */
type SplitAlong = 'sketch' | 'line';

/** The share a new line lies at: the middle of the face. */
export const DEFAULT_LINE_SHARE = 0.5;

/** The step of the slider of the place: a hundredth of the range of the face; a finer place is typed into the field. */
const LINE_SHARE_STEP = 0.01;

const ALONG_OPTIONS: readonly ChoiceOption<SplitAlong>[] = [
  { value: 'sketch', label: 'splitLine.along.sketch' },
  { value: 'line', label: 'splitLine.along.line' },
];

const HELD_OPTIONS: readonly ChoiceOption<SurfaceParameter>[] = [
  { value: 'u', label: 'splitLine.held.u' },
  { value: 'v', label: 'splitLine.held.v' },
];

/**
 * The sketch a pick stands for (see `pickedSketch`) if faces can lie along it: a sketch on Faces or in a plane; none for
 * a sketch in space (see `liesInSpace`) and for anything else.
 *
 * # Cost
 * O(features · Transform Sketches), and O(curves or regions of the view's sketches) for a pick in the view.
 */
export function pickedSplitSketch(hit: PickedObject, state: AppState): NameId | null {
  const sketch = pickedSketch(hit, state);
  return sketch !== null && !liesInSpace(state.part?.features ?? [], sketch) ? sketch : null;
}

/** The field of the sketch: one sketch on Faces or in a plane, picked in the tree or by one of its curves or regions. */
const SKETCH = optionalNameField<SplitLineSpec>(
  { id: 'sketch', label: 'splitLine.sketch', hint: 'splitLine.sketchHint', kinds: ['sketchCurve', 'region'] },
  (spec) => spec.sketch,
  (spec, sketch) => ({ ...spec, sketch }),
  (hit, _, state) => pickedSplitSketch(hit, state),
);

/** The field of the face a line of its surface splits: one face of a solid or a sheet. */
const FACE = optionalNameField<SplitLineSpec>(
  { id: 'face', label: 'splitLine.face', hint: 'splitLine.faceHint', kinds: ['face'] },
  (spec) => spec.line?.face ?? null,
  (spec, face) => (spec.line === undefined ? spec : { ...spec, line: { ...spec.line, face } }),
);

/** The number of a split line along a surface: the place of the line. */
const PLACE: Revived<FeatureParameter> = { type: 'share' };

/** Whether the feature has its sketch, or the face of its line. */
export function complete({ sketch, line }: SplitLineSpec): boolean {
  return line === undefined ? sketch !== null : line.face !== null;
}

/** The parameters of a split line along the sketch `sketch`, none until picked. */
function alongSketch(sketch: NameId | null): SplitLineSpec {
  return { type: 'splitLine', sketch };
}

/** The parameters of a split line in the middle of `face`, none until picked, along the line of constant u. */
function alongLine(face: NameId | null): SplitLineSpec {
  return { type: 'splitLine', sketch: null, line: { face, held: 'u', share: DEFAULT_LINE_SHARE } };
}

/**
 * The parameters of a new split line: along the selected sketch on Faces or in a plane; else a line across the first
 * selected face; else awaiting its sketch where the part has one to split along, and its face where it has none.
 *
 * # Preconditions
 * None.
 *
 * # Cost
 * That of `hasSplitSketch`, and O(selection).
 */
export function newSplitLine(state: AppState): SplitLineSpec {
  const selected = selectedOf(state, showsSketch);
  const sketch = selected === null ? null : pickedSplitSketch({ kind: 'feature', name: selected.name }, state);
  const face = selectedFaces(state)[0] ?? null;
  return sketch === null && (face !== null || !hasSplitSketch(state)) ? alongLine(face) : alongSketch(sketch);
}

/**
 * Whether the part has a sketch to split along, on Faces or in a plane.
 *
 * # Cost
 * O(features · Transform Sketches).
 */
export function hasSplitSketch(state: AppState): boolean {
  const features = state.part?.features ?? [];
  return features.some(({ name, spec }) => showsSketch(spec) && !liesInSpace(features, name));
}

/** Whether the model has a face to split along a line of its surface. */
export function hasFace(state: AppState): boolean {
  return inputView(state).faces.size > 0;
}

/** The direction and the place of a line of the surface: the place as a slider over the face and as a number. */
function LineFields({
  line,
  change,
}: {
  readonly line: SurfaceLineSpec;
  readonly change: (line: SurfaceLineSpec) => void;
}) {
  const t = useTranslate();
  const locale = useUi((state) => state.locale);
  const { share } = line;
  const move = (moved: number) => change({ ...line, share: moved });
  return (
    <>
      <ChoiceField
        label="splitLine.held"
        value={line.held}
        options={HELD_OPTIONS}
        change={(held) => change({ ...line, held })}
      />
      <SliderField
        label="splitLine.place"
        value={share}
        min={0}
        max={1}
        step={LINE_SHARE_STEP}
        shown={`${formatNumber(locale, share * PERCENT_PER_SHARE)} ${t('unit.percent')}`}
        change={move}
        number={PLACE}
      />
      <MeasureField label="splitLine.share" number={PLACE} unit="percent" range="share" value={share} change={move} />
    </>
  );
}

function SplitLinePage({ spec, change }: FeaturePageProps<'splitLine'>) {
  const { line } = spec;
  return (
    <Section title="splitLine.section" icon="splitLine">
      <ChoiceField
        label="splitLine.along"
        value={line === undefined ? 'sketch' : 'line'}
        options={ALONG_OPTIONS}
        change={(along) => change(along === 'sketch' ? alongSketch(null) : alongLine(null))}
      />
      <SelectionBox field={line === undefined ? SKETCH : FACE} spec={spec} change={change} />
      {line !== undefined && <LineFields line={line} change={(changed) => change({ ...spec, line: changed })} />}
    </Section>
  );
}

/** The split line feature in the registry. */
export const SPLIT_LINE_FEATURE: FeatureModule<'splitLine'> = {
  kind: 'splitLine',
  icon: 'splitLine',
  label: 'token.SplitLine',
  numbers: ({ line }) => (line === undefined ? [] : [PLACE]),
  fields: ({ line }) => [line === undefined ? SKETCH : FACE],
  previewable: complete,
  previewModes: true,
  kernelDecides: false,
  focus: null,
  complete,
  Page: SplitLinePage,
  measures: null,
  markers: null,
  manipulator: null,
  commands: [
    command({
      id: 'splitLine',
      icon: 'splitLine',
      label: 'token.SplitLine',
      tip: 'tip.splitLine',
      enabled: (context) => inModel(context) && (hasSplitSketch(context.state) || hasFace(context.state)),
      run: ({ app, ui, state }) => openPage(app, ui, SPLIT_LINE_FEATURE, newSplitLine(state), null),
    }),
  ],
  defaultPreview: fullPreview,
  toolbar: ['splitLine'],
  group: 'combine',
  tabs: ON_BOTH_TABS,
  treeMenu: [],
  placement: null,
  open: null,
};
