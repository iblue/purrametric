// The Edit Curve feature: a construction curve rebuilt from a chain of curves (Edges, curves of sketches, construction
// curves) as a B-spline of a degree, by a number of control points or within a tolerance, then shaped by moves of its
// control points and optionally laid flat onto a plane. Its page (the input, the rebuild, a row per move, the
// flattening and what the kernel reports), its numbers (the degree, the count or the tolerance, the offsets and the
// weights of the moves), the moves the 3D view makes when the user drags a control point, and its command; hiding and
// showing it are the commands of every curve feature. Where the control points lie and which one a move acts on the
// kernel reports; the page only writes what the user chose.
import type {
  ControlMove,
  Coordinate,
  CurveRebuild,
  EditCurveView,
  FeatureParameter,
  MoveFrame,
  RebuildMethod,
  Revived,
} from '@purrametric/protocol';
import { useEffect } from 'react';

import { command, inModel } from '../commands/command';
import { useAppState, useTranslate, useUi, useUiContext } from '../context';
import type { MessageKey } from '../i18n/i18n';
import { MAX_SPLINE_DEGREE } from '../modes/sketch/tools';
import { curveReportOf, CurveReportRows, deviationText } from './curve-report';
import {
  CheckField,
  ChoiceField,
  type ChoiceOption,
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
  optionalNameField,
  type PickedObject,
  type SelectionField,
  type SpecOf,
} from './feature-module';
import { optionalPlaneChoiceField } from './plane-choice';
import { DEGREE_FAILURE, MIN_REBUILD_DEGREE, TOLERANCE_FAILURE } from './project-curve-feature';

type EditCurveSpec = SpecOf<'editCurve'>;

/** A move of a control point as the parameters hold it. */
export type Move = Revived<ControlMove>;

/** What the kernel reports of the control points of an Edit Curve. */
export type EditReport = Revived<EditCurveView>;

/** The degree of a new Edit Curve: 5, that of the earlier application. */
export const DEFAULT_REBUILD_DEGREE = 5;

/** The control points of a new Edit Curve: the degree plus one, a single span. */
export const DEFAULT_CONTROL_POINTS = DEFAULT_REBUILD_DEGREE + 1;

/**
 * The tolerance a rebuild gets when the page switches it to a tolerance, in millimetres: 0.01, that of the earlier
 * application.
 */
export const DEFAULT_REBUILD_TOLERANCE = 0.01;

/** The fewest control points the count field takes: those of one span of the lowest degree. */
const FEWEST_CONTROL_POINTS = MIN_REBUILD_DEGREE + 1;

/** The weight of a control point no move weighs: 1, which leaves the curve polynomial there. */
export const UNWEIGHTED = 1;

/** The codes of the errors of the count and of a weight. */
const COUNT_FAILURE = 'Curve.CountOutOfRange';
const WEIGHT_FAILURE = 'Curve.WeightNotPositive';

/** The ways to rebuild, as the page offers them. */
const METHODS: readonly ChoiceOption<RebuildMethod['type']>[] = [
  { value: 'count', label: 'editCurve.method.count' },
  { value: 'tolerance', label: 'editCurve.method.tolerance' },
];

/** The frames of a move, as the page offers them. */
const FRAMES: readonly ChoiceOption<MoveFrame>[] = [
  { value: 'World', label: 'editCurve.move.frame.world' },
  { value: 'Curve', label: 'editCurve.move.frame.curve' },
];

/** The index of a component of an offset: 0 for x (along), 1 for y (normal), 2 for z (binormal). */
export type Component = 0 | 1 | 2;

/** A component of an offset with the coordinate that names it on the wire. */
export interface OffsetComponent {
  readonly c: Component;
  readonly axis: Coordinate;
}

/** The components of an offset, in order. */
export const COMPONENTS: readonly OffsetComponent[] = [
  { c: 0, axis: 'x' },
  { c: 1, axis: 'y' },
  { c: 2, axis: 'z' },
];

/** The labels of the components of an offset in each frame. */
const COMPONENT_LABELS: Readonly<Record<MoveFrame, readonly [MessageKey, MessageKey, MessageKey]>> = {
  World: ['editCurve.move.x', 'editCurve.move.y', 'editCurve.move.z'],
  Curve: ['editCurve.move.along', 'editCurve.move.normal', 'editCurve.move.binormal'],
};

/** The field of the curves to rebuild: Edges, curves of sketches and construction curves, which a pick toggles. */
const INPUTS: SelectionField<'editCurve'> = nameListField(
  { id: 'inputs', label: 'editCurve.inputs', hint: 'editCurve.inputsHint', kinds: ['edge', 'sketchCurve', 'curve'] },
  (spec) => spec.inputs,
  (spec, inputs) => ({ ...spec, inputs }),
);

/** The id of the field of the plane of the flattening. */
const FLATTEN_ID = 'flatten';

/** The field of the plane the control points are laid into: a base plane, a planar Face or a construction plane. */
const FLATTEN: SelectionField<'editCurve'> = optionalPlaneChoiceField(
  { id: FLATTEN_ID, label: 'editCurve.flattenPlane', hint: 'editCurve.flattenHint' },
  (spec) => spec.flattenOnto,
  (spec, flattenOnto) => ({ ...spec, flattenOnto }),
);

/** The id of the field of the reference point of move `k`. */
export function moveToFieldId(k: number): string {
  return `move${k}To`;
}

/**
 * The field of the reference point of move `k`: a vertex, a point of a sketch, a construction point or a point of a
 * construction curve, which a new pick replaces.
 */
function moveToField(k: number): SelectionField<'editCurve'> {
  return optionalNameField(
    {
      id: moveToFieldId(k),
      label: 'editCurve.move.to',
      hint: 'editCurve.move.toHint',
      kinds: ['vertex', 'sketchPoint', 'point', 'curvePoint'],
    },
    (spec) => spec.moves[k]?.to ?? null,
    (spec, to) => {
      const move = spec.moves[k];
      return move === undefined ? spec : withMove(spec, k, { ...move, to });
    },
  );
}

/**
 * Whether the parameters can make an Edit Curve as far as the page sees: a curve to rebuild. Whether the curves join,
 * and whether the rebuild and the moves can be made, is the kernel's decision.
 *
 * # Preconditions
 * None.
 */
export function editCurveComplete({ inputs }: EditCurveSpec): boolean {
  return inputs.length > 0;
}

/**
 * The parameters of a new Edit Curve: of `on` if it is an Edge, a curve of a sketch or a construction curve (e.g. the
 * curve a context menu was opened on), else awaiting its curves; rebuilt with `DEFAULT_REBUILD_DEGREE` and
 * `DEFAULT_CONTROL_POINTS`, its ends held, neither its end tangents nor its corners kept, without moves and not
 * flattened.
 *
 * # Preconditions
 * None.
 */
export function newEditCurve(on: PickedObject | null = null): EditCurveSpec {
  const inputs =
    on !== null && (on.kind === 'edge' || on.kind === 'sketchCurve' || on.kind === 'curve') ? [on.name] : [];
  return {
    type: 'editCurve',
    inputs,
    rebuild: {
      degree: DEFAULT_REBUILD_DEGREE,
      method: { type: 'count', count: DEFAULT_CONTROL_POINTS },
      holdEnds: true,
      holdTangents: false,
      keepCorners: false,
    },
    moves: [],
    flattenOnto: null,
  };
}

/**
 * The rebuild by `type`: as it is if it already rebuilds so; by a count, the number of control points `reported` the
 * kernel found for the tolerance (so that the curve stays as it is), or one span of the degree without one; within a
 * tolerance, `DEFAULT_REBUILD_TOLERANCE`.
 *
 * # Preconditions
 * `reported`, if given, is a number of control points.
 */
export function withMethod(rebuild: CurveRebuild, type: RebuildMethod['type'], reported: number | null): CurveRebuild {
  if (rebuild.method.type === type) {
    return rebuild;
  }
  const method: RebuildMethod =
    type === 'count' ? { type, count: reported ?? rebuild.degree + 1 } : { type, tolerance: DEFAULT_REBUILD_TOLERANCE };
  return { ...rebuild, method };
}

/**
 * A new move of the control point `index` of `of`, whose share of the curve the kernel reported as `share`: in the
 * frame of the world, by no offset, from where the point lies, unweighted and active.
 *
 * # Preconditions
 * `index` < `of`; `share` in [0, 1].
 */
export function newMove(index: number, of: number, share: number): Move {
  return { index, of, share, frame: 'World', offset: [0, 0, 0], to: null, weight: null, active: true };
}

/**
 * A new move of the control point `point` of the reported curve `report` (see `newMove`).
 *
 * # Preconditions
 * `point` is an index of a control point of `report`.
 */
export function newMoveOf(report: EditReport, point: number): Move {
  return newMove(point, report.points.length, report.shares[point] ?? 0);
}

/**
 * The parameters with move `k` replaced by `move`.
 *
 * # Preconditions
 * `k` is the index of a move of `spec`.
 */
export function withMove(spec: EditCurveSpec, k: number, move: Move): EditCurveSpec {
  return { ...spec, moves: spec.moves.map((m, i) => (i === k ? move : m)) };
}

/**
 * The parameters without move `k`; the moves after it move up by one.
 *
 * # Preconditions
 * `k` is the index of a move of `spec`.
 */
export function withoutMove(spec: EditCurveSpec, k: number): EditCurveSpec {
  return { ...spec, moves: spec.moves.filter((_, i) => i !== k) };
}

/**
 * The offset of `move` with its component `c` set to `value`.
 *
 * # Preconditions
 * None.
 */
export function withComponent(move: Move, c: Component, value: number): Move {
  const offset: [number, number, number] = [move.offset[0], move.offset[1], move.offset[2]];
  offset[c] = value;
  return { ...move, offset };
}

/**
 * Whether a move of the reported curve `report` acts on a control point found by its share, the number of control
 * points having changed since the move was made.
 *
 * # Preconditions
 * None.
 */
export function matchedByPlace(report: EditReport): boolean {
  return report.moves.some((target) => target.byPlace);
}

/**
 * The moves updated to the control points they act on in the reported curve `report`: their index, the count and the
 * share as the kernel reports them now, so that they keep acting there when the count changes again. A move the report
 * does not place stays as it is.
 *
 * # Preconditions
 * `report` is the report of `spec`'s curve.
 */
export function movesUpdated(spec: EditCurveSpec, report: EditReport): EditCurveSpec {
  const of = report.points.length;
  const moves = spec.moves.map((move, k) => {
    const target = report.moves[k];
    const share = target === undefined ? undefined : report.shares[target.point];
    return target === undefined || share === undefined ? move : { ...move, index: target.point, of, share };
  });
  return { ...spec, moves };
}

/**
 * What the kernel reported of the control points of the curve with the preview shown; none without a page of an Edit
 * Curve, a preview, or where the curve fails.
 *
 * # Preconditions
 * None.
 */
export function editReportOf(state: Parameters<typeof curveReportOf>[0]): EditReport | null {
  return curveReportOf(state)?.edit ?? null;
}

/**
 * The numbers of an Edit Curve: the degree, the number of control points or the tolerance, the three components of the
 * offset of every move, then the weight of every move that sets one.
 *
 * # Preconditions
 * None.
 */
export function editCurveNumbers(spec: EditCurveSpec): readonly Revived<FeatureParameter>[] {
  const method: Revived<FeatureParameter> =
    spec.rebuild.method.type === 'count' ? { type: 'controlPoints' } : { type: 'tolerance' };
  const offsets = spec.moves.flatMap((_, entry): Revived<FeatureParameter>[] =>
    COMPONENTS.map(({ axis }) => ({ type: 'moveOffset', entry, axis })),
  );
  const weights = spec.moves.flatMap((move, entry): Revived<FeatureParameter>[] =>
    move.weight === null ? [] : [{ type: 'moveWeight', entry }],
  );
  return [{ type: 'degree' }, method, ...offsets, ...weights];
}

/** Properties of the section of the rebuild. */
interface RebuildRowsProps {
  readonly spec: EditCurveSpec;
  readonly failure: string | null;
  readonly change: (spec: EditCurveSpec) => void;
}

/** The section of the rebuild: the degree, the method with its count or tolerance, and what the base keeps. */
function RebuildRows({ spec, failure, change }: RebuildRowsProps) {
  const reported = useAppState((state) => curveReportOf(state)?.fit?.count ?? null);
  const { rebuild } = spec;
  const set = (next: CurveRebuild) => change({ ...spec, rebuild: next });
  const { method } = rebuild;
  return (
    <Section title="editCurve.rebuildSection" icon="editCurve">
      <WholeNumberField
        label="curve.degree"
        number={{ type: 'degree' }}
        value={rebuild.degree}
        min={MIN_REBUILD_DEGREE}
        max={MAX_SPLINE_DEGREE}
        change={(degree) => set({ ...rebuild, degree })}
        invalid={failure === DEGREE_FAILURE}
      />
      <ChoiceField
        label="editCurve.method"
        value={method.type}
        options={METHODS}
        change={(type) => set(withMethod(rebuild, type, reported))}
      />
      {method.type === 'count' ? (
        <WholeNumberField
          label="editCurve.count"
          number={{ type: 'controlPoints' }}
          value={method.count}
          min={FEWEST_CONTROL_POINTS}
          change={(count) => set({ ...rebuild, method: { type: 'count', count } })}
          invalid={failure === COUNT_FAILURE}
        />
      ) : (
        <MeasureField
          label="curve.tolerance"
          number={{ type: 'tolerance' }}
          unit="length"
          value={method.tolerance}
          change={(tolerance) => set({ ...rebuild, method: { type: 'tolerance', tolerance } })}
          invalid={failure === TOLERANCE_FAILURE}
        />
      )}
      <CheckField
        label="editCurve.holdEnds"
        checked={rebuild.holdEnds}
        change={(holdEnds) => set({ ...rebuild, holdEnds })}
      />
      <CheckField
        label="editCurve.holdTangents"
        checked={rebuild.holdTangents}
        change={(holdTangents) => set({ ...rebuild, holdTangents })}
      />
      <CheckField
        label="editCurve.keepCorners"
        checked={rebuild.keepCorners}
        change={(keepCorners) => set({ ...rebuild, keepCorners })}
      />
    </Section>
  );
}

/** Properties of the rows of one move. */
interface MoveRowsProps {
  readonly spec: EditCurveSpec;
  /** The index of the move. */
  readonly k: number;
  readonly move: Move;
  /** The control point the move acts on, as the kernel reports it; none before a report. */
  readonly point: number | null;
  readonly failure: string | null;
  readonly change: (spec: EditCurveSpec) => void;
}

/**
 * The rows of one move: the control point it acts on with the button that removes it, its frame, the three components
 * of its offset, its reference point, its weight and whether it acts. Hovering them makes the control point the hovered
 * one (`UiState.hoverControlPoint`), whose knob the 3D view emphasizes; they are emphasized while it is hovered, e.g.
 * by its knob or its manipulator.
 */
function MoveRows({ spec, k, move, point, failure, change }: MoveRowsProps) {
  const t = useTranslate();
  const { app, ui } = useUiContext();
  const hovered = useUi((state) => point !== null && state.hoverControlPoint === point);
  const set = (next: Move) => change(withMove(spec, k, next));
  const labels = COMPONENT_LABELS[move.frame];
  const remove = () => {
    // The rows leave from under the pointer, which then leaves them without an event.
    ui.setState({ hoverControlPoint: null });
    // The expressions of the numbers of later moves follow them to their new indices.
    app.actions.removeNumbers('entry', k);
    change(withoutMove(spec, k));
  };
  return (
    <div
      className={`pm-selwrap${hovered ? ' hover' : ''}`}
      onPointerEnter={() => ui.setState({ hoverControlPoint: point })}
      onPointerLeave={() => ui.setState({ hoverControlPoint: null })}
    >
      <div className="pm-label">
        {t('editCurve.move.point', { n0: (point ?? move.index) + 1 })}
        <button
          type="button"
          className="pm-x"
          title={t('editCurve.move.remove')}
          aria-label={t('editCurve.move.remove')}
          onClick={remove}
        >
          {t('pm.removeSymbol')}
        </button>
      </div>
      <ChoiceField
        label="editCurve.move.frame"
        value={move.frame}
        options={FRAMES}
        change={(frame) => set({ ...move, frame })}
      />
      {COMPONENTS.map(({ c, axis }) => (
        <MeasureField
          key={axis}
          label={labels[c]}
          number={{ type: 'moveOffset', entry: k, axis }}
          unit="length"
          range="any"
          value={move.offset[c]}
          change={(value) => set(withComponent(move, c, value))}
        />
      ))}
      <SelectionBox field={moveToField(k)} spec={spec} change={change} />
      <MeasureField
        label="editCurve.move.weight"
        number={{ type: 'moveWeight', entry: k }}
        unit="factor"
        value={move.weight}
        change={(weight) => set({ ...move, weight })}
        absent={{ shown: UNWEIGHTED, clear: () => set({ ...move, weight: null }) }}
        invalid={failure === WEIGHT_FAILURE}
      />
      <CheckField label="editCurve.move.active" checked={move.active} change={(active) => set({ ...move, active })} />
    </div>
  );
}

/** Properties of the section of the moves. */
interface MovesRowsProps {
  readonly spec: EditCurveSpec;
  readonly failure: string | null;
  readonly change: (spec: EditCurveSpec) => void;
}

/**
 * The section of the moves: a row per move, a hint while there is none, and, where the kernel matched moves by their
 * place, the button that updates them to the control points they act on.
 */
function MovesRows({ spec, failure, change }: MovesRowsProps) {
  const t = useTranslate();
  const { ui } = useUiContext();
  const report = useAppState(editReportOf);
  // The section leaves the page with the rows under the pointer, which then leaves them without an event.
  useEffect(() => () => ui.setState({ hoverControlPoint: null }), [ui]);
  return (
    <Section title="editCurve.movesSection" icon="editCurve">
      {spec.moves.length === 0 && <div className="pm-selhint">{t('editCurve.movesHint')}</div>}
      {spec.moves.map((move, k) => (
        <MoveRows
          // The moves have no identity but their position, by which the kernel numbers them too.
          // oxlint-disable-next-line react/no-array-index-key
          key={k}
          spec={spec}
          k={k}
          move={move}
          point={report?.moves[k]?.point ?? null}
          failure={failure}
          change={change}
        />
      ))}
      {report !== null && matchedByPlace(report) && (
        <div className="pm-buttons">
          <button type="button" className="pm-btn" onClick={() => change(movesUpdated(spec, report))}>
            {t('editCurve.updateMoves')}
          </button>
        </div>
      )}
    </Section>
  );
}

function EditCurvePage({ spec, awaiting, failure, change }: FeaturePageProps<'editCurve'>) {
  const { ui } = useUiContext();
  const locale = useUi((state) => state.locale);
  const report = useAppState(editReportOf);
  const flattening = spec.flattenOnto !== null || awaiting.includes(FLATTEN_ID);
  const flatten = (on: boolean) => {
    const others = awaiting.filter((id) => id !== FLATTEN_ID);
    if (on) {
      ui.setState({ activeField: FLATTEN_ID });
      change(spec, [...others, FLATTEN_ID]);
    } else {
      change({ ...spec, flattenOnto: null }, others);
    }
  };
  return (
    <>
      <Section title="editCurve.inputSection" icon="editCurve">
        <SelectionBox field={INPUTS} spec={spec} change={change} />
      </Section>
      <RebuildRows spec={spec} failure={failure} change={change} />
      <MovesRows spec={spec} failure={failure} change={change} />
      <Section title="editCurve.flattenSection" icon="editCurve">
        <CheckField label="editCurve.flatten" checked={flattening} change={flatten} />
        {flattening && <SelectionBox field={FLATTEN} spec={spec} change={change} />}
      </Section>
      <CurveReportRows icon="editCurve" deviation="editCurve.rebuildDeviation">
        {report !== null && (
          <ValueRow label="editCurve.editedDeviation" value={deviationText(locale, report.editedDeviation)} />
        )}
      </CurveReportRows>
    </>
  );
}

/** The selection fields of an Edit Curve: its curves, the reference point of every move, the plane it is laid into. */
function editCurveFields(spec: EditCurveSpec): readonly SelectionField<'editCurve'>[] {
  return [INPUTS, ...spec.moves.map((_, k) => moveToField(k)), FLATTEN];
}

/** The Edit Curve feature in the registry. */
export const EDIT_CURVE_FEATURE: FeatureModule<'editCurve'> = {
  kind: 'editCurve',
  icon: 'editCurve',
  label: 'token.EditCurve',
  numbers: editCurveNumbers,
  fields: editCurveFields,
  previewable: editCurveComplete,
  // An Edit Curve has a curve to show once its curves are picked.
  previewModes: true,
  kernelDecides: false,
  focus: null,
  complete: editCurveComplete,
  Page: EditCurvePage,
  // The offsets are dragged at the control points by the handles of the page, from the kernel's report.
  measures: null,
  markers: null,
  manipulator: null,
  commands: [
    command({
      id: 'editCurve',
      icon: 'editCurve',
      label: 'token.EditCurve',
      tip: 'tip.editCurve',
      enabled: inModel,
      run: ({ app, ui, uiState }) =>
        openPage(app, ui, EDIT_CURVE_FEATURE, newEditCurve(uiState.menu?.target ?? null), null),
    }),
  ],
  defaultPreview: ghostPreview,
  toolbar: ['editCurve'],
  group: 'reference',
  tabs: ON_BOTH_TABS,
  // The commands that hide and show every curve feature are the helix's.
  treeMenu: ['hideCurve', 'showCurve'],
  placement: null,
  open: null,
};
