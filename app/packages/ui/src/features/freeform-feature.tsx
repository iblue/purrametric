// The Freeform feature: faces rebuilt as B-spline nets of a degree and a number of spans per direction, each edge kept
// with its continuity to the face beside it, and the control points of the net of one face moved by entries. The
// commands Freeform and Rebuild Face both make it: Rebuild Face from every selected face, Freeform from the first; Edit
// Net opens the one that made the selected face again. Its
// page (the faces, the net, the condition of every edge, a row per entry and what the kernel reports), its numbers (the
// offsets and the falloff of every entry), the tags of the edges in the 3D view that step their conditions, and its
// commands; the 3D view shows the nets and moves their control points (see `freeformNetsController`). Which edges a
// face has, which conditions they have by default, which control points the held edges bind and where the nets lie
// the kernel reports; the page only writes what the user chose.
import type {
  ContinuityLevel,
  FeatureParameter,
  FreeformCutView,
  FreeformEdgeChoiceView,
  FreeformEdgeView,
  FreeformEntrySpec,
  FreeformFaceView,
  FreeformFrame,
  FreeformSpans,
  FreeformView,
  NameId,
  Revived,
} from '@purrametric/protocol';
import { type AppState, inputView, selectedFeature, shownAnswer, type Spec, viewMiddle } from '@purrametric/store';
import { Fragment, useEffect, useId } from 'react';

import { command, inModel } from '../commands/command';
import { useAppState, useNameLabel, useTranslate, useUi, useUiContext } from '../context';
import { CONTINUITY_LEVELS, CONTINUITY_NAMES } from '../evaluate/settings';
import { formatNumber, listText, type MessageKey } from '../i18n/i18n';
import { MAX_SPLINE_DEGREE } from '../modes/sketch/tools';
import { displayValue, PERCENT_PER_SHARE } from './expression';
import {
  CheckField,
  ChoiceField,
  type ChoiceOption,
  MeasureField,
  Section,
  SelectionBox,
  WholeNumberField,
} from './fields';
import {
  type FeatureMarker,
  type FeatureModule,
  type FeaturePageProps,
  fullPreview,
  lastReshaping,
  nameListField,
  ON_SURFACES_TAB,
  openPage,
  optionalNameField,
  selectedFaces,
  type SelectionField,
  type SpecOf,
} from './feature-module';
import { DEFAULT_PLANE_CHOICE, optionalPlaneChoiceField, planeChoiceField } from './plane-choice';

/** The parameters of a Freeform. */
export type FreeformSpec = SpecOf<'freeform'>;

/** An entry of a Freeform as the parameters hold it. */
export type Entry = Revived<FreeformEntrySpec>;

/** What the kernel reports of the nets of a Freeform. */
export type FreeformReport = Revived<FreeformView>;

/** The space of a net as the kernel reports it: its degree and its number of spans along U and V. */
export type NetSpace = Pick<Revived<FreeformFaceView>, 'degree' | 'spans'>;

/** A control point of a net by its row along U and its column along V. */
export type NetPoint = readonly [number, number];

/** The degree of the nets of a new Freeform along U and V: 5, as the kernel's default and the earlier application's. */
export const FREEFORM_DEFAULT_DEGREE = 5;

/**
 * The tolerance of the nets of a new Freeform, in millimetres: 0.01, that of the earlier application. The kernel finds
 * the fewest spans that keep it, so that a new net lies on its face with its control points in order.
 */
export const FREEFORM_DEFAULT_TOLERANCE = 0.01;

/** The spans along U and V where the page has none to go by: one, a single Bézier patch. */
const ONE_SPAN: [number, number] = [1, 1];

/** The lowest degree of a net: 1, bilinear. */
export const FREEFORM_MIN_DEGREE = 1;

/** The most spans of a net along a direction, as the kernel bounds them. */
export const FREEFORM_MAX_SPANS = 50;

/** The highest degree at which a net has a single span along a direction, as the kernel's knots require. */
export const FREEFORM_ONE_SPAN_DEGREE = 2;

/** The condition of an edge as the page offers it: free, or a level of continuity. */
export type Condition = 'free' | ContinuityLevel;

/** The codes of the errors that concern the net and the entries. */
const DEGREE_FAILURE = 'Parameter.DegreeOutOfRange';
const SPANS_FAILURES: ReadonlySet<string> = new Set(['Parameter.SpansOutOfRange', 'Parameter.SpansBelowCubic']);
const TOLERANCE_FAILURES: ReadonlySet<string> = new Set([
  'Parameter.LengthNotPositive',
  'Parameter.NetToleranceTooFine',
  'Operation.Freeform.ToleranceNotReached',
  'Operation.Freeform.NetNotOrdered',
  'Operation.Freeform.NetNeverOrdered',
]);
const RADIUS_FAILURE = 'Parameter.RadiusOutOfRange';

/** The ways the spans of the nets are given. */
export type SpansMethod = 'fixed' | 'tolerance';

/** The ways the spans of the nets are given, as the page offers them. */
const SPANS_METHODS: readonly ChoiceOption<SpansMethod>[] = [
  { value: 'tolerance', label: 'freeform.spansTolerance' },
  { value: 'fixed', label: 'freeform.spansFixed' },
];

/** The frames of an entry, as the page offers them. */
const FRAMES: readonly ChoiceOption<FreeformFrame['type']>[] = [
  { value: 'world', label: 'freeform.frameWorld' },
  { value: 'surface', label: 'freeform.frameSurface' },
  { value: 'plane', label: 'freeform.framePlane' },
];

/** The conditions of an edge in the order a click on its tag steps through them. */
const CONDITIONS: readonly Condition[] = ['free', ...CONTINUITY_LEVELS];

/** The name of each condition, as a choice and the tag of an edge show it. */
const CONDITION_NAMES: Readonly<Record<Condition, MessageKey>> = { free: 'freeform.free', ...CONTINUITY_NAMES };

/** The text of the tag of each condition in the 3D view. */
const TAG_TEXTS: Readonly<Record<Condition, MessageKey>> = {
  free: 'freeform.free',
  G0: 'meowNurbs.tag.G0',
  G1: 'meowNurbs.tag.G1',
  G2: 'meowNurbs.tag.G2',
  G3: 'meowNurbs.tag.G3',
};

/** The index of a component of an offset: 0 for dx, 1 for dy, 2 for dz. */
type Component = 0 | 1 | 2;

/** The components of an offset with the coordinate that names them on the wire and their labels. */
const COMPONENTS: readonly { readonly c: Component; readonly axis: 'x' | 'y' | 'z'; readonly label: MessageKey }[] = [
  { c: 0, axis: 'x', label: 'freeform.offsetX' },
  { c: 1, axis: 'y', label: 'freeform.offsetY' },
  { c: 2, axis: 'z', label: 'freeform.offsetZ' },
];

/** The list of the faces, of solids and of surface bodies, which a pick toggles. */
const FACE_LIST: SelectionField<'freeform'> = nameListField(
  { id: 'faces', label: 'freeform.faces', hint: 'freeform.facesHint', kinds: ['face'] },
  (spec) => spec.faces,
  (spec, faces) => ({ ...spec, faces }),
);

/**
 * The field of the faces. A pick of the one face whose net the view shows changes nothing: it is a click between two
 * control points of that net, which must not take the net away. The page removes that face from the list.
 */
export const FACES: SelectionField<'freeform'> = {
  ...FACE_LIST,
  pick(spec, hit, state) {
    const next = FACE_LIST.pick(spec, hit, state);
    const report = freeformReportOf(state);
    // A face that is split has its nets under the names of its pieces and is named by its cuts.
    const hasNet = [...(report?.faces ?? []), ...(report?.cuts ?? [])].some(({ face }) => spec.faces.includes(face));
    return next !== null && next.faces.length === 0 && hasNet ? spec : next;
  },
};

/** The field of the edge along which U runs, which a new pick replaces; empty for the kernel's choice. */
const DIRECTION: SelectionField<'freeform'> = optionalNameField(
  { id: 'direction', label: 'freeform.direction', hint: 'freeform.directionHint', kinds: ['edge'] },
  (spec) => spec.direction,
  (spec, direction) => ({ ...spec, direction }),
);

/** The id of the field of the plane of the frame of entry `k`. */
export function framePlaneFieldId(k: number): string {
  return `entry${k}Plane`;
}

/** The id of the field of the mirror plane of entry `k`. */
export function symmetricFieldId(k: number): string {
  return `entry${k}Symmetric`;
}

/**
 * The field of the plane of the frame of entry `k`: a base plane, a planar face or a construction plane, which a new
 * pick replaces; removed, `DEFAULT_PLANE_CHOICE`.
 */
function framePlaneField(k: number): SelectionField<'freeform'> {
  return planeChoiceField(
    { id: framePlaneFieldId(k), label: 'freeform.plane' },
    (spec) => {
      const frame = spec.edits[k]?.frame;
      return frame?.type === 'plane' ? frame.plane : DEFAULT_PLANE_CHOICE;
    },
    (spec, plane) => {
      const entry = spec.edits[k];
      return entry === undefined ? spec : withEntry(spec, k, { ...entry, frame: { type: 'plane', plane } });
    },
  );
}

/** The field of the plane entry `k` is mirrored about; empty for no mirror. */
function symmetricField(k: number): SelectionField<'freeform'> {
  return optionalPlaneChoiceField(
    { id: symmetricFieldId(k), label: 'freeform.symmetric', hint: 'planeChoice.hint' },
    (spec) => spec.edits[k]?.symmetric ?? null,
    (spec, symmetric) => {
      const entry = spec.edits[k];
      return entry === undefined ? spec : withEntry(spec, k, { ...entry, symmetric });
    },
  );
}

/**
 * The parameters of a new Freeform of `faces`: nets of `FREEFORM_DEFAULT_DEGREE` within `FREEFORM_DEFAULT_TOLERANCE`,
 * the kernel's direction, every edge at its default, no entries, faces split where no single net follows their sides.
 *
 * # Preconditions
 * None.
 */
export function newFreeform(faces: readonly NameId[]): FreeformSpec {
  return {
    type: 'freeform',
    faces: [...faces],
    degree: [FREEFORM_DEFAULT_DEGREE, FREEFORM_DEFAULT_DEGREE],
    spans: { tolerance: FREEFORM_DEFAULT_TOLERANCE },
    direction: null,
    edges: [],
    edits: [],
    split: true,
  };
}

/**
 * Whether the parameters can make a Freeform as far as the page sees: a face, and one only where entries move control
 * points of its net. Whether the nets can be built and the edges kept is the kernel's decision.
 *
 * # Preconditions
 * None.
 */
export function freeformComplete({ faces, edits }: FreeformSpec): boolean {
  return edits.length === 0 ? faces.length > 0 : faces.length === 1;
}

/**
 * The nets the kernel reported with the preview shown (or the one still in view while the next is pending); none
 * without a page, a preview or a Freeform, and where it fails.
 *
 * # Preconditions
 * None.
 */
export function freeformReportOf(state: Pick<AppState, 'mode'>): FreeformReport | null {
  const { mode } = state;
  const answer = mode.kind === 'editFeature' ? shownAnswer(mode.draft.preview) : null;
  return answer?.status === 'shown' ? answer.freeform : null;
}

/** An edge of a chosen face with its conditions, which the kernel gives whether or not it can build the net. */
export type EdgeChoice = Revived<FreeformEdgeChoiceView>;

/** No edges: one list for every state without them, so that what reads them does not see a change. */
const NO_EDGES: readonly EdgeChoice[] = [];

/**
 * The edges of the faces of the open Freeform with their conditions, each once, in the order of the faces and their
 * sides: as the kernel gave them with its last answer, also where it could not build the nets. None before the first
 * answer and without a preview.
 *
 * # Preconditions
 * None.
 */
export function freeformEdgesOf(state: Pick<AppState, 'mode'>): readonly EdgeChoice[] {
  const { mode } = state;
  return (mode.kind === 'editFeature' ? shownAnswer(mode.draft.preview)?.freeformEdges : null) ?? NO_EDGES;
}

/** Whether spans are given as numbers along U and V. */
function areFixed(spans: Revived<FreeformSpans>): spans is readonly [number, number] {
  return Array.isArray(spans);
}

/**
 * The way the spans of the nets of `spec` are given.
 *
 * # Preconditions
 * None.
 */
export function spansMethod(spec: FreeformSpec): SpansMethod {
  return areFixed(spec.spans) ? 'fixed' : 'tolerance';
}

/**
 * The parameters with the spans given by `method`: as they are if they are given so already; as numbers, those of the
 * net `reported` that the kernel found for the tolerance (so that the net stays as it is), or one without a report;
 * within a tolerance, `FREEFORM_DEFAULT_TOLERANCE`.
 *
 * # Preconditions
 * None.
 */
export function withSpansMethod(spec: FreeformSpec, method: SpansMethod, reported: NetSpace | null): FreeformSpec {
  if (spansMethod(spec) === method) {
    return spec;
  }
  const [u, v] = reported?.spans ?? ONE_SPAN;
  return { ...spec, spans: method === 'fixed' ? [u, v] : { tolerance: FREEFORM_DEFAULT_TOLERANCE } };
}

/**
 * The numbers of a Freeform: the tolerance of its nets where they have one, then per entry the three components of its
 * offset and its falloff.
 *
 * # Preconditions
 * None.
 */
export function freeformNumbers(spec: FreeformSpec): readonly Revived<FeatureParameter>[] {
  const tolerance: readonly Revived<FeatureParameter>[] = areFixed(spec.spans) ? [] : [{ type: 'tolerance' }];
  return [
    ...tolerance,
    ...spec.edits.flatMap((_, entry): Revived<FeatureParameter>[] => [
      ...COMPONENTS.map(({ axis }): Revived<FeatureParameter> => ({ type: 'moveOffset', entry, axis })),
      { type: 'moveRadius', entry },
    ]),
  ];
}

/**
 * The parameters with entry `k` replaced by `entry`.
 *
 * # Preconditions
 * `k` is the index of an entry of `spec`.
 */
export function withEntry(spec: FreeformSpec, k: number, entry: Entry): FreeformSpec {
  return { ...spec, edits: spec.edits.map((e, i) => (i === k ? entry : e)) };
}

/**
 * The parameters without entry `k`; the entries after it move up by one.
 *
 * # Preconditions
 * `k` is the index of an entry of `spec`.
 */
export function withoutEntry(spec: FreeformSpec, k: number): FreeformSpec {
  return { ...spec, edits: spec.edits.filter((_, i) => i !== k) };
}

/**
 * The offset of `entry` with its component `c` set to `value`.
 *
 * # Preconditions
 * None.
 */
export function withComponent(entry: Entry, c: Component, value: number): Entry {
  const offset: [number, number, number] = [entry.offset[0], entry.offset[1], entry.offset[2]];
  offset[c] = value;
  return { ...entry, offset };
}

/**
 * A new entry of the control points `points` of the net `net` the kernel reported: in the axes of the world, by no
 * offset, without falloff or mirror, enabled.
 *
 * # Preconditions
 * None.
 */
export function newEntry(net: NetSpace, points: readonly NetPoint[]): Entry {
  return {
    degree: [net.degree[0], net.degree[1]],
    spans: [net.spans[0], net.spans[1]],
    points: points.map(([i, j]) => [i, j]),
    frame: { type: 'world' },
    offset: [0, 0, 0],
    radius: 0,
    symmetric: null,
    enabled: true,
  };
}

/** A control point as a key of a set. */
function pointKey([i, j]: NetPoint): string {
  return `${i},${j}`;
}

/** Whether two lists of control points hold the same ones, in any order. */
function samePoints(a: readonly NetPoint[], b: readonly NetPoint[]): boolean {
  const keys = new Set(a.map(pointKey));
  return a.length === b.length && keys.size === new Set(b.map(pointKey)).size && b.every((p) => keys.has(pointKey(p)));
}

/**
 * The index of the entry of `spec` a drag of the control points `points` of the net `net` the kernel reported changes:
 * the last enabled entry made on a net of the same space that moves exactly these points; none if there is none, and a
 * drag appends a new one.
 *
 * # Preconditions
 * None.
 */
export function entryOf(spec: FreeformSpec, net: NetSpace, points: readonly NetPoint[]): number | null {
  for (let k = spec.edits.length - 1; k >= 0; k -= 1) {
    const entry = spec.edits[k];
    const sameNet =
      entry !== undefined &&
      entry.degree[0] === net.degree[0] &&
      entry.degree[1] === net.degree[1] &&
      entry.spans[0] === net.spans[0] &&
      entry.spans[1] === net.spans[1];
    if (entry !== undefined && entry.enabled && sameNet && samePoints(entry.points, points)) {
      return k;
    }
  }
  return null;
}

/** The condition on the wire of a condition of the page. */
function wireCondition(condition: Condition): ContinuityLevel | null {
  return condition === 'free' ? null : condition;
}

/** The condition of the page of a condition on the wire. */
function pageCondition(condition: ContinuityLevel | null): Condition {
  return condition ?? 'free';
}

/**
 * What the kernel reports of the edge `edge` on the nets it built; none where it built none.
 *
 * # Preconditions
 * None.
 */
export function reportedEdge(report: FreeformReport | null, edge: NameId): Revived<FreeformEdgeView> | null {
  return report?.faces.flatMap((face) => face.edges).find((reported) => reported.edge === edge) ?? null;
}

/** A face that is split, with its cuts in their order. */
export interface SplitFace {
  readonly face: NameId;
  readonly cuts: readonly Revived<FreeformCutView>[];
}

/**
 * The faces the kernel reports as split, in the order of their cuts, each with its own.
 *
 * # Preconditions
 * None.
 */
export function splitFaces(cuts: readonly Revived<FreeformCutView>[]): readonly SplitFace[] {
  const faces = [...new Set(cuts.map(({ face }) => face))];
  return faces.map((face) => ({ face, cuts: cuts.filter((cut) => cut.face === face) }));
}

/**
 * The condition of edge `edge`: the one the parameters ask for it, else the one the kernel used, its
 * default.
 *
 * # Preconditions
 * None.
 */
export function conditionOf(spec: FreeformSpec, edge: EdgeChoice): Condition {
  const asked = spec.edges.find((e) => e.edge === edge.edge);
  return pageCondition(asked === undefined ? edge.used : asked.condition);
}

/**
 * The parameters with edge `edge` asked for `condition`; the other edges stay.
 *
 * # Preconditions
 * None.
 */
export function withCondition(spec: FreeformSpec, edge: NameId, condition: Condition): FreeformSpec {
  const asked = { edge, condition: wireCondition(condition) };
  const others = spec.edges.filter((e) => e.edge !== edge);
  return { ...spec, edges: [...others, asked] };
}

/**
 * The conditions an edge may take: free only on an open edge, which the kernel reports by its default free; every
 * level of continuity on every edge.
 *
 * # Preconditions
 * None.
 */
export function conditionsOf(edge: EdgeChoice): readonly Condition[] {
  return edge.default === null ? CONDITIONS : CONTINUITY_LEVELS;
}

/**
 * The condition after `condition` among those `edge` may take, after the last the first again: what a click on the
 * tag of an edge makes of its condition.
 *
 * # Preconditions
 * None.
 */
export function nextCondition(edge: EdgeChoice, condition: Condition): Condition {
  const options = conditionsOf(edge);
  return options[(options.indexOf(condition) + 1) % options.length] ?? condition;
}

/**
 * The tags of the edges of the chosen faces in the 3D view: each with its condition, at the middle of the edge in the
 * input of the page, standing for the edge; a click on one steps its condition (see `nextCondition`), also where the
 * kernel could not build the net. An edge the input does not show has no tag; none before the kernel gives the edges.
 *
 * # Preconditions
 * None.
 *
 * # Cost
 * O(edges) lookups in the input view once it is indexed (see `viewMiddle`).
 */
export function edgeTags(
  state: Pick<AppState, 'mode' | 'views'>,
  spec: FreeformSpec,
): readonly FeatureMarker<FreeformSpec>[] {
  const edges = freeformEdgesOf(state);
  if (edges.length === 0) {
    return [];
  }
  const view = inputView(state);
  return edges.flatMap((edge) => {
    const middle = viewMiddle(view, edge.edge);
    const condition = conditionOf(spec, edge);
    return middle === null
      ? []
      : [
          {
            key: String(edge.edge),
            position: middle,
            look: { kind: 'tag', text: TAG_TEXTS[condition] },
            object: edge.edge,
            clicked: withCondition(spec, edge.edge, nextCondition(edge, condition)),
          },
        ];
  });
}

/** Properties of the row of an edge. */
interface EdgeRowProps {
  readonly spec: FreeformSpec;
  readonly edge: EdgeChoice;
  readonly change: (spec: FreeformSpec) => void;
}

/**
 * An edge of a chosen face by its label, with the choice of its condition among those it may take (see
 * `conditionsOf`). Hovering the row emphasizes the edge, and with it its tag in the 3D view; the row is emphasized
 * while the edge is hovered, e.g. by its tag.
 */
function EdgeRow({ spec, edge, change }: EdgeRowProps) {
  const t = useTranslate();
  const nameLabel = useNameLabel();
  const { app } = useUiContext();
  const hovered = useAppState((state) => state.hover === edge.edge);
  const id = useId();
  const condition = conditionOf(spec, edge);
  const options = conditionsOf(edge);
  return (
    <div
      className={`pm-row${hovered ? ' hover' : ''}`}
      onPointerEnter={() => app.actions.setHover(edge.edge, true)}
      onPointerLeave={() => app.actions.setHover(null)}
    >
      <label className="pm-label" htmlFor={id}>
        {nameLabel(edge.edge)}
      </label>
      <span className="pm-field">
        <select
          id={id}
          className="pm-input"
          value={condition}
          onChange={(event) => {
            const chosen = options.find((option) => option === event.target.value);
            if (chosen !== undefined) {
              change(withCondition(spec, edge.edge, chosen));
            }
          }}
        >
          {options.map((option) => (
            <option key={option} value={option}>
              {t(CONDITION_NAMES[option])}
            </option>
          ))}
        </select>
      </span>
    </div>
  );
}

/** Properties of the rows of one entry. */
interface EntryRowsProps {
  readonly spec: FreeformSpec;
  /** The index of the entry. */
  readonly k: number;
  readonly entry: Entry;
  /** The share of its displacement the held edges leave, as the kernel reports it; none before a report. */
  readonly kept: number | null;
  readonly failure: string | null;
  readonly change: (spec: FreeformSpec) => void;
}

/**
 * The rows of one entry: the number of its control points with the button that removes it, its frame with the plane
 * of one, the three components of its offset, its falloff, its mirror plane, whether it acts, and the share of its
 * displacement the held edges leave.
 */
function EntryRows({ spec, k, entry, kept, failure, change }: EntryRowsProps) {
  const t = useTranslate();
  const { app } = useUiContext();
  const locale = useUi((state) => state.locale);
  const set = (next: Entry) => change(withEntry(spec, k, next));
  const remove = () => {
    // The expressions of the numbers of later entries follow them to their new indices.
    app.actions.removeNumbers('entry', k);
    change(withoutEntry(spec, k));
  };
  const frame = (type: FreeformFrame['type']) => {
    if (type !== entry.frame.type) {
      set({ ...entry, frame: type === 'plane' ? { type, plane: DEFAULT_PLANE_CHOICE } : { type } });
    }
  };
  return (
    <div className="pm-selwrap">
      <div className="pm-label">
        {t('freeform.entry', { n0: k + 1, n1: entry.points.length })}
        <button
          type="button"
          className="pm-x"
          title={t('freeform.deleteEntry')}
          aria-label={t('freeform.deleteEntry')}
          onClick={remove}
        >
          {t('pm.removeSymbol')}
        </button>
      </div>
      <ChoiceField label="freeform.frame" value={entry.frame.type} options={FRAMES} change={frame} />
      {entry.frame.type === 'plane' && <SelectionBox field={framePlaneField(k)} spec={spec} change={change} />}
      {COMPONENTS.map(({ c, axis, label }) => (
        <MeasureField
          key={axis}
          label={label}
          number={{ type: 'moveOffset', entry: k, axis }}
          unit="length"
          range="any"
          value={entry.offset[c]}
          change={(value) => set(withComponent(entry, c, value))}
        />
      ))}
      <MeasureField
        label="freeform.radius"
        number={{ type: 'moveRadius', entry: k }}
        unit="factor"
        range="nonNegative"
        value={entry.radius}
        change={(radius) => set({ ...entry, radius })}
        invalid={failure === RADIUS_FAILURE}
      />
      <SelectionBox field={symmetricField(k)} spec={spec} change={change} />
      <CheckField label="freeform.enabled" checked={entry.enabled} change={(enabled) => set({ ...entry, enabled })} />
      {kept !== null && (
        <div className="pm-note">
          {t('freeform.kept', { n0: formatNumber(locale, Math.round(kept * PERCENT_PER_SHARE)) })}
        </div>
      )}
    </div>
  );
}

/** Properties of a section of the page. */
interface SectionProps {
  readonly spec: FreeformSpec;
  readonly failure: string | null;
  readonly change: (spec: FreeformSpec) => void;
}

/** Properties of the rows of the spans. */
interface SpansRowsProps extends SectionProps {
  /** The net of the one face the kernel reports; none before a report and with several faces. */
  readonly net: Revived<FreeformFaceView> | null;
}

/**
 * The rows of the spans: how they are given, then their numbers along U and V, or the tolerance with a note that the
 * net keeps its spans once entries move its control points.
 */
function SpansRows({ spec, failure, change, net }: SpansRowsProps) {
  const t = useTranslate();
  const { spans } = spec;
  const method = (
    <ChoiceField
      label="freeform.spansBy"
      value={spansMethod(spec)}
      options={SPANS_METHODS}
      change={(chosen) => change(withSpansMethod(spec, chosen, net))}
    />
  );
  if (!areFixed(spans)) {
    return (
      <>
        {method}
        <MeasureField
          label="freeform.tolerance"
          number={{ type: 'tolerance' }}
          unit="length"
          value={spans.tolerance}
          change={(tolerance) => change({ ...spec, spans: { tolerance } })}
          invalid={failure !== null && TOLERANCE_FAILURES.has(failure)}
        />
        {spec.edits.length > 0 && <div className="pm-note">{t('freeform.spansKept')}</div>}
      </>
    );
  }
  const [u, v] = spans;
  const invalid = failure !== null && SPANS_FAILURES.has(failure);
  return (
    <>
      {method}
      <WholeNumberField
        label="freeform.spansU"
        value={u}
        min={1}
        max={spec.degree[0] <= FREEFORM_ONE_SPAN_DEGREE ? 1 : FREEFORM_MAX_SPANS}
        change={(value) => change({ ...spec, spans: [value, v] })}
        invalid={invalid}
      />
      <WholeNumberField
        label="freeform.spansV"
        value={v}
        min={1}
        max={spec.degree[1] <= FREEFORM_ONE_SPAN_DEGREE ? 1 : FREEFORM_MAX_SPANS}
        change={(value) => change({ ...spec, spans: [u, value] })}
        invalid={invalid}
      />
    </>
  );
}

/** What the kernel reports of the net of a face: its spans, its control points and how far it lies from the face. */
function NetNote({ net, named }: { readonly net: Revived<FreeformFaceView>; readonly named: boolean }) {
  const t = useTranslate();
  const nameLabel = useNameLabel();
  const locale = useUi((state) => state.locale);
  const text = t('freeform.netFound', {
    n0: net.spans[0],
    n1: net.spans[1],
    n2: net.counts[0],
    n3: net.counts[1],
    n4: formatNumber(locale, net.deviation),
  });
  return <div className="pm-note">{named ? t('freeform.netOf', { o0: nameLabel(net.face), text }) : text}</div>;
}

/**
 * What the kernel reports of a cut: the vertices whose jump of the curvature it starts from, and the angle the nets
 * meet at where the new edge is not smooth, with whether it is sharp. Hovering it emphasizes the new edge.
 */
function CutNote({ cut }: { readonly cut: Revived<FreeformCutView> }) {
  const t = useTranslate();
  const nameLabel = useNameLabel();
  const { app } = useUiContext();
  const locale = useUi((state) => state.locale);
  const at = listText(locale, cut.vertices.map(nameLabel));
  return (
    <div
      className="pm-note"
      onPointerEnter={() => app.actions.setHover(cut.edge, true)}
      onPointerLeave={() => app.actions.setHover(null)}
    >
      {cut.angle === null
        ? t('freeform.cutSmooth', { text: at })
        : t(cut.sharp ? 'freeform.cutSharp' : 'freeform.cutTangent', { text: at, n0: formatNumber(locale, cut.angle) })}
    </div>
  );
}

/**
 * The rows of the splitting: whether a face is split where no single net follows its sides, and what the kernel
 * reports of it, per split face into how many it comes apart and per cut where.
 */
function SplitRows({ spec, change }: Omit<SectionProps, 'failure'>) {
  const t = useTranslate();
  const nameLabel = useNameLabel();
  const report = useAppState(freeformReportOf);
  return (
    <>
      <CheckField label="freeform.split" checked={spec.split} change={(split) => change({ ...spec, split })} />
      {splitFaces(report?.cuts ?? []).map(({ face, cuts }) => (
        <Fragment key={face}>
          <div className="pm-note">{t('freeform.splitInto', { o0: nameLabel(face), n0: cuts.length + 1 })}</div>
          {cuts.map((cut) => (
            <CutNote key={cut.edge} cut={cut} />
          ))}
        </Fragment>
      ))}
    </>
  );
}

/**
 * The section of the net: the degree along U and V, the spans (see `SpansRows`), what the kernel reports of the net of
 * every face, the splitting (see `SplitRows`) and the edge along which U runs.
 */
function NetRows({ spec, failure, change }: SectionProps) {
  const report = useAppState(freeformReportOf);
  const faces = report?.faces ?? [];
  const setDegree = (axis: 0 | 1, value: number) => {
    const degree: [number, number] = [spec.degree[0], spec.degree[1]];
    degree[axis] = value;
    change({ ...spec, degree });
  };
  return (
    <Section title="freeform.net" icon="freeform">
      <WholeNumberField
        label="freeform.degreeU"
        value={spec.degree[0]}
        min={FREEFORM_MIN_DEGREE}
        max={MAX_SPLINE_DEGREE}
        change={(value) => setDegree(0, value)}
        invalid={failure === DEGREE_FAILURE}
      />
      <WholeNumberField
        label="freeform.degreeV"
        value={spec.degree[1]}
        min={FREEFORM_MIN_DEGREE}
        max={MAX_SPLINE_DEGREE}
        change={(value) => setDegree(1, value)}
        invalid={failure === DEGREE_FAILURE}
      />
      <SpansRows spec={spec} failure={failure} change={change} net={faces.length === 1 ? (faces[0] ?? null) : null} />
      {faces.map((net) => (
        <NetNote key={net.face} net={net} named={faces.length > 1} />
      ))}
      <SplitRows spec={spec} change={change} />
      <SelectionBox field={DIRECTION} spec={spec} change={change} />
    </Section>
  );
}

/** The text of an edge that misses a level by a little; none for G0, whose gap the tolerance of the edge covers. */
const MISSED_TEXTS: Readonly<Record<ContinuityLevel, MessageKey | null>> = {
  G0: null,
  G1: 'freeform.missed.G1',
  G2: 'freeform.missed.G2',
  G3: 'freeform.missed.G3',
};

/**
 * What the page says of the levels an edge misses although the net is accepted, the lowest first: the text and the
 * value in the unit it is read in, degrees for the angle and percent for the shares of the curvature and of its rate.
 *
 * # Preconditions
 * None.
 */
export function missedNotes(
  edge: Revived<FreeformEdgeView>,
): readonly { readonly text: MessageKey; readonly value: number }[] {
  return edge.missed.flatMap(({ level, value }) => {
    const text = MISSED_TEXTS[level];
    return text === null ? [] : [{ text, value: displayValue(level === 'G1' ? 'angle' : 'percent', value) }];
  });
}

/** How far an edge misses the levels of its condition, a note per level (see `missedNotes`). */
function MissedNotes({ edge }: { readonly edge: Revived<FreeformEdgeView> }) {
  const t = useTranslate();
  const nameLabel = useNameLabel();
  const locale = useUi((state) => state.locale);
  return missedNotes(edge).map(({ text, value }) => (
    <div key={text} className="pm-note">
      {t(text, { o0: nameLabel(edge.edge), n0: formatNumber(locale, value) })}
    </div>
  ));
}

/**
 * The section of the edges: a row per edge of the chosen faces with its condition, once the kernel gives them, and
 * below them how far those edges are off that the net does not meet to the kernel's own measure. The rows stay where
 * the kernel cannot build the nets, so that the user can take back what it fails at; what an edge misses is only shown
 * of nets it built.
 */
function EdgeRows({ spec, change }: Omit<SectionProps, 'failure'>) {
  const t = useTranslate();
  const report = useAppState(freeformReportOf);
  const edges = useAppState(freeformEdgesOf);
  return (
    <Section title="freeform.edges" icon="freeform">
      {edges.map((edge) => (
        <EdgeRow key={edge.edge} spec={spec} edge={edge} change={change} />
      ))}
      {edges.map(({ edge }) => {
        const reported = reportedEdge(report, edge);
        return reported !== null && <MissedNotes key={edge} edge={reported} />;
      })}
      <div className="pm-note">{t('freeform.edgesHint')}</div>
    </Section>
  );
}

/**
 * The section of the entries: a row per entry and a hint; with several faces only the hint that entries move the
 * control points of one face, with a split one that its nets take no entries yet.
 */
function EntryRowsSection({ spec, failure, change }: SectionProps) {
  const t = useTranslate();
  const { app } = useUiContext();
  const report = useAppState(freeformReportOf);
  const face = report?.faces.length === 1 ? report.faces[0] : undefined;
  const hint = (report?.cuts.length ?? 0) > 0 ? 'freeform.editsSplit' : 'freeform.editsHint';
  // The section leaves the page with the hovered edge of a row, which then leaves it without an event.
  useEffect(() => () => app.actions.setHover(null), [app]);
  return (
    <Section title="freeform.edits" icon="freeform">
      <div className="pm-selhint">{t(spec.faces.length > 1 ? 'freeform.editsOneFace' : hint)}</div>
      {spec.edits.map((entry, k) => (
        <EntryRows
          // The entries have no identity but their position, by which the kernel numbers them too.
          // oxlint-disable-next-line react/no-array-index-key
          key={k}
          spec={spec}
          k={k}
          entry={entry}
          kept={face?.entries[k]?.kept ?? null}
          failure={failure}
          change={change}
        />
      ))}
    </Section>
  );
}

function FreeformPage({ spec, failure, change }: FeaturePageProps<'freeform'>) {
  return (
    <>
      <Section title="freeform.section" icon="freeform">
        <SelectionBox field={FACES} spec={spec} change={change} />
      </Section>
      <NetRows spec={spec} failure={failure} change={change} />
      <EdgeRows spec={spec} change={change} />
      <EntryRowsSection spec={spec} failure={failure} change={change} />
    </>
  );
}

/**
 * The selection fields of a Freeform: its faces, the edge along which U runs, and per entry the plane of its frame
 * where it has one and its mirror plane.
 */
function freeformFields(spec: FreeformSpec): readonly SelectionField<'freeform'>[] {
  return [
    FACES,
    DIRECTION,
    ...spec.edits.flatMap((entry, k) =>
      entry.frame.type === 'plane' ? [framePlaneField(k), symmetricField(k)] : [symmetricField(k)],
    ),
  ];
}

/** The faces a feature rebuilds: those of a Freeform. */
function rebuiltFaces(spec: Spec): readonly NameId[] {
  return spec.type === 'freeform' ? spec.faces : [];
}

/**
 * The Freeform whose net Edit Net opens: the one feature selected if it is one, or the last one in effect that rebuilt
 * the one face selected; none for another selection.
 *
 * # Preconditions
 * None.
 */
export function selectedFreeform(state: AppState): { readonly name: NameId; readonly spec: FreeformSpec } | null {
  const [name] = state.selection;
  if (name === undefined || state.selection.length !== 1) {
    return null;
  }
  const feature = selectedFeature(state)?.feature ?? lastReshaping(state, name, rebuiltFaces);
  return feature?.spec.type === 'freeform' ? { name: feature.name, spec: feature.spec } : null;
}

/** The Freeform feature in the registry, with the commands Freeform, Rebuild Face and Edit Net. */
export const FREEFORM_FEATURE: FeatureModule<'freeform'> = {
  kind: 'freeform',
  icon: 'freeform',
  label: 'token.Freeform',
  numbers: freeformNumbers,
  fields: freeformFields,
  previewable: freeformComplete,
  // A Freeform changes faces once one is picked.
  previewModes: true,
  kernelDecides: false,
  focus: (spec) => spec.faces,
  complete: freeformComplete,
  Page: FreeformPage,
  reshapes: { faces: rebuiltFaces, menu: ['editNet'] },
  // The offsets are dragged at the control points of the net in the 3D view, from the kernel's report.
  measures: null,
  markers: (state, spec) => edgeTags(state, spec),
  manipulator: null,
  commands: [
    command({
      id: 'freeform',
      icon: 'freeform',
      label: 'token.Freeform',
      tip: 'tip.freeform',
      enabled: inModel,
      run: ({ app, ui, state }) =>
        openPage(app, ui, FREEFORM_FEATURE, newFreeform(selectedFaces(state).slice(0, 1)), null),
    }),
    command({
      id: 'rebuildFace',
      icon: 'rebuildFace',
      label: 'freeform.rebuildFace',
      tip: 'tip.rebuildFace',
      enabled: inModel,
      run: ({ app, ui, state }) => openPage(app, ui, FREEFORM_FEATURE, newFreeform(selectedFaces(state)), null),
    }),
    command({
      id: 'editNet',
      icon: 'edit',
      label: 'command.editNet',
      tip: 'tip.editNet',
      enabled: (context) => inModel(context) && selectedFreeform(context.state) !== null,
      run({ app, ui, state }) {
        const selected = selectedFreeform(state);
        if (selected !== null) {
          openPage(app, ui, FREEFORM_FEATURE, selected.spec, selected.name);
        }
      },
    }),
  ],
  defaultPreview: fullPreview,
  toolbar: ['freeform', 'rebuildFace', 'editNet'],
  group: 'modify',
  tabs: ON_SURFACES_TAB,
  treeMenu: [],
  placement: null,
  open: null,
};
