// The parameters of a Freeform and what the kernel reports of it, without a page or a view: a new Freeform, its numbers,
// the conditions of the edges with their targets, the entries (named moves), and the strokes of the handles with the
// layers the kernel sums them into. A stroke is what one drag or one press of a tool does to the net of a face; the
// kernel reports with every preview the layer that the layer and the strokes of a face add up to, which takes their
// place once the pointer is released (see `settled`), so that the parameters stay as long as one layer per face however
// long the user shapes. Which edges a face has, which conditions they have by default, which control points the held
// edges bind and where the nets lie the kernel reports as well; this only writes what the user chose.
import type {
  ContinuityLevel,
  FeatureParameter,
  FreeformCutView,
  FreeformEdgeChoiceView,
  FreeformEdgeSpec,
  FreeformEdgeView,
  FreeformEntrySpec,
  FreeformEvening,
  FreeformFaceView,
  FreeformFrame,
  FreeformLayerSpec,
  FreeformMotion,
  FreeformSpans,
  FreeformStrokeSpec,
  FreeformView,
  MissedLevelView,
  NameId,
  Revived,
} from '@purrametric/protocol';
import { type AppState, shownAnswer } from '@purrametric/store';

import { CONTINUITY_LEVELS } from '../evaluate/settings';
import type { SpecOf } from './feature-module';

/** The parameters of a Freeform. */
export type FreeformSpec = SpecOf<'freeform'>;

/** An entry of a Freeform as the parameters hold it: a move the user named by its numbers. */
export type Entry = Revived<FreeformEntrySpec>;

/** A stroke of a Freeform not yet summed into a layer. */
export type Stroke = Revived<FreeformStrokeSpec>;

/** The layer of a face of a Freeform. */
export type Layer = Revived<FreeformLayerSpec>;

/** The condition of an edge as the parameters hold it. */
export type EdgeSpec = Revived<FreeformEdgeSpec>;

/** An edge of a chosen face with its conditions, which the kernel gives whether or not it can build the net. */
export type EdgeChoice = Revived<FreeformEdgeChoiceView>;

/** An edge of a rebuilt face as the kernel reports it. */
export type EdgeView = Revived<FreeformEdgeView>;

/** What the kernel reports of the nets of a Freeform. */
export type FreeformReport = Revived<FreeformView>;

/** The net of a face as the kernel reports it. */
export type FaceNet = Revived<FreeformFaceView>;

/** The space of a net: its degree and its number of spans along U and V. */
export type NetSpace = Pick<FaceNet, 'degree' | 'spans'>;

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
export const ONE_SPAN: readonly [number, number] = [1, 1];

/** The lowest degree of a net: 1, bilinear. */
export const FREEFORM_MIN_DEGREE = 1;

/** The most spans of a net along a direction, as the kernel bounds them. */
export const FREEFORM_MAX_SPANS = 50;

/** The highest degree at which a net has a single span along a direction, as the kernel's knots require. */
export const FREEFORM_ONE_SPAN_DEGREE = 2;

/** The number of corners the user picks, if any: a net has four sides. */
export const FREEFORM_CORNERS = 4;

/** The tension that changes nothing: the derivative across the edge as long as the face has it. */
export const NEUTRAL_TENSION = 1;

/** The lowest tension a drag reaches: a twentieth, short of the rows falling onto each other, which folds the net. */
export const MIN_TENSION = 0.05;

/** The rows that follow an edge brought to a target by default: one, so that the step to the target is taken up twice. */
const ALIGNED_BLEND = 1;

/** The continuity of an edge brought to a target by default: tangent, what an aligned joint has at least. */
const ALIGNED_CONTINUITY: ContinuityLevel = 'G1';

/** By which the spans of a net grow when rows are added: twice, so that the finer net holds every shape the coarser has. */
const ROWS_FACTOR = 2;

/** The ways the spans of the nets are given: by their numbers, or by how far a net may lie from its face. */
export type SpansMethod = 'fixed' | 'tolerance';

/** The condition of an edge as the page offers it: free, or a level of continuity. */
export type Condition = 'free' | ContinuityLevel;

/** The conditions of an edge in the order a click on its tag steps through them. */
export const CONDITIONS: readonly Condition[] = ['free', ...CONTINUITY_LEVELS];

/** The index of a component of an offset: 0 for dx, 1 for dy, 2 for dz. */
export type Component = 0 | 1 | 2;

/** The components of an offset with the coordinate that names them on the wire. */
export const COMPONENT_AXES: readonly { readonly c: Component; readonly axis: 'x' | 'y' | 'z' }[] = [
  { c: 0, axis: 'x' },
  { c: 1, axis: 'y' },
  { c: 2, axis: 'z' },
];

/**
 * The parameters of a new Freeform of `faces`: nets of `FREEFORM_DEFAULT_DEGREE` within `FREEFORM_DEFAULT_TOLERANCE`,
 * the kernel's direction, every edge at its default, nothing moved, no face split: a net per face, which can be shaped.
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
    split: false,
  };
}

/**
 * Whether the parameters can make a Freeform as far as the page sees: a face, and either no picked corners or all four.
 * Whether the nets can be built and the edges kept is the kernel's decision.
 *
 * # Preconditions
 * None.
 */
export function freeformComplete({ faces, corners = [] }: FreeformSpec): boolean {
  return faces.length > 0 && (corners.length === 0 || corners.length === FREEFORM_CORNERS);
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

/** No edges: one list for every state without them, so that what reads them does not see a change. */
const NO_EDGES: readonly EdgeChoice[] = [];

/**
 * The edges of the faces of the open Freeform with their conditions, each once, in the order the page numbers them: as
 * the kernel gave them with its last answer, also where it could not build the nets. None before the first answer and
 * without a preview.
 *
 * # Preconditions
 * None.
 */
export function freeformEdgesOf(state: Pick<AppState, 'mode'>): readonly EdgeChoice[] {
  const { mode } = state;
  return (mode.kind === 'editFeature' ? shownAnswer(mode.draft.preview)?.freeformEdges : null) ?? NO_EDGES;
}

/**
 * Whether spans are given as numbers along U and V.
 *
 * # Preconditions
 * None.
 */
export function areFixed(spans: Revived<FreeformSpans>): spans is readonly [number, number] {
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
 * The parameters with the spans given by `method`: as they are if they are given so already; as numbers, the most along
 * U and along V of the nets `nets` the kernel found for the tolerance (so that the net of a single face stays as it is),
 * or `ONE_SPAN` without a report; within a tolerance, `FREEFORM_DEFAULT_TOLERANCE`.
 *
 * # Preconditions
 * None.
 */
export function withSpansMethod(spec: FreeformSpec, method: SpansMethod, nets: readonly NetSpace[]): FreeformSpec {
  if (spansMethod(spec) === method) {
    return spec;
  }
  return { ...spec, spans: method === 'fixed' ? mostSpans(nets) : { tolerance: FREEFORM_DEFAULT_TOLERANCE } };
}

/** The most spans of `nets` along U and along V; `ONE_SPAN` without a net. */
function mostSpans(nets: readonly NetSpace[]): [number, number] {
  return [
    Math.max(ONE_SPAN[0], ...nets.map(({ spans }) => spans[0])),
    Math.max(ONE_SPAN[1], ...nets.map(({ spans }) => spans[1])),
  ];
}

/**
 * The numbers of a Freeform: the tolerance of its nets where they have one, its softness, per condition of an edge the
 * tension and the fullness, and per entry the three components of its offset, then its falloff.
 *
 * # Preconditions
 * None.
 */
export function freeformNumbers(spec: FreeformSpec): readonly Revived<FeatureParameter>[] {
  const tolerance: readonly Revived<FeatureParameter>[] = areFixed(spec.spans) ? [] : [{ type: 'tolerance' }];
  return [
    ...tolerance,
    { type: 'softness' },
    ...spec.edges.flatMap((_, condition): Revived<FeatureParameter>[] => [
      { type: 'tension', condition },
      { type: 'fullness', condition },
    ]),
    ...spec.edits.flatMap((_, entry): Revived<FeatureParameter>[] => [
      ...COMPONENT_AXES.map(({ axis }): Revived<FeatureParameter> => ({ type: 'moveOffset', entry, axis })),
      { type: 'moveRadius', entry },
    ]),
  ];
}

/**
 * The parameters with the faces `faces`: what is moved on a face that stays goes with it to its new place in the list,
 * what is moved on one that leaves goes with it.
 *
 * # Preconditions
 * None.
 */
export function withFaces(spec: FreeformSpec, faces: readonly NameId[]): FreeformSpec {
  /** The place of the face at `at` in the new list; none if it left. */
  const moved = (at: number): number | null => {
    const name = spec.faces[at];
    const now = name === undefined ? -1 : faces.indexOf(name);
    return now < 0 ? null : now;
  };
  const kept = <T extends { readonly face?: number }>(items: readonly T[]): T[] =>
    items.flatMap((item) => {
      const face = moved(item.face ?? 0);
      return face === null ? [] : [Object.assign({}, item, { face })];
    });
  const strokes = (spec.strokes ?? []).flatMap((stroke): Stroke[] => {
    if (stroke.type !== 'move') {
      return kept([stroke]);
    }
    return kept([stroke.entry]).map((entry) => ({ type: stroke.type, entry }));
  });
  return {
    ...spec,
    faces: [...faces],
    edits: kept(spec.edits),
    layers: kept(spec.layers ?? []),
    strokes,
  };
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

/** How the control points picked are moved: the axes and the falloff. */
export interface MoveSettings {
  readonly frame: Revived<FreeformFrame>;
  /** How far the move reaches beyond the picked control points, in control points. */
  readonly falloff: number;
}

/**
 * A move of the control points `points` of the net `net` the kernel reported for the face at `face`, by no offset.
 *
 * # Preconditions
 * `face` is the index of the face of `net` in the parameters.
 */
export function newEntry(
  net: NetSpace,
  face: number,
  points: readonly NetPoint[],
  { frame, falloff }: MoveSettings,
): Entry {
  return {
    face,
    degree: [net.degree[0], net.degree[1]],
    spans: [net.spans[0], net.spans[1]],
    points: points.map(([i, j]) => [i, j]),
    frame,
    offset: [0, 0, 0],
    radius: falloff,
    symmetric: null,
    enabled: true,
  };
}

/** About what the control points picked are turned and scaled, and which axes count. */
export interface TransformSettings extends MoveSettings {
  /** The control point whose axes count where those of the frame differ from one to the next. */
  readonly at: NetPoint;
  /** The control point that is the centre; none for the middle of those picked. */
  readonly centre: NetPoint | null;
}

/**
 * The stroke that turns or scales the control points `points` of the net `net` the kernel reported for the face at
 * `face` by `motion`.
 *
 * # Preconditions
 * `face` is the index of the face of `net` in the parameters; there is a point.
 */
export function newTransform(
  net: NetSpace,
  face: number,
  points: readonly NetPoint[],
  { frame, falloff, at, centre }: TransformSettings,
  motion: Revived<FreeformMotion>,
): Stroke {
  return {
    type: 'transform',
    face,
    degree: [net.degree[0], net.degree[1]],
    spans: [net.spans[0], net.spans[1]],
    points: points.map(([i, j]) => [i, j]),
    frame,
    at,
    centre,
    radius: falloff,
    motion,
  };
}

/**
 * The parameters with `stroke` as the last thing done to the net.
 *
 * # Preconditions
 * None.
 */
export function withStroke(spec: FreeformSpec, stroke: Stroke): FreeformSpec {
  return { ...spec, strokes: [...(spec.strokes ?? []), stroke] };
}

/**
 * The stroke that brings the control points `points` of the net `net` the kernel reported for the face at `face` by
 * `share` of the way to where the net runs evenly between the others.
 *
 * # Preconditions
 * `face` is the index of the face of `net` in the parameters; `share` lies between 0 and 1.
 */
export function evening(
  net: NetSpace,
  face: number,
  points: readonly NetPoint[],
  part: FreeformEvening,
  share: number,
): Stroke {
  return {
    type: 'even',
    face,
    degree: [net.degree[0], net.degree[1]],
    spans: [net.spans[0], net.spans[1]],
    points: points.map(([i, j]) => [i, j]),
    part,
    share,
  };
}

/**
 * Whether anything of the parameters was shaped by hand: whether a face has a layer or a stroke.
 *
 * # Preconditions
 * None.
 */
export function isShaped({ layers = [], strokes = [] }: FreeformSpec): boolean {
  return layers.length > 0 || strokes.length > 0;
}

/**
 * The parameters without anything shaped by hand; the entries stay.
 *
 * # Preconditions
 * None.
 */
export function withoutShaping(spec: FreeformSpec): FreeformSpec {
  return { ...spec, layers: [], strokes: [] };
}

/**
 * The parameters with the layers the kernel reported for them in place of their layers and strokes, which give the same
 * nets; none while there is no stroke.
 *
 * # Preconditions
 * `report` is the kernel's for `spec`.
 */
export function settled(spec: FreeformSpec, report: FreeformReport): FreeformSpec | null {
  if ((spec.strokes ?? []).length === 0) {
    return null;
  }
  return { ...spec, layers: report.faces.flatMap(({ layer }) => (layer === null ? [] : [layer])), strokes: [] };
}

/**
 * The parameters with twice the spans in both directions, which gives more rows to shape by without changing the shape:
 * twice the numbers given, or twice the most of the nets `nets` the kernel found for a tolerance. None where the degree
 * allows one span only or there are too many, and for a tolerance without a net.
 *
 * # Preconditions
 * None.
 */
export function withMoreRows(spec: FreeformSpec, nets: readonly NetSpace[]): FreeformSpec | null {
  if (!areFixed(spec.spans) && nets.length === 0) {
    return null;
  }
  const now = areFixed(spec.spans) ? spec.spans : mostSpans(nets);
  const finer = (axis: 0 | 1) =>
    spec.degree[axis] <= FREEFORM_ONE_SPAN_DEGREE ? now[axis] : Math.min(now[axis] * ROWS_FACTOR, FREEFORM_MAX_SPANS);
  const [u, v] = [finer(0), finer(1)];
  return u === now[0] && v === now[1] ? null : { ...spec, spans: [u, v] };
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
export function reportedEdge(report: FreeformReport | null, edge: NameId): EdgeView | null {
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
 * The index of what the parameters ask for edge `edge`; none where they leave it to the kernel.
 *
 * # Preconditions
 * None.
 */
export function conditionIndex(spec: FreeformSpec, edge: NameId): number | null {
  const at = spec.edges.findIndex((asked) => asked.edge === edge);
  return at < 0 ? null : at;
}

/**
 * The condition of edge `edge` of a chosen face: the one the parameters ask for it, else the one the kernel used, its
 * default.
 *
 * # Preconditions
 * None.
 */
export function conditionOf(spec: FreeformSpec, edge: Pick<EdgeView, 'edge' | 'used'>): Condition {
  const asked = spec.edges.find((e) => e.edge === edge.edge);
  return pageCondition(asked === undefined ? edge.used : asked.condition);
}

/**
 * The parameters with what they ask for edge `edge` changed by `change`, from the condition `used` if they asked nothing
 * yet. The others keep their places, by which the kernel numbers them.
 *
 * # Preconditions
 * None.
 */
export function withEdge(
  spec: FreeformSpec,
  { edge, used }: Pick<EdgeView, 'edge' | 'used'>,
  change: Partial<Omit<EdgeSpec, 'edge'>>,
): FreeformSpec {
  const at = conditionIndex(spec, edge);
  return {
    ...spec,
    edges:
      at === null
        ? [...spec.edges, { edge, condition: used, ...change }]
        : spec.edges.map((asked, k) => (k === at ? { ...asked, ...change } : asked)),
  };
}

/**
 * The parameters with edge `edge` asked for `condition`; the other edges stay.
 *
 * # Preconditions
 * None.
 */
export function withCondition(
  spec: FreeformSpec,
  edge: Pick<EdgeView, 'edge' | 'used'>,
  condition: Condition,
): FreeformSpec {
  return withEdge(spec, edge, { condition: wireCondition(condition) });
}

/**
 * What the parameters ask for an edge about to be brought to another one: tangent, with one row behind it that follows,
 * the target still to be picked.
 *
 * # Preconditions
 * None.
 */
export function aligned(spec: FreeformSpec, edge: NameId): FreeformSpec {
  return withEdge(spec, { edge, used: null }, { condition: ALIGNED_CONTINUITY, blend: ALIGNED_BLEND });
}

/**
 * The parameters with edge `edge` left where it lies: free, without a target and without rows that follow it.
 *
 * # Preconditions
 * None.
 */
export function withoutTarget(spec: FreeformSpec, edge: NameId): FreeformSpec {
  return {
    ...spec,
    edges: spec.edges.map((asked) => (asked.edge === edge ? { edge, condition: null } : asked)),
  };
}

/**
 * Whether an edge is brought to another one or is about to be (see `aligned`).
 *
 * # Preconditions
 * None.
 */
export function isAligned({ target, blend = 0 }: EdgeSpec): boolean {
  return target !== undefined || blend > 0;
}

/**
 * The conditions an edge may take: free only on an open edge, which the kernel reports by its default free; every
 * level of continuity on every edge.
 *
 * # Preconditions
 * None.
 */
export function conditionsOf(edge: Pick<EdgeView, 'default'>): readonly Condition[] {
  return edge.default === null ? CONDITIONS : CONTINUITY_LEVELS;
}

/**
 * The condition after `condition` among those `edge` may take, after the last the first again: what a click on the
 * tag of an edge makes of its condition.
 *
 * # Preconditions
 * None.
 */
export function nextCondition(edge: Pick<EdgeView, 'default'>, condition: Condition): Condition {
  const options = conditionsOf(edge);
  return options[(options.indexOf(condition) + 1) % options.length] ?? condition;
}

/**
 * The lowest level of its condition an edge misses, with how far; none where it holds.
 *
 * # Preconditions
 * None.
 */
export function missOf({ missed }: Pick<EdgeView, 'missed'>): Revived<MissedLevelView> | null {
  return missed[0] ?? null;
}

/**
 * The next edge along which the first direction of the net with the edges `edges` could run: one on the side after the
 * one it runs along now, that of `direction` or without one the side 0, so that the net turns by a quarter. None for a
 * net without edges on that side.
 *
 * # Preconditions
 * None.
 */
export function turnedDirection(
  edges: readonly Pick<EdgeView, 'edge' | 'side'>[],
  direction: NameId | null,
): NameId | null {
  const now = edges.find((edge) => edge.edge === direction)?.side ?? 0;
  // The first direction runs along the sides 0 and 2, across the sides 1 and 3.
  return edges.find((edge) => edge.side !== null && edge.side % 2 !== now % 2)?.edge ?? null;
}
