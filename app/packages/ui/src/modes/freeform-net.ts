// The nets of the open Freeform page as things on the screen: which control points a drag moves and which slide or stay,
// the lines through them, and what lies under the pointer. A net has a row of control points along each of its sides; an
// edge held with G0 binds the first row counted from its side, one with G1 to G3 the first two to four. A bound control
// point does not move freely, but the second row slides along the derivative across the edge, which is the tension of
// the edge, and the third along the same direction, which is its fullness (see `Role`). The kernel says which control
// points are bound, on which side an edge lies and what it is held with; this only counts rows and measures on the
// screen.
import type { ContinuityLevel, NameId } from '@purrametric/protocol';
import type { AppState } from '@purrametric/store';
import { nearestOnScreen, type ScreenPoint } from '@purrametric/viewer/api';

import {
  type EdgeView,
  type FaceNet,
  type FreeformReport,
  freeformReportOf,
  type FreeformSpec,
  type MoveSettings,
  type NetPoint,
} from '../features/freeform';
import { KNOB_HIT_PX } from './knob';
import { distanceToSegment, type ManipulatorFrame, type Projection, type Vec, WORLD_FRAME_AXES } from './manipulator';

/** How far from a line of a net the pointer takes it, in CSS pixels: less than a knob, so that a knob on it goes first. */
export const LINE_HIT_PX = 6;

/** The nets of the open page with the parameters they belong to. */
export interface PageNets {
  readonly spec: FreeformSpec;
  readonly report: FreeformReport;
}

/** The control points picked: nodes of the net of one face. */
export interface PickedPoints {
  readonly face: NameId;
  /** Indices of the nodes of its net, each once. */
  readonly nodes: readonly number[];
}

/**
 * The nets of the open Freeform page as the kernel reported them with the preview shown (or the one still in view
 * while the next is pending), with the parameters of the draft.
 *
 * # Preconditions
 * None; without a Freeform's page, a preview or where it fails, none.
 */
export function pageNets(state: Pick<AppState, 'mode'>): PageNets | null {
  const { mode } = state;
  if (mode.kind !== 'editFeature' || mode.draft.spec.type !== 'freeform') {
    return null;
  }
  const report = freeformReportOf(state);
  return report === null ? null : { spec: mode.draft.spec, report };
}

/**
 * The index of the face of `net` among the faces of the parameters, by which strokes and entries name it; none for a
 * net of a report that has other faces than the parameters now.
 *
 * # Preconditions
 * None.
 */
export function faceIndex(found: PageNets, net: FaceNet): number | null {
  const at = found.report.faces.indexOf(net);
  return at >= 0 && found.report.faces.length === found.spec.faces.length ? at : null;
}

/**
 * The control point of `net` at the index `node` of its nodes, by its row along U and its column along V.
 *
 * # Preconditions
 * `node` is an index of a node of `net`.
 */
export function netPoint(net: Pick<FaceNet, 'counts'>, node: number): NetPoint {
  const across = net.counts[1];
  return [Math.floor(node / across), node % across];
}

/**
 * The row of a control point counted inward from a side of its net, 0 on the side itself: side 0 is the column 0 of V,
 * 1 the last row along U, 2 the last column, 3 the row 0 (as the kernel reports the side of an edge).
 *
 * # Preconditions
 * `side` is one of 0 to 3.
 */
export function rowFrom(side: number, [i, j]: NetPoint, [along, across]: FaceNet['counts']): number {
  return [j, along - 1 - i, across - 1 - j, i][side] ?? 0;
}

/** The node one row nearer to the side `side` than `node`; none for one on the side. */
function outward(net: Pick<FaceNet, 'counts'>, side: number, node: number): number | null {
  const [i, j] = netPoint(net, node);
  const [along, across] = net.counts;
  const step: NetPoint | undefined = (
    [
      [0, -1],
      [1, 0],
      [0, 1],
      [-1, 0],
    ] as const
  )[side];
  if (step === undefined) {
    return null;
  }
  const [next, column] = [i + step[0], j + step[1]];
  return next < 0 || next >= along || column < 0 || column >= across ? null : next * across + column;
}

/** The rows a level of continuity binds beyond the first: the order of the derivative it holds. */
const BOUND_ORDER: Readonly<Record<ContinuityLevel, number>> = { G0: 0, G1: 1, G2: 2, G3: 3 };

/** What a slide of a bound control point sets on the edges of its side. */
export type SlideKind = 'tension' | 'fullness';

/**
 * What a control point does: a free one moves where the user drags it; one of the second or third row of a held side
 * slides along the derivative across the edges of the side; another bound one stays where the edge holds it.
 */
export type Role =
  | { readonly kind: 'free' }
  | {
      readonly kind: 'slide';
      readonly sets: SlideKind;
      /** The edges of the side it lies behind, held so that they bind it. */
      readonly edges: readonly EdgeView[];
      /** The nodes of the first two rows at its place along the side: the derivative across runs from one to the other. */
      readonly arm: readonly [number, number];
    }
  | { readonly kind: 'held' };

/**
 * What the control point `node` of `net` does. Where the rows of two sides cross, the nearer side decides.
 *
 * # Preconditions
 * `node` is an index of a node of `net`.
 */
export function roleOf(net: FaceNet, node: number): Role {
  if (net.bound[node] !== true) {
    return { kind: 'free' };
  }
  const point = netPoint(net, node);
  const holding = net.edges.flatMap((edge) => {
    if (edge.side === null || edge.used === null) {
      return [];
    }
    const row = rowFrom(edge.side, point, net.counts);
    return row <= BOUND_ORDER[edge.used] ? [{ edge, side: edge.side, row }] : [];
  });
  const nearest = holding.toSorted((a, b) => a.row - b.row)[0];
  if (nearest === undefined || nearest.row === 0 || nearest.row > 2) {
    return { kind: 'held' };
  }
  const { side, row } = nearest;
  const edges = holding.filter((h) => h.side === side).map((h) => h.edge);
  const second = row === 1 ? node : outward(net, side, node);
  const first = second === null ? null : outward(net, side, second);
  return first === null || second === null
    ? { kind: 'held' }
    : { kind: 'slide', sets: row === 1 ? 'tension' : 'fullness', edges, arm: [first, second] };
}

/** A line of a net: a row along U or a column along V, by its nodes in order. */
export interface NetLine {
  readonly nodes: readonly number[];
}

/**
 * The rows and the columns of a net.
 *
 * # Preconditions
 * None.
 */
export function linesOf({ counts: [along, across] }: Pick<FaceNet, 'counts'>): readonly NetLine[] {
  return [
    ...Array.from({ length: along }, (_, i) => ({ nodes: Array.from({ length: across }, (__, j) => i * across + j) })),
    ...Array.from({ length: across }, (_, j) => ({ nodes: Array.from({ length: along }, (__, i) => i * across + j) })),
  ];
}

/**
 * The nodes among `nodes` a drag moves: the free ones.
 *
 * # Preconditions
 * None.
 */
export function freeOf(net: Pick<FaceNet, 'bound'>, nodes: readonly number[]): readonly number[] {
  return nodes.filter((node) => net.bound[node] !== true);
}

/**
 * What is picked after `nodes` of the net of `face` were clicked or boxed with `before` picked: they alone, or with the
 * modifier that extends a selection (`toggle`) those before with them, or without them if all of them were picked. A
 * pick on another face begins anew, as one stroke moves the net of one face.
 *
 * # Preconditions
 * None.
 */
export function pickedAfter(
  before: PickedPoints | null,
  face: NameId,
  nodes: readonly number[],
  toggle: boolean,
): PickedPoints | null {
  const held = toggle && before?.face === face ? before.nodes : [];
  const next = nodes.every((node) => held.includes(node))
    ? held.filter((node) => !nodes.includes(node))
    : [...held, ...nodes.filter((node) => !held.includes(node))];
  return next.length === 0 ? null : { face, nodes: next };
}

/** What of the nets lies under the pointer: a control point, or a line whose free control points a click picks. */
export type NetHit =
  | { readonly kind: 'node'; readonly net: FaceNet; readonly node: number }
  | { readonly kind: 'line'; readonly net: FaceNet; readonly line: NetLine };

/**
 * What of the nets lies under the pointer at `screen`: the nearest control point that moves or slides within
 * `KNOB_HIT_PX`, of several at one place a free one first; else the nearest line with a free control point within
 * `LINE_HIT_PX`; none if none.
 *
 * # Preconditions
 * None.
 *
 * # Cost
 * A projection per control point.
 */
export function netHitAt(project: Projection, report: FreeformReport, screen: ScreenPoint): NetHit | null {
  const nodes = report.faces
    .flatMap((net) => net.nodes.map((at, node) => ({ net, node, at, role: roleOf(net, node).kind })))
    .filter(({ role }) => role !== 'held')
    .toSorted((a, b) => Number(a.role !== 'free') - Number(b.role !== 'free'));
  const node = nearestOnScreen(nodes, screen, KNOB_HIT_PX, ({ at }) => project(at))?.item;
  if (node !== undefined) {
    return { kind: 'node', net: node.net, node: node.node };
  }
  let nearest: { readonly hit: NetHit; readonly distance: number } | null = null;
  for (const net of report.faces) {
    const places = net.nodes.map(project);
    for (const line of linesOf(net)) {
      if (freeOf(net, line.nodes).length === 0) {
        continue;
      }
      for (let k = 0; k + 1 < line.nodes.length; k += 1) {
        const [a, b] = [places[line.nodes[k] ?? -1], places[line.nodes[k + 1] ?? -1]];
        const distance = a == null || b == null ? Infinity : distanceToSegment(screen, a, b);
        if (distance <= LINE_HIT_PX && (nearest === null || distance < nearest.distance)) {
          nearest = { hit: { kind: 'line', net, line }, distance };
        }
      }
    }
  }
  return nearest?.hit ?? null;
}

/**
 * Whether two hits are the same: the same control point or line of the net of the same face.
 *
 * # Preconditions
 * None.
 */
export function sameHit(a: NetHit | null, b: NetHit | null): boolean {
  if (a === null || b === null) {
    return a === b;
  }
  if (a.net.face !== b.net.face) {
    return false;
  }
  return a.kind === 'node'
    ? b.kind === 'node' && a.node === b.node
    : b.kind === 'line' && a.line.nodes.join() === b.line.nodes.join();
}

/** A rectangle on the screen between two corners. */
export interface PickBox {
  readonly from: ScreenPoint;
  readonly to: ScreenPoint;
}

/**
 * The free control points inside a box on the screen, of the net with the most of them (the first of equal ones); none
 * for an empty box.
 *
 * # Preconditions
 * None.
 */
export function boxed(project: Projection, report: FreeformReport, { from, to }: PickBox): PickedPoints | null {
  const [left, right] = [Math.min(from.x, to.x), Math.max(from.x, to.x)];
  const [top, bottom] = [Math.min(from.y, to.y), Math.max(from.y, to.y)];
  let most: PickedPoints | null = null;
  for (const net of report.faces) {
    const inside = net.nodes.flatMap((at, node) => {
      const seen = net.bound[node] === true ? null : project(at);
      return seen !== null && seen.x >= left && seen.x <= right && seen.y >= top && seen.y <= bottom ? [node] : [];
    });
    if (inside.length > (most?.nodes.length ?? 0)) {
      most = { face: net.face, nodes: inside };
    }
  }
  return most;
}

/**
 * The net of the face the picked control points lie on, and its picked nodes; none for no pick, a face without a net, or
 * nodes the net no longer has.
 *
 * # Preconditions
 * None.
 */
export function pickedNet(report: FreeformReport, picked: PickedPoints | null): FaceNet | null {
  const net = picked === null ? undefined : report.faces.find((face) => face.face === picked.face);
  return net !== undefined && picked !== null && picked.nodes.every((node) => node < net.nodes.length) ? net : null;
}

/** The middle of the control points `nodes` of `net`; none for none. */
function middleOf(net: FaceNet, nodes: readonly number[]): Vec | null {
  const points = nodes.flatMap((node) => {
    const at = net.nodes[node];
    return at === undefined ? [] : [at];
  });
  if (points.length === 0) {
    return null;
  }
  const sum = points.reduce<[number, number, number]>((s, p) => [s[0] + p[0], s[1] + p[1], s[2] + p[2]], [0, 0, 0]);
  return [sum[0] / points.length, sum[1] / points.length, sum[2] / points.length];
}

/**
 * The frame of the manipulator at the control points `nodes` of `net`: at their middle, in the axes of the world, or
 * those of the surface as the kernel reports them at the first of them: along U, across it, along the outward normal.
 * Each control point then moves in the axes of its own place. None for no control point.
 *
 * # Preconditions
 * None.
 */
export function netFrame(
  net: FaceNet,
  nodes: readonly number[],
  frame: MoveSettings['frame'],
): ManipulatorFrame | null {
  const origin = middleOf(net, nodes);
  const [first] = nodes;
  if (origin === null || first === undefined) {
    return null;
  }
  return { origin, axes: (frame === 'surface' ? net.frames[first] : undefined) ?? WORLD_FRAME_AXES };
}
