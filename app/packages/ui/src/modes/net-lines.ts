// The lines of a net of control points: which nodes they join and how they are stroked over the model. Every net the 3D
// view shows (that of a Freeform, that of the X-Ray) is made of these lines, whatever marks and colours it has.
import { type ScreenPoint, strokeScreenPath } from '@purrametric/viewer/api';

/** The direction of the parameter plane a line of a net runs along: only its index in U, or only that in V, changes. */
export type NetAxis = 'u' | 'v';

/** A line of a net: the indices of its nodes in order, the one of row i along U and column j along V being i · n + j. */
export interface NetLine {
  readonly nodes: readonly number[];
  readonly axis: NetAxis;
}

/** The nodes `at` gives for 0 to `count` − 1, in a direction that runs `round` followed by the first again. */
function lineOf(axis: NetAxis, count: number, round: boolean, at: (k: number) => number): NetLine {
  const nodes = Array.from({ length: count }, (_, k) => at(k));
  return { axis, nodes: round ? [...nodes, at(0)] : nodes };
}

/**
 * The lines of a net of `counts` nodes along U and along V: per row the line along V, then per column the line along U.
 * A direction with one node has no lines along it, e.g. V of the polygon of a Curve. In a `periodic` direction, given
 * as U and V, every line returns to its first node.
 *
 * # Preconditions
 * The counts are whole and positive.
 *
 * # Cost
 * O(nodes).
 */
export function linesOf(
  counts: readonly [number, number],
  periodic: readonly [boolean, boolean] = [false, false],
): readonly NetLine[] {
  const [along, across] = counts;
  const [aroundU, aroundV] = periodic;
  return [
    ...(across < 2 ? [] : Array.from({ length: along }, (_, i) => lineOf('v', across, aroundV, (j) => i * across + j))),
    ...(along < 2 ? [] : Array.from({ length: across }, (_, j) => lineOf('u', along, aroundU, (i) => i * across + j))),
  ];
}

/**
 * Strokes `lines` through the positions `screens` of the nodes on the screen, with the style set on `context`; a node
 * without a position, behind the camera, breaks its lines (see `strokeScreenPath`).
 *
 * # Preconditions
 * None.
 *
 * # Cost
 * O(nodes of the lines).
 */
export function strokeNetLines(
  context: CanvasRenderingContext2D,
  lines: readonly NetLine[],
  screens: readonly (ScreenPoint | null)[],
): void {
  for (const line of lines) {
    strokeScreenPath(
      context,
      line.nodes.map((node) => screens[node] ?? null),
    );
  }
}
