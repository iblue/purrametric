// The geometric constraints the user adds to selected objects of the sketch: which kinds a selection allows, and the
// operations they make. Most add constraints; coincident points become one point instead, as entities that meet share
// a point, so that e.g. a circle whose centre is made coincident with the origin is built on the origin. Objects of the
// model before the sketch count by what they become in it (a vertex a point, an edge a line or a curve with a radius);
// an operation names them, and the kernel takes their reference geometry into the sketch. A constraint involves at
// least one object of the sketch, since geometry from outside is fixed.
import type { NameId } from '@purrametric/protocol';
import { named, type Op } from '@purrametric/store';

import { isElliptical, isRound, type OpConstraint, outsideKind, type SketchLookup } from './sketch-model';

/** The constraints the sketcher offers on a selection. */
export type ConstraintKind =
  | 'coincident'
  | 'horizontal'
  | 'vertical'
  | 'parallel'
  | 'perpendicular'
  | 'tangent'
  | 'equalLength'
  | 'equalRadius'
  | 'pointOnCurve'
  | 'midpoint'
  | 'concentric'
  | 'fix';

/** The constraint kinds, in the order the sketcher lists them. */
export const CONSTRAINT_KINDS: readonly ConstraintKind[] = [
  'coincident',
  'horizontal',
  'vertical',
  'parallel',
  'perpendicular',
  'tangent',
  'equalLength',
  'equalRadius',
  'pointOnCurve',
  'midpoint',
  'concentric',
  'fix',
];

/** A selection sorted by kind of object. */
interface Parts {
  readonly points: readonly NameId[];
  readonly lines: readonly NameId[];
  readonly rounds: readonly NameId[];
  /** Lines, circles and arcs. */
  readonly curves: readonly NameId[];
  /** Ellipses and arcs of them, on which a point can lie. */
  readonly ellipses: readonly NameId[];
  /** Whether the selection holds anything else (constraints, point entities, faces of the model). */
  readonly other: boolean;
  /** The objects of the selection that lie outside the sketch, in the model before it. */
  readonly outside: ReadonlySet<NameId>;
}

function parts(selection: readonly NameId[], lookup: SketchLookup): Parts {
  const points: NameId[] = [];
  const lines: NameId[] = [];
  const rounds: NameId[] = [];
  const ellipses: NameId[] = [];
  const outside = new Set<NameId>();
  let other = false;
  for (const name of selection) {
    const geometry = lookup.entity(name)?.geometry;
    const object = lookup.outside(name);
    const kind = object === null ? null : outsideKind(object);
    if (object !== null) {
      outside.add(name);
    }
    if (lookup.point(name) || kind === 'point') {
      points.push(name);
    } else if (geometry?.type === 'line' || kind === 'line') {
      lines.push(name);
    } else if ((geometry && isRound(geometry)) || kind === 'round') {
      rounds.push(name);
    } else if ((geometry && isElliptical(geometry)) || kind === 'ellipse') {
      ellipses.push(name);
    } else {
      other = true;
    }
  }
  return { points, lines, rounds, curves: [...lines, ...rounds], ellipses, other, outside };
}

/**
 * The operations of a kind on a selection, or none if the selection does not allow the kind, or holds only objects
 * outside the sketch:
 *
 * - coincident: two points, which become one (a point outside the sketch or the origin stays, else the first point);
 *   or a point and a circle or arc, whose centre becomes the point;
 * - horizontal, vertical: one or more lines of the sketch (each), or two points (e.g. a point and the origin: the
 *   point on an axis);
 * - parallel, perpendicular, equal length: two lines;
 * - tangent: two curves, at least one of them round;
 * - equal radius: two circles or arcs;
 * - point on curve: a point and a curve, an ellipse among them (which takes no other constraint);
 * - midpoint: a point and a line;
 * - concentric: two circles or arcs;
 * - fix: one or more points of the sketch (each), not the origin, which is fixed.
 *
 * # Cost
 * O(selection).
 */
export function constraintOps(kind: ConstraintKind, selection: readonly NameId[], lookup: SketchLookup): readonly Op[] {
  if (selection.every((name) => lookup.outside(name) !== null)) {
    return [];
  }
  if (kind === 'coincident') {
    return coincidence(selection, lookup);
  }
  return conditions(kind, selection, lookup).map((constraint): Op => ({ type: 'addConstraint', constraint }));
}

/** The points of a coincidence: two points, or a point and the centre of a circle or arc. */
function coincidence(selection: readonly NameId[], lookup: SketchLookup): readonly Op[] {
  const { points, rounds, other } = parts(selection, lookup);
  const [a, b] = points;
  const [round] = rounds;
  const geometry = round === undefined ? undefined : lookup.entity(round)?.geometry;
  const centre = geometry?.type === 'circle' || geometry?.type === 'arc' ? geometry.center : undefined;
  const pair =
    other || selection.length !== 2 || a === undefined
      ? null
      : b !== undefined
        ? ([a, b] as const)
        : centre !== undefined && centre !== a
          ? ([a, centre] as const)
          : null;
  if (pair === null) {
    return [];
  }
  // The kernel keeps the origin and a point from outside either way; naming it as kept says so.
  const held = (name: NameId) => name === lookup.origin || lookup.outside(name) !== null;
  const [keep, remove] = held(pair[1]) ? [pair[1], pair[0]] : pair;
  return [{ type: 'mergePoints', keep: named(keep), remove: named(remove) }];
}

/** The constraints of a kind that adds constraints on a selection. */
function conditions(
  kind: Exclude<ConstraintKind, 'coincident'>,
  selection: readonly NameId[],
  lookup: SketchLookup,
): readonly OpConstraint[] {
  const { points, lines, rounds, curves, ellipses, other, outside } = parts(selection, lookup);
  // An ellipse takes a point and nothing else.
  if (other || selection.length === 0 || (ellipses.length > 0 && kind !== 'pointOnCurve')) {
    return [];
  }
  const [lineA, lineB] = lines;
  const [point] = points;
  switch (kind) {
    case 'horizontal':
    case 'vertical':
      return lines.some((line) => outside.has(line)) ? [] : alignment(kind, points, lines);
    case 'parallel':
    case 'perpendicular':
    case 'equalLength':
      return lines.length === 2 && selection.length === 2 && lineA !== undefined && lineB !== undefined
        ? [{ type: kind, lineA: named(lineA), lineB: named(lineB) }]
        : [];
    case 'tangent': {
      const [curveA, curveB] = curves;
      return curves.length === 2 &&
        selection.length === 2 &&
        rounds.length > 0 &&
        curveA !== undefined &&
        curveB !== undefined
        ? [{ type: 'tangent', curveA: named(curveA), curveB: named(curveB) }]
        : [];
    }
    case 'equalRadius': {
      const [roundA, roundB] = rounds;
      return rounds.length === 2 && selection.length === 2 && roundA !== undefined && roundB !== undefined
        ? [{ type: 'equalRadius', a: named(roundA), b: named(roundB) }]
        : [];
    }
    case 'pointOnCurve': {
      const onto = [...curves, ...ellipses];
      const [curve] = onto;
      return points.length === 1 && onto.length === 1 && point !== undefined && curve !== undefined
        ? [{ type: 'pointOnCurve', point: named(point), curve: named(curve) }]
        : [];
    }
    case 'midpoint': {
      return points.length === 1 && lines.length === 1 && point !== undefined && lineA !== undefined
        ? [{ type: 'midpoint', point: named(point), line: named(lineA) }]
        : [];
    }
    case 'concentric': {
      const [roundA, roundB] = rounds;
      return rounds.length === 2 && selection.length === 2 && roundA !== undefined && roundB !== undefined
        ? [{ type: 'concentric', a: named(roundA), b: named(roundB) }]
        : [];
    }
    case 'fix':
      return points.length === selection.length &&
        !points.includes(lookup.origin) &&
        !points.some((fixed) => outside.has(fixed))
        ? points.map((fixed) => ({ type: 'fix', point: named(fixed) }))
        : [];
  }
}

function alignment(
  kind: 'horizontal' | 'vertical',
  points: readonly NameId[],
  lines: readonly NameId[],
): readonly OpConstraint[] {
  const [a, b] = points;
  if (points.length === 2 && lines.length === 0 && a !== undefined && b !== undefined) {
    return [{ type: kind === 'horizontal' ? 'horizontalPoints' : 'verticalPoints', a: named(a), b: named(b) }];
  }
  if (points.length === 0 && lines.length > 0) {
    return lines.map((line) => ({
      type: kind === 'horizontal' ? 'horizontalLine' : 'verticalLine',
      line: named(line),
    }));
  }
  return [];
}
