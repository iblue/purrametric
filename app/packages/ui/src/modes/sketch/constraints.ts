// The geometric constraints the user adds to selected objects of the sketch: which kinds a selection allows, and the
// operations they make. Most add constraints; coincident points become one point instead, as entities that meet share
// a point, so that e.g. a circle whose centre is made coincident with the origin is built on the origin. Objects of the
// model before the sketch count by what they become in it (a vertex or a point of an earlier sketch a point, an edge a
// line or a curve with a radius); an operation names them, and the kernel takes their reference geometry into the
// sketch. A constraint involves at least one object that can move: not the model, what the sketch took from it, or the
// origin alone, between which a constraint holds or not whatever the solver does.
import type { NameId } from '@purrametric/protocol';
import { named, type Op } from '@purrametric/store';

import {
  commonPoint,
  hasCenterOutside,
  hasRelation,
  hasTwoEnds,
  isElliptical,
  isFixed,
  isLeg,
  isLinkedParallel,
  isPlane,
  isRound,
  isSpline,
  type OpConstraint,
  outsideKind,
  sharedEnd,
  type SketchLookup,
  type ViewGeometry,
} from './sketch-model';

/** The constraints the sketcher offers on a selection. */
export type ConstraintKind =
  | 'coincident'
  | 'horizontal'
  | 'vertical'
  | 'depth'
  | 'parallel'
  | 'perpendicular'
  | 'collinear'
  | 'tangent'
  | 'curvatureContinuous'
  | 'g3'
  | 'equalLength'
  | 'equalRadius'
  | 'pointOnCurve'
  | 'pierce'
  | 'midpoint'
  | 'symmetric'
  | 'concentric'
  | 'onPlane'
  | 'fix';

/** The constraint kinds that exist only in a planar sketch: the pierce point, where a curve meets its plane. */
export const PLANAR_CONSTRAINTS: ReadonlySet<ConstraintKind> = new Set(['pierce']);

/**
 * The constraint kinds that exist only in a 3D sketch: along the z axis, which a planar sketch has not, and on a plane,
 * which in a planar sketch is its own.
 */
export const SPATIAL_CONSTRAINTS: ReadonlySet<ConstraintKind> = new Set(['depth', 'onPlane']);

/** The constraint kinds, in the order the sketcher lists them. */
export const CONSTRAINT_KINDS: readonly ConstraintKind[] = [
  'coincident',
  'horizontal',
  'vertical',
  'depth',
  'parallel',
  'perpendicular',
  'collinear',
  'tangent',
  'curvatureContinuous',
  'g3',
  'equalLength',
  'equalRadius',
  'pointOnCurve',
  'pierce',
  'midpoint',
  'symmetric',
  'concentric',
  'onPlane',
  'fix',
];

/** A selection sorted by kind of object. */
interface Parts {
  readonly points: readonly NameId[];
  readonly lines: readonly NameId[];
  readonly rounds: readonly NameId[];
  /** Lines, circles and arcs. */
  readonly curves: readonly NameId[];
  /**
   * The curves that take nothing but a point on them, wherever they run: ellipses, arcs of them, conics and splines.
   * What a conic or a spline takes at its ends is told apart from this (see `smoothAtEnd`, `atSplineEnd`).
   */
  readonly pointOnly: readonly NameId[];
  /**
   * The curves the sketch has as they are (fixed curves), of the sketch or outside it (see `outsideKind`): they
   * take a point on them and, with two ends, a point in their middle.
   */
  readonly fixedCurves: readonly NameId[];
  /** The planes that take points and lines on them (see `isPlane`). */
  readonly planes: readonly NameId[];
  /** Whether the selection holds anything else (constraints, point entities, faces of the model that are no plane). */
  readonly other: boolean;
  /** The objects of the selection that cannot move (see `isFixed`). */
  readonly fixed: ReadonlySet<NameId>;
}

function parts(selection: readonly NameId[], lookup: SketchLookup): Parts {
  const points: NameId[] = [];
  const lines: NameId[] = [];
  const rounds: NameId[] = [];
  const pointOnly: NameId[] = [];
  const fixedCurves: NameId[] = [];
  const planes: NameId[] = [];
  const fixed = new Set<NameId>();
  let other = false;
  for (const name of selection) {
    const geometry = lookup.entity(name)?.geometry;
    const kind = outsideKind(name, lookup);
    if (isFixed(name, lookup)) {
      fixed.add(name);
    }
    if (isPlane(name, lookup)) {
      planes.push(name);
    } else if (lookup.point(name) || kind === 'point') {
      points.push(name);
    } else if (geometry?.type === 'line' || kind === 'line') {
      lines.push(name);
    } else if ((geometry && isRound(geometry)) || kind === 'round') {
      rounds.push(name);
    } else if (isLinkedParallel(name, lookup)) {
      pointOnly.push(name);
    } else if (geometry?.type === 'fixedCurve' || kind === 'fixedCurve') {
      fixedCurves.push(name);
    } else if (
      (geometry && (isElliptical(geometry) || geometry.type === 'conic' || isSpline(geometry))) ||
      kind === 'ellipse'
    ) {
      pointOnly.push(name);
    } else {
      other = true;
    }
  }
  return { points, lines, rounds, curves: [...lines, ...rounds], pointOnly, fixedCurves, planes, other, fixed };
}

/**
 * The operations of a kind on a selection, or none if the selection does not allow the kind, or holds only objects that
 * cannot move (see `isFixed`):
 *
 * - coincident: two or more points, which become one (the point that cannot move stays, else the first point); or a point
 *   and a circle or an arc of the sketch, or a circle, an ellipse or an arc outside it however it is seen (see
 *   `hasCenterOutside`), whose centre and the point become one;
 * - horizontal, vertical: one or more lines that can move (each), or two or more points, all level with one of them
 *   (e.g. a point and the origin: the point on an axis);
 * - parallel, collinear, equal length: two or more lines, each related to one of them;
 * - perpendicular: two lines; or a line and one or more circles or arcs, through the centre of each of which it then
 *   runs, in a 3D sketch across the tangent of each arc that shares an end with it (see `isArcApart`); or a line and a
 *   curve of the sketch that has a direction where the two meet (see `acrossAtEnd`): a fixed curve at a point the
 *   sketch puts on both, a conic at an end of it on the line, a spline by control points at an end they share; or an
 *   open spline through points with the curve it ends on (see `atSplineEnd`);
 * - tangent: two curves, at least one of them round, in a 3D sketch an arc only with a curve that shares an end with it
 *   (see `isArcApart`); or two curves of the sketch that are tangent at a point of both
 *   (see `smoothAtEnd`): a spline by control points with a curve that continues it at an end they share, a fixed curve
 *   with a line or an arc at a point the sketch puts on both, never two fixed curves, which both come from the model;
 *   a conic at an end of it that lies on a line, a circle, an arc, a fixed curve or another conic; or an open spline
 *   through points with the curve it ends on (see `atSplineEnd`);
 * - curvature continuous (G2), G3: two curves of the sketch at an end they share, two lines, two arcs, or a spline by
 *   control points with any curve that continues there (see `continuesAtEnd`); G3 includes G2,
 *   and G2 includes tangency, so the user picks one level;
 * - equal radius, concentric: two or more circles or arcs, each related to one of them;
 * - point on curve: one or more points and a curve of any kind, an ellipse, a conic, a spline or a fixed curve among
 *   them, of the sketch or outside it, each point on the curve, where the curve or every point can move;
 * - pierce: a point of the sketch and one curve outside it of any kind (an edge, a curve of an earlier sketch, a
 *   construction curve), which becomes the point where the curve pierces the plane of the sketch (the kernel takes the
 *   nearest, and refuses a curve that pierces it nowhere);
 * - midpoint: a point and a curve that can have a middle, where it halves its length (see `hasMiddle`): a line, an arc
 *   or a fixed curve with two ends;
 * - symmetric: two points and a line, the points mirror images of each other at the straight line through it;
 * - on plane: one or more points and lines that can move, and one plane (a plane of the frame of a 3D sketch, a
 *   construction plane or a planar face of the model), each point and line on it;
 * - fix: one or more points that can move (each).
 *
 * A kind that relates more than two objects relates each to the same one, the pivot (see `pivotPairs`), so that `n`
 * objects take `n − 1` constraints: the fewest that make them all alike, and none of them redundant. A constraint the
 * sketch has already is left out, so that a kind that would add nothing new is not offered. The freeform parallel in an
 * offset of curves of the sketch takes points on it alone (see `isLinkedParallel`).
 *
 * # Cost
 * O(selection · (constraints + derivations + entities + points)).
 */
export function constraintOps(kind: ConstraintKind, selection: readonly NameId[], lookup: SketchLookup): readonly Op[] {
  if (selection.every((name) => isFixed(name, lookup))) {
    return [];
  }
  if (kind !== 'pointOnCurve' && selection.some((name) => isLinkedParallel(name, lookup))) {
    return [];
  }
  if (kind === 'coincident') {
    return coincidence(selection, lookup);
  }
  if (kind === 'pierce') {
    return piercing(selection, lookup);
  }
  if (kind === 'curvatureContinuous' || kind === 'g3') {
    return added(smoothAtEnd(kind, selection, lookup), lookup);
  }
  const general = conditions(kind, selection, lookup);
  if (kind !== 'tangent' && kind !== 'perpendicular') {
    return added(general, lookup);
  }
  if (isArcApart(selection, lookup)) {
    return [];
  }
  // A relation of direction with round curves is general, one at an end applies to the curves that have their tangent
  // only there, and a spline through points takes one at its end: no two of them hold for one selection.
  const atCommonEnd = kind === 'tangent' ? smoothAtEnd(kind, selection, lookup) : acrossAtEnd(selection, lookup);
  return added([...general, ...atCommonEnd, ...atSplineEnd(kind, selection, lookup)], lookup);
}

/**
 * Whether a selection is an arc of a 3D sketch and another curve of it that shares no end with it. In space curves that
 * do not meet have no plane in common in which one could touch the other, so the kernel takes the tangency of an arc,
 * and a line across one, only at an end of both. A fixed curve is none of these: its tangent is taken at any point the
 * sketch puts on both.
 */
function isArcApart(selection: readonly NameId[], lookup: SketchLookup): boolean {
  const [a, b] = selection.map((name) => lookup.entity(name)?.geometry);
  if (lookup.sketch.space !== 'spatial' || selection.length !== 2 || a === undefined || b === undefined) {
    return false;
  }
  const pair = [a, b];
  return (
    pair.some(({ type }) => type === 'arc') &&
    !pair.some(({ type }) => type === 'fixedCurve') &&
    sharedEnd(a, b) === null
  );
}

/** The operations that add constraints, but for those the sketch has already (see `hasRelation`). */
function added(constraints: readonly OpConstraint[], lookup: SketchLookup): readonly Op[] {
  return constraints
    .filter((constraint) => !hasRelation(constraint, lookup))
    .map((constraint) => ({ type: 'addConstraint', constraint }));
}

/** The relations that make two curves smooth where they meet, by level: tangency, curvature, change of curvature. */
type Smoothness = Extract<ConstraintKind, 'tangent' | 'curvatureContinuous' | 'g3'>;

/**
 * Whether a curve continues another at a common end by a relation of smoothness: a line, an arc, a conic, a fixed curve
 * and a spline by control points, whose derivatives at an end the solver has; not a spline through points, whose
 * derivatives at an end follow from all its points.
 */
function continuesAtEnd(geometry: ViewGeometry): boolean {
  return (
    geometry.type === 'line' ||
    geometry.type === 'arc' ||
    geometry.type === 'conic' ||
    geometry.type === 'fixedCurve' ||
    geometry.type === 'controlPointSpline'
  );
}

/**
 * The relation of smoothness of a level at a point two curves of the sketch have in common, in the order of the
 * selection, or none if the selection is not two such curves or the pair does not take the level (see `constraintOps`):
 *
 * - with a spline by control points, at an end the two share: tangency with any curve that continues there (see
 *   `continuesAtEnd`);
 * - tangency of a fixed curve with a line or an arc, at a point the sketch puts on both (see `commonPoint`): an end
 *   they share, or e.g. the end of the line held on the fixed curve, where the kernel takes the tangent of the curve;
 *   and of a conic with these, a circle or another conic, where an end of it lies on the other curve;
 * - G2 and G3 of two curves that continue at an end they share, of which one can be bent as the other is there: not of
 *   two fixed curves, and of a line only with another line or a spline by control points, as an arc and a conic are
 *   never straight.
 *
 * # Cost
 * O(points of the curves + constraints).
 */
function smoothAtEnd(kind: Smoothness, selection: readonly NameId[], lookup: SketchLookup): readonly OpConstraint[] {
  const [curveA, curveB] = selection;
  const a = curveA === undefined ? undefined : lookup.entity(curveA)?.geometry;
  const b = curveB === undefined ? undefined : lookup.entity(curveB)?.geometry;
  if (selection.length !== 2 || curveA === undefined || curveB === undefined || a === undefined || b === undefined) {
    return [];
  }
  const pair = [a, b];
  const continuing = pair.every(continuesAtEnd);
  const withSpline = pair.some((curve) => curve.type === 'controlPointSpline');
  const withConic = pair.some((curve) => curve.type === 'conic');
  const fixed = pair.filter((curve) => curve.type === 'fixedCurve').length;
  // A circle has no end to continue at, but the end of a conic may lie on it.
  const touching = withConic && pair.every((curve) => continuesAtEnd(curve) || curve.type === 'circle');
  const atSharedEnd = sharedEnd(a, b) !== null;
  const straight = pair.every((curve) => curve.type === 'line' || curve.type === 'controlPointSpline');
  const bendable = fixed < pair.length && (straight || pair.every((curve) => curve.type !== 'line'));
  const takes =
    kind === 'tangent'
      ? (continuing || touching) &&
        fixed < pair.length &&
        (withSpline ? atSharedEnd : (fixed > 0 || withConic) && commonPoint(curveA, curveB, lookup) !== null)
      : atSharedEnd && continuing && bendable;
  return takes ? [{ type: kind, curveA: named(curveA), curveB: named(curveB) }] : [];
}

/**
 * A line across a curve of the sketch that has a direction only at a point of it, where the two meet, or none if the
 * selection is not two such curves: a fixed curve at a point the sketch puts on both (see `commonPoint`), a conic where
 * an end of it lies on the line, a spline by control points at an end the two share.
 *
 * # Cost
 * O(points of the curves + constraints).
 */
function acrossAtEnd(selection: readonly NameId[], lookup: SketchLookup): readonly OpConstraint[] {
  const typeOf = (name: NameId) => lookup.entity(name)?.geometry.type;
  const line = selection.find((name) => typeOf(name) === 'line');
  const curve = selection.find((name) => name !== line);
  if (selection.length !== 2 || line === undefined || curve === undefined) {
    return [];
  }
  const [a, b] = [lookup.entity(line)?.geometry, lookup.entity(curve)?.geometry];
  const meets =
    b?.type === 'controlPointSpline'
      ? a !== undefined && sharedEnd(a, b) !== null
      : (b?.type === 'fixedCurve' || b?.type === 'conic') && commonPoint(line, curve, lookup) !== null;
  return meets ? [{ type: 'perpendicular', curveA: named(line), curveB: named(curve) }] : [];
}

/** The relations of direction a spline through points takes at an end: along the other curve there, or across it. */
type Direction = Extract<ConstraintKind, 'tangent' | 'perpendicular'>;

/** Whether an entity is an open spline through points, which has a direction to relate at its ends. */
function endsThroughPoints(geometry: ViewGeometry | undefined): boolean {
  return geometry?.type === 'interpolatingSpline' && geometry.ends.type === 'open';
}

/**
 * Whether a curve is one that an open spline through points `spline` of the sketch relates the direction of its end to:
 * the kernel relates the leg of that end, a line, so the curve is one a line takes the relation with. A line, a circle,
 * an arc or a curve the sketch takes as it is (a fixed curve), of the sketch or outside it, wherever the end of the
 * spline lies on it; another open spline through points; a spline by control points or a conic of the sketch at an end
 * it shares with the spline, where alone it has a tangent to relate.
 */
function takesSplineEnd(curve: NameId, spline: ViewGeometry, lookup: SketchLookup): boolean {
  if (lookup.outside(curve) !== null) {
    const outside = outsideKind(curve, lookup);
    return outside === 'line' || outside === 'round' || outside === 'fixedCurve';
  }
  const geometry = lookup.entity(curve)?.geometry;
  if (geometry === undefined) {
    return false;
  }
  return (
    geometry.type === 'line' ||
    endsThroughPoints(geometry) ||
    isRound(geometry) ||
    geometry.type === 'fixedCurve' ||
    ((geometry.type === 'controlPointSpline' || geometry.type === 'conic') && sharedEnd(spline, geometry) !== null)
  );
}

/**
 * The relation of direction of an open spline through points of the sketch with the curve it ends on, in the order of
 * the selection, or none if the selection is not one such spline and one curve that takes the relation with it (see
 * `takesSplineEnd`). Which end of the spline it is the kernel decides, as the UI computes no geometry: the end that
 * lies on the other curve, whose handle it shows and whose leg it relates; it refuses a spline none of whose ends lies
 * on the curve. Once the relation is present on the corresponding legs it is no longer offered.
 *
 * # Cost
 * One scan of the constraints, checking both orders for each matching direction.
 */
function atSplineEnd(kind: Direction, selection: readonly NameId[], lookup: SketchLookup): readonly OpConstraint[] {
  const [a, b] = selection;
  if (selection.length !== 2 || a === undefined || b === undefined) {
    return [];
  }
  const geometryA = lookup.entity(a)?.geometry;
  const geometryB = lookup.entity(b)?.geometry;
  const takes =
    (geometryA !== undefined && endsThroughPoints(geometryA) && takesSplineEnd(b, geometryA, lookup)) ||
    (geometryB !== undefined && endsThroughPoints(geometryB) && takesSplineEnd(a, geometryB, lookup));
  if (!takes) {
    return [];
  }
  // The kernel stores the direction on a handle leg, even when the selection named the whole spline.
  const represents = (actual: NameId, selected: NameId, geometry: ViewGeometry | undefined) => {
    if (geometry?.type !== 'interpolatingSpline') return actual === selected;
    const leg = lookup.entity(actual);
    return leg !== null && isLeg(leg, geometry);
  };
  const samePair = (x: NameId, y: NameId) => represents(x, a, geometryA) && represents(y, b, geometryB);
  for (const { constraint } of lookup.sketch.constraints) {
    if (constraint.type !== kind) continue;
    const { curveA, curveB } = constraint;
    if (samePair(curveA, curveB) || samePair(curveB, curveA)) return [];
  }
  return [{ type: kind, curveA: named(a), curveB: named(b) }];
}

/**
 * The operations of a coincidence: of two or more points, which all become the pivot, or of a point and the centre of a
 * circle or an arc.
 */
function coincidence(selection: readonly NameId[], lookup: SketchLookup): readonly Op[] {
  const { points, rounds, fixed } = parts(selection, lookup);
  const [point] = points;
  const [round] = rounds;
  const outside = selection.find((name) => hasCenterOutside(name, lookup));
  if (selection.length === 2 && point !== undefined && outside !== undefined) {
    // The centre of a curve of the model is a point the kernel takes into the sketch, which has no name before.
    return fixed.has(point)
      ? []
      : [{ type: 'mergePoints', keep: { type: 'pointOf', curve: outside, role: 'center' }, remove: named(point) }];
  }
  const geometry = round === undefined ? undefined : lookup.entity(round)?.geometry;
  const centre = geometry?.type === 'circle' || geometry?.type === 'arc' ? geometry.center : undefined;
  const merged =
    points.length === selection.length
      ? points
      : selection.length === 2 && point !== undefined && centre !== undefined && centre !== point
        ? [point, centre]
        : [];
  // The kernel keeps the origin and a point from outside either way; naming it as kept says so.
  return pivotPairs(merged, lookup).map(({ pivot, other: remove }) => ({
    type: 'mergePoints',
    keep: named(pivot),
    remove: named(remove),
  }));
}

/** The operation that puts a point of the sketch on the point where a curve outside it pierces the plane of the sketch. */
function piercing(selection: readonly NameId[], lookup: SketchLookup): readonly Op[] {
  const point = selection.find((name) => lookup.point(name) !== null && !isFixed(name, lookup));
  // An edge or a curve of an earlier sketch with a curve, or a construction curve.
  const curve = selection.find((name) => {
    const object = lookup.outside(name);
    return object?.kind === 'curve' || (object !== null && 'curve' in object && object.curve !== null);
  });
  return selection.length === 2 && point !== undefined && curve !== undefined
    ? [
        {
          type: 'mergePoints',
          keep: { type: 'pierce', curve, near: { type: 'point', name: point } },
          remove: named(point),
        },
      ]
    : [];
}

/** A pair of objects related to the pivot of a selection, which comes first or second as in the selection. */
interface PivotPair {
  readonly pivot: NameId;
  readonly other: NameId;
  /** The two in the order of the selection. */
  readonly ordered: readonly [NameId, NameId];
}

/**
 * The pairs that relate two or more objects to one of them, the pivot: the object that cannot move (see `isFixed`) if
 * there is one, else the first. Two such objects cannot both be related, as nothing moves either to
 * meet the other, so a selection with more than one gives no pairs; so does one with fewer than two objects.
 *
 * # Cost
 * O(names).
 */
function pivotPairs(names: readonly NameId[], lookup: SketchLookup): readonly PivotPair[] {
  const fixed = names.filter((name) => isFixed(name, lookup));
  const [first] = names;
  const pivot = fixed.length === 0 ? first : fixed.length === 1 ? fixed[0] : undefined;
  if (names.length < 2 || pivot === undefined) {
    return [];
  }
  const at = names.indexOf(pivot);
  return names
    .filter((name) => name !== pivot)
    .map((other) => ({ pivot, other, ordered: names.indexOf(other) < at ? [other, pivot] : [pivot, other] }));
}

/**
 * Whether a curve that a sketch takes as a line, a round curve or a fixed curve has a middle, the point that halves its
 * length, for a point to be put on: with two ends, not a full circle or another closed curve.
 */
function hasMiddle(curve: NameId, lookup: SketchLookup): boolean {
  const object = lookup.outside(curve);
  if (object !== null) {
    return 'closed' in object && (!object.closed || outsideKind(curve, lookup) === 'line');
  }
  const geometry = lookup.entity(curve)?.geometry;
  return (
    geometry !== undefined &&
    (geometry.type === 'line' || geometry.type === 'arc' || geometry.type === 'fixedCurve') &&
    hasTwoEnds(geometry)
  );
}

/** The constraints of a kind that adds constraints on a selection. */
function conditions(
  kind: Exclude<ConstraintKind, 'coincident' | 'pierce' | 'curvatureContinuous' | 'g3'>,
  selection: readonly NameId[],
  lookup: SketchLookup,
): readonly OpConstraint[] {
  const { points, lines, rounds, curves, pointOnly, fixedCurves, planes, other, fixed } = parts(selection, lookup);
  // An ellipse, a conic, a spline and the linked parallel of a freeform curve take a point and nothing else here, a
  // fixed curve also a point in its middle, a plane points and lines on it.
  if (
    other ||
    selection.length === 0 ||
    (pointOnly.length > 0 && kind !== 'pointOnCurve') ||
    (fixedCurves.length > 0 && kind !== 'pointOnCurve' && kind !== 'midpoint') ||
    (planes.length > 0 && kind !== 'onPlane')
  ) {
    return [];
  }
  const [lineA, lineB] = lines;
  const [point] = points;
  const pairsOf = (names: readonly NameId[]) =>
    names.length === selection.length ? pivotPairs(names, lookup).map(({ ordered }) => ordered) : [];
  switch (kind) {
    case 'horizontal':
    case 'vertical':
    case 'depth':
      return rounds.length > 0 || lines.some((line) => fixed.has(line)) ? [] : alignment(kind, points, lines, pairsOf);
    case 'parallel':
    case 'collinear':
    case 'equalLength':
      return pairsOf(lines).map(([a, b]) => ({ type: kind, lineA: named(a), lineB: named(b) }));
    case 'perpendicular': {
      if (lineA === undefined || curves.length !== selection.length) {
        return [];
      }
      const across = lineB === undefined ? rounds : lines.length === 2 && rounds.length === 0 ? [lineB] : [];
      // Of a line and a curve that cannot move neither can give way.
      return across
        .filter((curve) => !(fixed.has(lineA) && fixed.has(curve)) && !isArcApart([lineA, curve], lookup))
        .map((curve) => ({ type: kind, curveA: named(lineA), curveB: named(curve) }));
    }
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
    case 'equalRadius':
    case 'concentric':
      return pairsOf(rounds).map(([a, b]) => ({ type: kind, a: named(a), b: named(b) }));
    case 'pointOnCurve': {
      const onto = [...curves, ...pointOnly, ...fixedCurves];
      const [curve] = onto;
      // Each constraint involves an object that can move: the curve, or every point.
      return points.length > 0 &&
        onto.length === 1 &&
        curve !== undefined &&
        (!fixed.has(curve) || points.every((on) => !fixed.has(on)))
        ? points.map((on) => ({ type: 'pointOnCurve', point: named(on), curve: named(curve) }))
        : [];
    }
    case 'midpoint': {
      const [curve] = [...curves, ...fixedCurves];
      return points.length === 1 &&
        selection.length === 2 &&
        point !== undefined &&
        curve !== undefined &&
        hasMiddle(curve, lookup)
        ? [{ type: 'midpoint', point: named(point), curve: named(curve) }]
        : [];
    }
    case 'symmetric': {
      const [, mirrored] = points;
      return points.length === 2 &&
        lines.length === 1 &&
        selection.length === 3 &&
        point !== undefined &&
        mirrored !== undefined &&
        lineA !== undefined
        ? [{ type: 'symmetric', a: named(point), b: named(mirrored), line: named(lineA) }]
        : [];
    }
    case 'onPlane': {
      const [plane] = planes;
      const onto = [...points, ...lines];
      return plane !== undefined &&
        planes.length === 1 &&
        onto.length > 0 &&
        rounds.length === 0 &&
        onto.every((name) => !fixed.has(name))
        ? [
            ...points.map((on): OpConstraint => ({ type: 'pointOnPlane', point: named(on), plane: named(plane) })),
            ...lines.map((on): OpConstraint => ({ type: 'lineOnPlane', line: named(on), plane: named(plane) })),
          ]
        : [];
    }
    case 'fix':
      return points.length === selection.length && fixed.size === 0
        ? points.map((held) => ({ type: 'fix', point: named(held) }))
        : [];
  }
}

/** The constraints of an alignment along an axis: of points, and of lines. */
const ALIGNED = {
  horizontal: { points: 'horizontalPoints', line: 'horizontalLine' },
  vertical: { points: 'verticalPoints', line: 'verticalLine' },
  depth: { points: 'depthPoints', line: 'depthLine' },
} as const;

/**
 * Lines each along the x, y or, in a 3D sketch, z axis (horizontal, vertical, depth), or points all along it from the
 * pivot.
 */
function alignment(
  kind: keyof typeof ALIGNED,
  points: readonly NameId[],
  lines: readonly NameId[],
  pairsOf: (names: readonly NameId[]) => readonly (readonly [NameId, NameId])[],
): readonly OpConstraint[] {
  if (lines.length === 0) {
    return pairsOf(points).map(([a, b]) => ({ type: ALIGNED[kind].points, a: named(a), b: named(b) }));
  }
  if (points.length === 0) {
    return lines.map((line) => ({ type: ALIGNED[kind].line, line: named(line) }));
  }
  return [];
}
