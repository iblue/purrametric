// Snapping of the pointer in the sketch, in pixels on the screen: to a point within reach, else to a curve within reach,
// else to the free position. Of several points the nearest is meant, and of those the hand cannot aim apart
// (`SAME_AIM_PX`) the first in this order: a point the tool placed already, an existing point, the middle of a line, a
// point of the model (a vertex, a point of an earlier sketch), the place where a curve of the model pierces the plane of
// the sketch, which lies on the curve in space, another point the kernel offers (an intersection, a quadrant, a tangent
// point, a foot, the middle or centre of an edge, an outermost point of a circle seen edge-on), which its image alone
// may have; of curves likewise one of the sketch, then one of the model (an edge, a curve of an earlier sketch). Nothing
// is found that the view does not show: what the kernel offers on a curve of the model counts where the curve is seen,
// and of several at the same place of the screen the one in front.
//
// An object of the model stands for its image in the plane of the sketch, which is what a relation to it means: the
// pointer finds it where it is seen, and the position is that of the image, apart from it unless the view looks straight
// at the plane.
//
// Guides are lines through the anchor and through points the pointer touched (the horizontal and vertical of each, the
// directions the tool gives), and the paths that go on from the ends of lines and arcs, near those ends. A position
// within reach of a guide lies on it, and where two guides meet it lies on both; a position on a curve near a guide lies
// where the guide crosses the curve, so that it keeps both. Without a guide in reach, the angle raster and then the grid
// pull at it, if they are on. Holding Ctrl gives the free position.
//
// A tool can narrow this (`SnapScope`): where a click only sets a value, no point, only existing points mean anything;
// where the end of an arc can only lie on a circle, the pointer stands for its image on the circle, and only what meets
// the circle there is a target, so that snapping never changes the radius.
//
// What the pointer snapped to becomes a relation when the tool creates its objects (the existing point is reused, a
// point on a curve gets `PointOnCurve`, ...); the kernel solves them, so a position here is only where it starts. An
// object of the model before the sketch is named like an object of the sketch: the kernel takes its reference geometry
// into the sketch.
//
// In a Surface Sketch every object is drawn on every turn of its flat, and the pointer finds it on the turn it is drawn
// on: everything it snaps to, aligns with and follows names that turn, so that the relation is made with the copy there.
// An object of the model lies on the main turn: a Surface Sketch takes none into its flat.
import type { NameId, Revived, SnapKindView, TurnView } from '@purrametric/protocol';
import type { SketchPosition } from '@purrametric/store';
import {
  CURVE_PICK_RADIUS,
  IN_FRONT_DEPTH,
  nearestOnScreen,
  nearestOnSegment,
  POINT_PICK_RADIUS,
  type ScreenPoint,
  screenDistance,
  vec3,
} from '@purrametric/viewer/api';

import { offTurn } from './flat';
import { gridStep, nearestOnGrid } from './grid';
import { cross, dot, onPlane, type Planar, sub, unit, X_DIRECTION, Y_DIRECTION } from './planar';
import {
  EMPTY_INDEX,
  inBox,
  nearest,
  nearestCurve,
  type ScreenCurve,
  type ScreenIndex,
  type ScreenSnapPoint,
} from './screen-index';
import type { Seen, SketchLookup } from './sketch-model';
import type { AxisIndex } from './space';

/**
 * How far in pixels the pointer may be off a guide to be pulled onto it, and how far it must be from the guide's origin
 * along the guide for that (closer, every direction is nearly each).
 */
export const INFERENCE_PX = 7;

/**
 * How much farther from the pointer than the nearest object, in pixels, others are as well meant as it, so that their
 * kind decides between them: 2 is about what a hand can aim, and what lies in one place of the sketch, as the end of a
 * line on the middle of an edge, is drawn closer together.
 */
export const SAME_AIM_PX = 2;

/**
 * The sine of the angle below which two lines are too close to parallel to meet at a place the pointer means: 5°, where
 * a step of the pointer by one pixel moves their meeting point by more than ten.
 */
export const MIN_CROSSING_SINE = 0.087;

/**
 * How far in pixels the path from an end of a curve pulls at the pointer: paths are active without the pointer having
 * touched anything, so that a long one across the sketch would pull everywhere; 400 is about half a view.
 */
export const PATH_REACH_PX = 400;

/**
 * How far in pixels a point may lie off the circle of an arc to be its end. The solve pulls it onto the circle, which then
 * changes the radius by that much: 2 is less than a user sees, and more than the rounding of a point drawn on the circle.
 */
export const ON_CIRCLE_PX = 2;

/** The step of the angle raster in radians: 15°, which holds the angles of a drawing board (30°, 45°, 60°). */
export const ANGLE_STEP = Math.PI / 12;

/**
 * What the pointer snapped to, with the turn of the flat of a Surface Sketch it was found on: the object itself on turn
 * 0, its copy k turns on on turn k (see `ScreenSketchPoint.turn`).
 */
export type SnapTarget =
  | { readonly kind: 'point'; readonly point: NameId; readonly turn: number }
  | { readonly kind: 'midpoint'; readonly line: NameId; readonly turn: number }
  | { readonly kind: 'curve'; readonly curve: NameId; readonly turn: number }
  /** A point the kernel offers, which says what it is; its curves are seen on `turn` (see `ScreenSnapPoint.turn`). */
  | { readonly kind: 'offered'; readonly offered: Revived<SnapKindView>; readonly turn: number }
  /** A point the tool placed already and that the sketch does not hold yet (see `SnapOptions.placed`). */
  | { readonly kind: 'placed' }
  | { readonly kind: 'free' };

/**
 * How the segment from the anchor to a position lies: along an axis (x, y, and in a 3D sketch z: `depth`), along or
 * across a line, tangent to a curve, which each make the relation of their name; or on the angle raster, which makes
 * none.
 */
export type Inference =
  | { readonly kind: 'horizontal' | 'vertical' | 'depth' }
  /** Along, across or tangent to a curve as it runs on the turn `turn` (see `SnapTarget`). */
  | { readonly kind: 'parallel' | 'perpendicular' | 'tangent'; readonly curve: NameId; readonly turn: number }
  | { readonly kind: 'angle' };

/**
 * A position aligned with a point as it lies on the turn `turn` (see `SnapTarget`): it has the y of the point
 * (`horizontal`) or its x (`vertical`).
 */
export interface Alignment {
  readonly axis: 'horizontal' | 'vertical';
  readonly point: NameId;
  readonly turn: number;
}

/**
 * A position on the path that goes on from an end of a curve: on the straight extension of a line, or on the tangent at
 * the end of an arc.
 */
export interface PathFollow {
  /** The line or arc. */
  readonly curve: NameId;
  /** The turn the curve runs on (see `SnapTarget`). */
  readonly turn: number;
  /** Whether the curve is a line, whose straight line the position then lies on; else an arc. */
  readonly straight: boolean;
}

/** A path that goes on from an end of a curve, as a ray from there; `direction` has length 1. */
export interface PathRay extends PathFollow {
  readonly origin: SketchPosition;
  readonly direction: Planar;
}

/** A snapped position. */
export interface Snap {
  readonly position: SketchPosition;
  readonly target: SnapTarget;
  readonly inference: Inference | null;
  /** The points it is aligned with. */
  readonly alignments: readonly Alignment[];
  /** The paths from ends of curves it lies on. */
  readonly paths: readonly PathFollow[];
  /**
   * Where the guides it lies on start, which they are drawn from: those that pull at it, and the line from an object of
   * the model beside the plane of the sketch to its image.
   */
  readonly guideOrigins: readonly SketchPosition[];
}

/** A direction a line from the anchor can follow, with what following it means; `direction` has length 1. */
export interface Direction {
  readonly inference: Inference;
  readonly direction: Planar;
}

/** A point a position can align with, as it lies on the turn `turn` (see `SnapTarget`). */
export interface AlignmentPoint {
  readonly name: NameId;
  readonly turn: number;
  readonly position: SketchPosition;
}

/** Whether an object of the sketch, as found on a turn (see `SnapTarget`), is no target. */
export type Excluded = (name: NameId, turn: number) => boolean;

/** Nothing excluded. */
export const NOTHING_EXCLUDED: Excluded = () => false;

/**
 * Whether what the tool moves keeps the alignment along `axis` with the point of this name anyway, so that it is not
 * offered.
 */
export type KeepsLevel = (axis: Alignment['axis'], point: NameId) => boolean;

/** Every alignment is offered. */
export const NOTHING_LEVEL: KeepsLevel = () => false;

/**
 * A snap as an existing object of the sketch found on the turn `turn` sees it (see `Seen`), which a tool edits where it
 * lies itself: its positions moved back by the motion of the turn, and every object it names counted from the turn, so
 * that what it implies holds between the object itself and the copies that lie to it as the objects the pointer found
 * lie to it where both are seen. The turn of the second curve of a crossing is counted from the first already.
 *
 * # Cost
 * O(alignments + paths + guides of the snap).
 */
export function relativeTo(snapped: Snap, turn: Revived<TurnView>): Snap {
  const k = turn.turn;
  const { target, inference } = snapped;
  return {
    position: offTurn(turn, snapped.position),
    target: 'turn' in target ? { ...target, turn: target.turn - k } : target,
    inference: inference && 'turn' in inference ? { ...inference, turn: inference.turn - k } : inference,
    alignments: snapped.alignments.map((alignment) => ({ ...alignment, turn: alignment.turn - k })),
    paths: snapped.paths.map((path) => ({ ...path, turn: path.turn - k })),
    guideOrigins: snapped.guideOrigins.map((origin) => offTurn(turn, origin)),
  };
}

/**
 * A snap as far as the sketch still holds what it names: without the alignments, the paths and the direction whose
 * objects are gone, and a free position where its target is, e.g. after an undo.
 *
 * # Cost
 * O(alignments + paths of the snap).
 */
export function heldBy(lookup: SketchLookup, snapped: Snap): Snap {
  const held = (name: NameId) =>
    lookup.point(name) !== null || lookup.entity(name) !== null || lookup.outside(name) !== null;
  const { target, inference } = snapped;
  const targetHeld = namesOf(target).every(held);
  return {
    ...snapped,
    target: targetHeld ? target : { kind: 'free' },
    inference: inference && 'curve' in inference && !held(inference.curve) ? null : inference,
    alignments: snapped.alignments.filter(({ point }) => held(point)),
    paths: snapped.paths.filter(({ curve }) => held(curve)),
  };
}

/** The objects of the sketch or the model a target names. */
function namesOf(target: SnapTarget): readonly NameId[] {
  switch (target.kind) {
    case 'point':
      return [target.point];
    case 'midpoint':
      return [target.line];
    case 'curve':
      return [target.curve];
    case 'offered':
      return offeredCurves(target.offered, target.turn).map(({ name }) => name);
    case 'placed':
    case 'free':
      return [];
  }
}

/**
 * Excludes the point a snap snapped to, on the turn it was found on, e.g. the start of an arc for its end; its copies
 * on other turns lie elsewhere and stay targets. Nothing for a snap to anything else, or for none.
 */
export function excludingPointOf(snapped: Snap | null): Excluded {
  const target = snapped?.target;
  return target?.kind === 'point' ? (name, turn) => name === target.point && turn === target.turn : NOTHING_EXCLUDED;
}

/** Excludes what {@link excludingPointOf} excludes for any of the snaps, e.g. the corners of a conic for its shoulder. */
export function excludingPointsOf(snapped: readonly Snap[]): Excluded {
  const each = snapped.map(excludingPointOf);
  return (name, turn) => each.some((excluded) => excluded(name, turn));
}

/** Turns a screen position into the sketch's coordinates, or none if the view looks along the plane there. */
export type ToSketch = (at: ScreenPoint) => SketchPosition | null;

/**
 * What lies under the pointer, without snapping: for selecting, trimming and dimensioning. A point or a curve may be
 * an object of the model before the sketch; a face is always one, which can only be selected (e.g. to convert it); so
 * is a plane, a construction plane of the model or a plane of the frame of a 3D sketch (to put points and lines on it).
 */
export type SketchHit =
  /** A point, as found on the turn `turn` (see `SnapTarget`): it is the point itself, wherever it is found. */
  | { readonly kind: 'point'; readonly name: NameId; readonly turn: number }
  /**
   * A curve as found on the turn `turn`, with the position of the hit on that turn: the point of the curve under the
   * pointer where the drawn curve has its positions (in a 3D sketch off the work plane), else where the pointer meets
   * the plane positions go on.
   */
  | { readonly kind: 'curve'; readonly name: NameId; readonly turn: number; readonly position: SketchPosition }
  | { readonly kind: 'label'; readonly constraint: NameId }
  | { readonly kind: 'face'; readonly name: NameId }
  | { readonly kind: 'plane'; readonly name: NameId };

/** The object a hit is: of a label its constraint. */
export function hitName(hit: SketchHit): NameId {
  return hit.kind === 'label' ? hit.constraint : hit.name;
}

/**
 * An object under the pointer that the sketch does not draw: a vertex or a point of an earlier sketch (`point`), an
 * edge or a curve of an earlier sketch (`curve`), a face, or a plane (a construction plane, or a base plane as the plane
 * of the frame of a 3D sketch it is).
 */
export interface ModelTarget {
  readonly kind: 'point' | 'curve' | 'face' | 'plane';
  readonly name: NameId;
  /** The place picked on the screen: the point of the object nearest the pointer. */
  readonly seen: ScreenPoint;
  /** Where that place lies, in the sketch's coordinates: beside the plane of the sketch where the object does. */
  readonly source: SketchPosition;
  /** Where the sketch has it: its image in the plane, in a 3D sketch the place itself. */
  readonly position: SketchPosition;
  /** The image of a curve on the screen, where it is known, which a guide can cross; none where a point lies behind. */
  readonly screen?: readonly (ScreenPoint | null)[];
}

/** What of the model before the sketch lies under a screen position (the viewer's pick), or none. */
export type ModelPick = (at: ScreenPoint) => ModelTarget | null;

/** A pick that finds nothing, where no model is shown. */
export const NO_MODEL: ModelPick = () => null;

/**
 * What a position can snap to: everything, nothing (in a 3D sketch it still follows the axes), only existing points, or
 * what lies on a circle (in a 3D sketch as for nothing: seldom does anything meet a circle in space).
 */
export type SnapScope =
  | { readonly kind: 'everything' }
  | { readonly kind: 'nothing' }
  | { readonly kind: 'points' }
  | { readonly kind: 'circle'; readonly center: SketchPosition; readonly radius: number };

/** Everything. */
export const WHOLE_SCOPE: SnapScope = { kind: 'everything' };

/** What else snapping depends on besides the sketch on the screen. */
export interface SnapOptions {
  /** Whether snapping is off for this position (Ctrl held): it is the free position, which makes no relation. */
  readonly suppressed: boolean;
  /** Objects that are no targets: what is being dragged and what hangs on it. */
  readonly excluded: Excluded;
  /**
   * Positions the tool placed already and that a click on them means again, e.g. the first point of a spline, which
   * closes it; the sketch does not hold them yet.
   */
  readonly placed: readonly SketchPosition[];
  /** The points positions align with. */
  readonly alignWith: readonly AlignmentPoint[];
  /** The alignments with them that say nothing new for what is being dragged. */
  readonly keepsLevel: KeepsLevel;
  /** The directions a line from the anchor can follow besides the axes. */
  readonly directions: readonly Direction[];
  /** The paths that go on from the ends of curves. */
  readonly paths: readonly PathRay[];
  /** Whether the segment from the anchor is pulled onto the angle raster. */
  readonly angleRaster: boolean;
  /** Whether a free position is pulled onto the grid. */
  readonly grid: boolean;
  /** What the position can snap to. */
  readonly scope: SnapScope;
  /**
   * The screen position of a position of the sketch, or none behind the camera; needed for a circle as the scope and for
   * a curve of the model beside the plane.
   */
  readonly toScreen: (position: SketchPosition) => ScreenPoint | null;
  /**
   * How deep along the line of sight, in millimetres, the view shows the curves a point the kernel offers lies on,
   * smaller in front; none where it does not show them there. It is asked only about points near the pointer.
   */
  readonly depthOf: (offered: ScreenSnapPoint) => number | null;
}

/** Nothing else. */
export const NO_OPTIONS: SnapOptions = {
  suppressed: false,
  excluded: NOTHING_EXCLUDED,
  placed: [],
  alignWith: [],
  keepsLevel: NOTHING_LEVEL,
  directions: [],
  paths: [],
  angleRaster: false,
  grid: false,
  scope: WHOLE_SCOPE,
  toScreen: () => null,
  depthOf: () => 0,
};

/** A line a position can be pulled onto, and what lying on it means. */
interface Guide {
  readonly origin: SketchPosition;
  readonly direction: Planar;
  readonly inference?: Inference;
  readonly alignment?: Alignment;
  /** Set for a ray: it reaches only forward, and only `PATH_REACH_PX` far. */
  readonly path?: PathFollow;
}

/** The curves a point the kernel offers on the turn `turn` hangs on, each with the turn it runs on there. */
export function offeredCurves(offered: Revived<SnapKindView>, turn: number): readonly Seen[] {
  return offered.type === 'intersection'
    ? [
        { name: offered.curveA, turn },
        { name: offered.curveB, turn: turn + offered.turn },
      ]
    : [{ name: offered.curve, turn }];
}

/** What of the index the pointer can snap to: without the excluded objects and the strokes of texts. */
function targetsOf(index: ScreenIndex, excluded: Excluded): ScreenIndex {
  return {
    ...index,
    points: index.points.filter((point) => !excluded(point.name, point.turn)),
    curves: index.curves.filter((curve) => curve.stroke !== true && !excluded(curve.name, curve.turn)),
    midpoints: index.midpoints.filter((middle) => !excluded(middle.line, middle.turn)),
    snapPoints: index.snapPoints.filter(
      (point) => !offeredCurves(point.offered, point.turn).some(({ name, turn }) => excluded(name, turn)),
    ),
  };
}

/** The two alignments with a point, each with the direction of the guide through it. */
const ALIGNMENT_AXES = [
  { axis: 'horizontal', direction: X_DIRECTION },
  { axis: 'vertical', direction: Y_DIRECTION },
] as const;

/** The guides at a position: through the anchor, in the order of preference, then through the points to align with. */
function guidesOf(anchor: SketchPosition | null, options: SnapOptions): readonly Guide[] {
  const guides: Guide[] = [];
  if (anchor) {
    guides.push(
      { origin: anchor, direction: X_DIRECTION, inference: { kind: 'horizontal' } },
      { origin: anchor, direction: Y_DIRECTION, inference: { kind: 'vertical' } },
      ...options.directions.map(({ inference, direction }) => ({ origin: anchor, direction, inference })),
    );
  }
  for (const { name, turn, position } of options.alignWith) {
    if (options.excluded(name, turn) || (anchor && position[0] === anchor[0] && position[1] === anchor[1])) {
      continue;
    }
    for (const { axis, direction } of ALIGNMENT_AXES) {
      if (!options.keepsLevel(axis, name)) {
        guides.push({ origin: position, direction, alignment: { axis, point: name, turn } });
      }
    }
  }
  for (const { curve, turn, straight, origin, direction } of options.paths) {
    if (!options.excluded(curve, turn) && !(anchor && origin[0] === anchor[0] && origin[1] === anchor[1])) {
      guides.push({ origin, direction, path: { curve, turn, straight } });
    }
  }
  return guides;
}

/** The size of one pixel in sketch units at a screen position, or none where the view looks along the plane. */
function pixelAt(at: ScreenPoint, free: SketchPosition, toSketch: ToSketch): number | null {
  const beside = toSketch({ x: at.x + 1, y: at.y });
  return beside && Math.hypot(beside[0] - free[0], beside[1] - free[1]);
}

/** The guides within reach of a position, nearest first; at equal distance in the order given. */
function inReach(free: SketchPosition, pixel: number, guides: readonly Guide[]): readonly Guide[] {
  const tolerance = INFERENCE_PX * pixel;
  const reached: { readonly guide: Guide; readonly distance: number }[] = [];
  for (const guide of guides) {
    const offset = sub(onPlane(free), onPlane(guide.origin));
    const distance = Math.abs(cross(offset, guide.direction));
    const along = dot(offset, guide.direction);
    const within = guide.path ? along > tolerance && along <= PATH_REACH_PX * pixel : Math.abs(along) > tolerance;
    if (distance < tolerance && within) {
      reached.push({ guide, distance });
    }
  }
  return reached.toSorted((a, b) => a.distance - b.distance).map(({ guide }) => guide);
}

/** A position on a guide: its foot on it. */
function footOn(guide: Guide, free: SketchPosition): SketchPosition {
  const along = dot(sub(onPlane(free), onPlane(guide.origin)), guide.direction);
  return [guide.origin[0] + along * guide.direction[0], guide.origin[1] + along * guide.direction[1], 0];
}

/** Where two lines meet, or none if they are too close to parallel for that to be meant. */
function meeting(a: Guide, b: Guide): SketchPosition | null {
  const sine = cross(a.direction, b.direction);
  if (Math.abs(sine) < MIN_CROSSING_SINE) {
    return null;
  }
  const along = cross(sub(onPlane(b.origin), onPlane(a.origin)), b.direction) / sine;
  return [a.origin[0] + along * a.direction[0], a.origin[1] + along * a.direction[1], 0];
}

/** What a position means that lies on these guides. */
function onGuides(position: SketchPosition, target: SnapTarget, guides: readonly Guide[]): Snap {
  return {
    position,
    target,
    inference: guides.find((guide) => guide.inference)?.inference ?? null,
    alignments: guides.flatMap((guide) => (guide.alignment ? [guide.alignment] : [])),
    paths: guides.flatMap((guide) => (guide.path ? [guide.path] : [])),
    guideOrigins: guides.map((guide) => guide.origin),
  };
}

/** A snapped position that has no guide. */
function plain(position: SketchPosition, target: SnapTarget): Snap {
  return { position, target, inference: null, alignments: [], paths: [], guideOrigins: [] };
}

/**
 * A snapped position that is the image of a place at `source`, with the line from there to it unless both are one: so
 * that an object beside the plane shows where it lies in the sketch.
 */
function imaged(position: SketchPosition, source: SketchPosition, target: SnapTarget): Snap {
  const same = position.every((coordinate, axis) => coordinate === source[axis]);
  return { ...plain(position, target), guideOrigins: same ? [] : [source] };
}

/** Something found near the pointer, with the place on the screen where it is. */
interface Found {
  readonly at: ScreenPoint;
}

/** What a position near the pointer snaps to, with where that is found. */
interface FoundSnap extends Found {
  readonly snap: Snap;
}

/**
 * Of what was found near the pointer, in the order of its kinds, what is meant: the first that lies no farther from the
 * pointer than the nearest by more than `SAME_AIM_PX`; none if nothing was found.
 */
function meant<F extends Found>(pointer: ScreenPoint, found: readonly (F | null)[]): F | null {
  const candidates = found.filter((candidate) => candidate !== null);
  const distances = candidates.map(({ at }) => screenDistance(pointer, at));
  const reach = Math.min(...distances) + SAME_AIM_PX;
  return candidates.find((_, i) => (distances[i] ?? Infinity) <= reach) ?? null;
}

/** The point of the sketch nearest the pointer, or none within reach. */
function sketchPoint(at: ScreenPoint, index: ScreenIndex): FoundSnap | null {
  const point = nearest(index.points, at, POINT_PICK_RADIUS);
  return (
    point && { at: point.screen, snap: plain(point.position, { kind: 'point', point: point.name, turn: point.turn }) }
  );
}

/** The position the tool placed already nearest the pointer (see `SnapOptions.placed`), or none within reach. */
function placedPoint(at: ScreenPoint, { placed, toScreen }: SnapOptions): FoundSnap | null {
  const found = nearestOnScreen(placed, at, POINT_PICK_RADIUS, toScreen)?.item;
  const screen = found && toScreen(found);
  return screen ? { at: screen, snap: plain(found, { kind: 'placed' }) } : null;
}

/** The middle of a line of the sketch nearest the pointer, or none within reach. */
function lineMiddle(at: ScreenPoint, index: ScreenIndex): FoundSnap | null {
  const middle = nearest(index.midpoints, at, POINT_PICK_RADIUS);
  return (
    middle && {
      at: middle.screen,
      snap: plain(middle.position, { kind: 'midpoint', line: middle.line, turn: middle.turn }),
    }
  );
}

/** The point of the model that was picked, or none if something else or nothing was. */
function modelPoint(picked: ModelTarget | null): FoundSnap | null {
  return picked?.kind === 'point'
    ? { at: picked.seen, snap: imaged(picked.position, picked.source, { kind: 'point', point: picked.name, turn: 0 }) }
    : null;
}

/**
 * Of the points `points` the kernel offers the one nearest the pointer whose curves the view shows, and of those at the same
 * place of the screen, as the middles of the edges at the top and the bottom of a block, the one in front; none within
 * reach.
 */
function offeredPoint(
  at: ScreenPoint,
  points: readonly ScreenSnapPoint[],
  depthOf: SnapOptions['depthOf'],
): FoundSnap | null {
  const depths = new Map<ScreenSnapPoint, number | null>();
  const depth = (point: ScreenSnapPoint): number | null => {
    const known = depths.get(point);
    const found = known === undefined ? depthOf(point) : known;
    depths.set(point, found);
    return found;
  };
  const shown = (point: ScreenSnapPoint) => depth(point) !== null;
  const covers = (front: ScreenSnapPoint, behind: ScreenSnapPoint) =>
    (depth(behind) ?? Infinity) - (depth(front) ?? Infinity) > IN_FRONT_DEPTH;
  const found = nearestOnScreen(points, at, POINT_PICK_RADIUS, ({ screen }) => screen, shown, covers)?.item;
  return found
    ? {
        at: found.screen,
        snap: imaged(found.position, found.seen, { kind: 'offered', offered: found.offered, turn: found.turn }),
      }
    : null;
}

/** Whether an offered point is the place where a curve pierces the plane of the sketch, a point of the curve in space. */
function isPierced({ offered }: ScreenSnapPoint): boolean {
  return offered.type === 'pierce';
}

/** The snap to the point near the pointer that is meant, of every kind (see the order above); none within reach. */
function onPoint(at: ScreenPoint, index: ScreenIndex, picked: ModelTarget | null, options: SnapOptions): Snap | null {
  const kinds = [
    placedPoint(at, options),
    sketchPoint(at, index),
    lineMiddle(at, index),
    modelPoint(picked),
    offeredPoint(at, index.snapPoints.filter(isPierced), options.depthOf),
    offeredPoint(
      at,
      index.snapPoints.filter((point) => !isPierced(point)),
      options.depthOf,
    ),
  ];
  return meant(at, kinds)?.snap ?? null;
}

/**
 * Snaps a position for which only existing points mean anything: to one of the sketch or the model, else the free
 * position.
 */
function onExistingPoint(
  at: ScreenPoint,
  index: ScreenIndex,
  picked: ModelTarget | null,
  toSketch: ToSketch,
): Snap | null {
  const point = meant(at, [sketchPoint(at, index), modelPoint(picked)]);
  const position = point ? null : toSketch(at);
  return point?.snap ?? (position && plain(position, { kind: 'free' }));
}

/** The curve near the pointer that is meant: one of the sketch as drawn, or one of the model that was picked. */
type FoundCurve = Found &
  (
    | { readonly of: 'sketch'; readonly curve: ScreenCurve; readonly position: SketchPosition | null }
    | { readonly of: 'model'; readonly picked: ModelTarget }
  );

/**
 * The curve near the pointer that is meant (see `meant`), of the sketch before one of the model, and of the sketch any
 * other before a leg: that touches its curve where the curve ends, and belongs to it. None within reach.
 */
function curveMeant(at: ScreenPoint, index: ScreenIndex, picked: ModelTarget | null): FoundCurve | null {
  const nearestOf = (legs: boolean): FoundCurve | null => {
    const curves = index.curves.filter(({ leg }) => (leg ?? false) === legs);
    const found = nearestCurve({ ...index, curves }, at, CURVE_PICK_RADIUS);
    return found && { of: 'sketch', at: found.point, curve: found.curve, position: found.position };
  };
  return meant<FoundCurve>(at, [
    nearestOf(false),
    nearestOf(true),
    picked?.kind === 'curve' ? { of: 'model', at: picked.seen, picked } : null,
  ]);
}

/**
 * Where the first guide in reach crosses a curve near the pointer, as the curve is drawn: the polyline's segments
 * within reach of the pointer are turned into the sketch's coordinates and cut with the guide. The solver then puts the
 * point exactly on both. None if the guide crosses it nowhere near, or runs too close to along it to tell where.
 */
function crossingOn(
  curve: readonly (ScreenPoint | null)[],
  guides: readonly Guide[],
  at: ScreenPoint,
  toSketch: ToSketch,
): { readonly guide: Guide; readonly position: SketchPosition } | null {
  for (const guide of guides) {
    for (let i = 1; i < curve.length; i++) {
      const a = curve[i - 1];
      const b = curve[i];
      if (!a || !b || nearestOnSegment(at, a, b).distance > CURVE_PICK_RADIUS) {
        continue;
      }
      const start = toSketch(a);
      const end = toSketch(b);
      if (!start || !end) {
        continue;
      }
      const segment = sub(onPlane(end), onPlane(start));
      const sine = cross(unit(segment, guide.direction), guide.direction);
      if (Math.abs(sine) < MIN_CROSSING_SINE) {
        continue;
      }
      const t = cross(sub(onPlane(guide.origin), onPlane(start)), guide.direction) / cross(segment, guide.direction);
      if (t >= 0 && t <= 1) {
        return { guide, position: [start[0] + t * segment[0], start[1] + t * segment[1], 0] };
      }
    }
  }
  return null;
}

/**
 * A position on a curve, drawn as `screen` if that is known: where a guide in reach of the pointer crosses the curve near
 * it, on both, else `nearestOnIt`, the snap to the point of the curve nearest the pointer.
 */
function onCurve(
  nearestOnIt: Snap,
  screen: readonly (ScreenPoint | null)[] | null,
  guides: readonly Guide[],
  at: ScreenPoint,
  toSketch: ToSketch,
): Snap {
  const free = toSketch(at);
  const pixel = free && pixelAt(at, free, toSketch);
  const crossing = screen && free && pixel !== null && crossingOn(screen, inReach(free, pixel, guides), at, toSketch);
  return crossing ? onGuides(crossing.position, nearestOnIt.target, [crossing.guide]) : nearestOnIt;
}

/** The position on the ray of the angle raster nearest to a free position, if that is within reach. */
function onAngleRaster(free: SketchPosition, anchor: SketchPosition, pixel: number): Snap | null {
  const offset = sub(onPlane(free), onPlane(anchor));
  const tolerance = INFERENCE_PX * pixel;
  if (Math.hypot(offset[0], offset[1]) <= tolerance) {
    return null;
  }
  const angle = Math.round(Math.atan2(offset[1], offset[0]) / ANGLE_STEP) * ANGLE_STEP;
  const direction: Planar = [Math.cos(angle), Math.sin(angle)];
  if (Math.abs(cross(offset, direction)) >= tolerance) {
    return null;
  }
  const along = dot(offset, direction);
  return {
    position: [anchor[0] + along * direction[0], anchor[1] + along * direction[1], 0],
    target: { kind: 'free' },
    inference: { kind: 'angle' },
    alignments: [],
    paths: [],
    guideOrigins: [anchor],
  };
}

/** A position with nothing to snap to: on the guides in reach, else on the angle raster, else on the grid. */
function infer(
  at: ScreenPoint,
  free: SketchPosition,
  anchor: SketchPosition | null,
  guides: readonly Guide[],
  options: SnapOptions,
  toSketch: ToSketch,
): Snap {
  const target: SnapTarget = { kind: 'free' };
  const pixel = pixelAt(at, free, toSketch);
  if (pixel === null) {
    return plain(free, target);
  }
  const [first, ...others] = inReach(free, pixel, guides);
  if (first) {
    // Two guides through one origin meet where the line starts, which is no position to go to.
    for (const other of others) {
      const position = other.origin === first.origin ? null : meeting(first, other);
      if (position) {
        return onGuides(position, target, [first, other]);
      }
    }
    return onGuides(footOn(first, free), target, [first]);
  }
  const raster = options.angleRaster && anchor ? onAngleRaster(free, anchor, pixel) : null;
  if (raster) {
    return raster;
  }
  return plain(options.grid ? nearestOnGrid(free, gridStep(pixel)) : free, target);
}

/** The points where a straight line meets a circle, as the distances along the line from `origin`. */
function lineOnCircle(
  origin: SketchPosition,
  direction: Planar,
  center: SketchPosition,
  radius: number,
): readonly number[] {
  const offset = sub(onPlane(origin), onPlane(center));
  const middle = -dot(offset, direction);
  const beside = cross(offset, direction);
  const square = radius * radius - beside * beside;
  if (square < 0) {
    return [];
  }
  const half = Math.sqrt(square);
  return [middle - half, middle + half];
}

/** The point of `along` on a line nearest to a position, as a position. */
function nearestAlong(
  origin: SketchPosition,
  direction: Planar,
  along: readonly number[],
  near: SketchPosition,
): SketchPosition | null {
  let best: SketchPosition | null = null;
  let bestDistance = Infinity;
  for (const t of along) {
    const position: SketchPosition = [origin[0] + t * direction[0], origin[1] + t * direction[1], 0];
    const distance = Math.hypot(position[0] - near[0], position[1] - near[1]);
    if (distance < bestDistance) {
      best = position;
      bestDistance = distance;
    }
  }
  return best;
}

/** Where a curve as drawn meets a circle near a screen position, in the sketch's coordinates. */
function curveOnCircle(
  curve: readonly (ScreenPoint | null)[],
  scope: Extract<SnapScope, { kind: 'circle' }>,
  at: ScreenPoint,
  near: SketchPosition,
  toSketch: ToSketch,
): SketchPosition | null {
  for (let i = 1; i < curve.length; i++) {
    const a = curve[i - 1];
    const b = curve[i];
    if (!a || !b || nearestOnSegment(at, a, b).distance > POINT_PICK_RADIUS) {
      continue;
    }
    const start = toSketch(a);
    const end = toSketch(b);
    if (!start || !end) {
      continue;
    }
    const segment = sub(onPlane(end), onPlane(start));
    const length = Math.hypot(segment[0], segment[1]);
    if (length === 0) {
      continue;
    }
    const direction = unit(segment, X_DIRECTION);
    const within = lineOnCircle(start, direction, scope.center, scope.radius).filter((t) => t >= 0 && t <= length);
    const position = nearestAlong(start, direction, within, near);
    if (position) {
      return position;
    }
  }
  return null;
}

/**
 * Snaps a position whose scope is a circle: the pointer stands for its image on the circle, seen from the centre, and
 * only what meets the circle near that image is a target. Without one it is the image itself.
 */
function snapOnCircle(
  at: ScreenPoint,
  index: ScreenIndex,
  toSketch: ToSketch,
  model: ModelPick,
  options: SnapOptions,
  scope: Extract<SnapScope, { kind: 'circle' }>,
): Snap | null {
  const free = toSketch(at);
  if (!free) {
    return null;
  }
  const { center, radius } = scope;
  const offset = sub(onPlane(free), onPlane(center));
  const length = Math.hypot(offset[0], offset[1]);
  if (length === 0) {
    return plain(free, { kind: 'free' });
  }
  const image: SketchPosition = [
    center[0] + (offset[0] * radius) / length,
    center[1] + (offset[1] * radius) / length,
    0,
  ];
  const screen = options.toScreen(image);
  const pixel = screen && pixelAt(screen, image, toSketch);
  if (!screen || pixel === null) {
    return plain(image, { kind: 'free' });
  }
  const fits = ({ position }: { readonly position: SketchPosition }) =>
    Math.abs(Math.hypot(position[0] - center[0], position[1] - center[1]) - radius) <= ON_CIRCLE_PX * pixel;
  const picked = model(screen);
  const fitting: ScreenIndex = {
    ...index,
    points: index.points.filter(fits),
    midpoints: index.midpoints.filter(fits),
    snapPoints: index.snapPoints.filter(fits),
  };
  const point = onPoint(screen, fitting, picked && fits(picked) ? picked : null, options);
  if (point) {
    return point;
  }
  for (const curve of index.curves) {
    const position = curveOnCircle(curve.screen, scope, screen, image, toSketch);
    if (position) {
      return plain(position, { kind: 'curve', curve: curve.name, turn: curve.turn });
    }
  }
  if (picked?.kind === 'curve' && picked.screen) {
    const position = curveOnCircle(picked.screen, scope, screen, image, toSketch);
    if (position) {
      return plain(position, { kind: 'curve', curve: picked.name, turn: 0 });
    }
  }
  for (const guide of inReach(image, pixel, guidesOf(null, options))) {
    const along = lineOnCircle(guide.origin, guide.direction, center, radius).filter((t) => !guide.path || t > 0);
    const position = nearestAlong(guide.origin, guide.direction, along, image);
    if (position) {
      return onGuides(position, { kind: 'free' }, [guide]);
    }
  }
  return plain(image, { kind: 'free' });
}

/**
 * Snaps a screen position.
 *
 * # Preconditions
 * `index` is the sketch as drawn in the last frame; `anchor` is the position the tool draws from, or none; `model`
 * picks in the view of the model before the sketch.
 *
 * # Errors
 * Returns none if the screen position has no point in the sketch's plane (the view looks along the plane).
 *
 * # Cost
 * O(points + segments of the drawn sketch + offered points), and one pick in the model.
 */
export function snap(
  at: ScreenPoint,
  drawn: ScreenIndex,
  toSketch: ToSketch,
  anchor: SketchPosition | null,
  model: ModelPick = NO_MODEL,
  options: SnapOptions = NO_OPTIONS,
): Snap | null {
  const { scope } = options;
  if (options.suppressed || scope.kind === 'nothing') {
    const position = toSketch(at);
    return position && plain(position, { kind: 'free' });
  }
  const index = targetsOf(drawn, options.excluded);
  if (scope.kind === 'circle') {
    return snapOnCircle(at, index, toSketch, model, options, scope);
  }
  const picked = model(at);
  if (scope.kind === 'points') {
    return onExistingPoint(at, index, picked, toSketch);
  }
  const point = onPoint(at, index, picked, options);
  if (point) {
    return point;
  }
  const guides = guidesOf(anchor, options);
  const curve = curveMeant(at, index, picked);
  if (curve?.of === 'sketch') {
    const { name, turn, screen } = curve.curve;
    const position = toSketch(curve.at);
    if (position) {
      return onCurve(plain(position, { kind: 'curve', curve: name, turn }), screen, guides, at, toSketch);
    }
  } else if (curve) {
    const { name, position, source, screen } = curve.picked;
    // The pointer stands for its image on the image of the curve, where the guides lie.
    const image = options.toScreen(position) ?? at;
    const on = imaged(position, source, { kind: 'curve', curve: name, turn: 0 });
    return onCurve(on, screen ?? null, guides, image, toSketch);
  }
  const free = toSketch(at);
  return free && infer(at, free, anchor, guides, options, toSketch);
}

/** The inference of following an axis of the sketch's frame. */
const ALONG: readonly Inference[] = [{ kind: 'horizontal' }, { kind: 'vertical' }, { kind: 'depth' }];

/** What a pointer in a 3D sketch follows besides what is drawn: the axes through the anchor. */
export interface SpaceOptions {
  /** The axis through the anchor the pointer follows at a screen position, or none (see `axisNear`). */
  readonly axisAt: (at: ScreenPoint, anchor: SketchPosition) => AxisIndex | null;
  /** The position on an axis through the anchor nearest the pointer, or none where the axis runs along the view. */
  readonly onAxis: (at: ScreenPoint, anchor: SketchPosition, axis: AxisIndex) => SketchPosition | null;
  /** The size of a pixel of the view, in millimetres. */
  readonly pixel: number;
}

/**
 * Snaps a screen position in a 3D sketch, as the plane does where it means something in space: to the point within reach
 * that is meant, else to an axis of the frame through the anchor (along x, y or z, which makes its relation), else to the
 * curve of the sketch or of the model that is meant, at the point under the pointer, else to the free position on the
 * work plane (`toSketch`). Where the axis meets the curve under the pointer, no farther from it in space than a guide
 * reaches, the position keeps both; elsewhere the curve lies in front of the axis or behind it, and the position is on
 * the axis alone. Guides of the plane (alignments, directions, paths, the angle raster, the grid) and the points the
 * kernel offers in a plane have no place here.
 *
 * # Parameters
 * - `anchor`: where the axes pass through: what the tool draws from, or where it took hold of what it moves.
 *
 * # Preconditions
 * As for `snap`; `toSketch` puts a position on the work plane, the curves of `drawn` have their positions.
 *
 * # Cost
 * O(points + segments of the drawn sketch), one pick in the model and three projections for the axes.
 */
export function snapInSpace(
  at: ScreenPoint,
  drawn: ScreenIndex,
  toSketch: ToSketch,
  anchor: SketchPosition | null,
  model: ModelPick,
  options: SnapOptions,
  space: SpaceOptions,
): Snap | null {
  if (options.suppressed) {
    const position = toSketch(at);
    return position && plain(position, { kind: 'free' });
  }
  const takesObjects = options.scope.kind === 'everything' || options.scope.kind === 'points';
  const index = takesObjects ? targetsOf(drawn, options.excluded) : EMPTY_INDEX;
  const picked = takesObjects ? model(at) : null;
  if (options.scope.kind === 'points') {
    return onExistingPoint(at, index, picked, toSketch);
  }
  const point = onPoint(at, index, picked, options);
  if (point) {
    return point;
  }
  const curve = curveMeant(at, index, picked);
  const on = curve && spaceCurve(curve);
  const axis = anchor && space.axisAt(at, anchor);
  const along = anchor && axis !== null ? space.onAxis(at, anchor, axis) : null;
  if (anchor && axis !== null && along) {
    const meets = on !== null && vec3.length(vec3.sub(along, on.position)) <= INFERENCE_PX * space.pixel;
    return {
      ...plain(along, meets ? on.target : { kind: 'free' }),
      inference: ALONG[axis] ?? null,
      guideOrigins: [anchor],
    };
  }
  if (on) {
    return on;
  }
  const free = toSketch(at);
  return free && plain(free, { kind: 'free' });
}

/** The snap to a curve in space, at the point of it under the pointer; none where the drawn curve has no positions. */
function spaceCurve(found: FoundCurve): Snap | null {
  if (found.of === 'model') {
    return plain(found.picked.position, { kind: 'curve', curve: found.picked.name, turn: 0 });
  }
  const { curve, position } = found;
  return position && plain(position, { kind: 'curve', curve: curve.name, turn: curve.turn });
}

/**
 * The object of the sketch or the model a snap shows the user as taken: the point or the curve it snapped to, of a point
 * the kernel offers its curve (the first of a crossing), and on a free position the curve it runs along, across or
 * tangent to, or whose path it follows; none if it takes none.
 */
export function objectOf({ target, inference, paths }: Snap): NameId | null {
  const [taken] = namesOf(target);
  if (taken !== undefined || target.kind !== 'free') {
    return taken ?? null;
  }
  return inference && 'curve' in inference ? inference.curve : (paths[0]?.curve ?? null);
}

/** A point under the pointer, as `hitTest` finds it. */
type FoundPoint = Found & { readonly name: NameId; readonly turn: number };

/**
 * What lies under a screen position: a label, else a point, else an axis of the origin (the origin, which a point lying
 * on it would cover), else a curve, else a face or a plane of the model. Of points and of curves the one meant is found
 * as `snap` finds it: the nearest, and of those that cannot be aimed apart one of the sketch before one of the model,
 * and a curve before a leg of one.
 * What the click `prefers` goes before what it does not, e.g. what the tool can change: of several points of the sketch
 * that cannot be aimed apart, of several curves in reach, and a curve before a point the click has no use for, as the
 * end of a line for a tool that takes lines, and before an axis of the origin that is drawn on it. Without any in reach
 * it means the nearest, whatever it is.
 *
 * # Cost
 * O(labels + points + segments of the drawn sketch), and one pick in the model.
 */
export function hitTest(
  at: ScreenPoint,
  index: ScreenIndex,
  toSketch: ToSketch,
  model: ModelPick = NO_MODEL,
  prefers: ((object: NameId) => boolean) | null = null,
): SketchHit | null {
  const label = index.labels.find((candidate) => inBox(candidate.box, at));
  if (label) {
    return { kind: 'label', constraint: label.constraint };
  }
  const picked = model(at);
  const nearestDrawn = nearest(index.points, at, POINT_PICK_RADIUS);
  const drawn =
    (nearestDrawn &&
      prefers &&
      nearest(
        index.points.filter(
          ({ name, screen }) => screenDistance(screen, nearestDrawn.screen) <= SAME_AIM_PX && prefers(name),
        ),
        at,
        POINT_PICK_RADIUS,
      )) ??
    nearestDrawn;
  const point = meant<FoundPoint>(at, [
    drawn && { at: drawn.screen, name: drawn.name, turn: drawn.turn },
    picked?.kind === 'point' ? { at: picked.seen, name: picked.name, turn: 0 } : null,
  ]);
  if (point && (!prefers || prefers(point.name))) {
    return { kind: 'point', name: point.name, turn: point.turn };
  }
  const preferred =
    prefers &&
    curveMeant(
      at,
      { ...index, curves: index.curves.filter(({ name }) => prefers(name)) },
      picked?.kind === 'curve' && prefers(picked.name) ? picked : null,
    );
  if (point && !preferred) {
    return { kind: 'point', name: point.name, turn: point.turn };
  }
  // The origin's mark is drawn on the main turn.
  const { origin } = index;
  if (
    !preferred &&
    origin?.ends.some((end) => nearestOnSegment(at, origin.screen, end).distance <= CURVE_PICK_RADIUS)
  ) {
    return { kind: 'point', name: origin.name, turn: 0 };
  }
  const curve = preferred ?? curveMeant(at, index, picked);
  if (curve?.of === 'model') {
    return { kind: 'curve', name: curve.picked.name, turn: 0, position: curve.picked.position };
  }
  const position = curve && (curve.position ?? toSketch(curve.at));
  if (curve && position) {
    return { kind: 'curve', name: curve.curve.name, turn: curve.curve.turn, position };
  }
  return picked?.kind === 'plane' || picked?.kind === 'face' ? { kind: picked.kind, name: picked.name } : null;
}
