// Snapping of the pointer in the sketch, in pixels on the screen, in one order of priority: an existing point, the
// middle of a line, a point of the model (a vertex, a point of an earlier sketch), a point the kernel offers (an
// intersection, a quadrant, a tangent point, a foot, the middle or centre of an edge), a curve, a curve of the model (an
// edge, a curve of an earlier sketch), and else the free position.
//
// Guides are lines through the anchor and through points the pointer touched (the horizontal and vertical of each, the
// directions the tool gives), and the paths that go on from the ends of lines and arcs, near those ends. A position within reach of a guide lies on it, and where two guides meet it lies on both;
// a position on a curve near a guide lies where the guide crosses the curve, so that it keeps both. Without a guide in
// reach, the angle raster and then the grid pull at it, if they are on. Holding Ctrl gives the free position.
//
// A tool can narrow this (`SnapScope`): where a click only sets a value, no point, only existing points mean anything;
// where the end of an arc can only lie on a circle, the pointer stands for its image on the circle, and only what meets
// the circle there is a target, so that snapping never changes the radius.
//
// What the pointer snapped to becomes a relation when the tool creates its objects (the existing point is reused, a
// point on a curve gets `PointOnCurve`, ...); the kernel solves them, so a position here is only where it starts. An
// object of the model before the sketch is named like an object of the sketch: the kernel takes its reference geometry
// into the sketch.
import type { NameId, Revived, SnapKindView } from '@purrametric/protocol';
import type { SketchPosition } from '@purrametric/store';
import { CURVE_PICK_RADIUS, nearestOnSegment, POINT_PICK_RADIUS, type ScreenPoint } from '@purrametric/viewer/api';

import { gridStep, nearestOnGrid } from './grid';
import { cross, dot, onPlane, type Planar, sub, unit, X_DIRECTION, Y_DIRECTION } from './planar';
import { inBox, nearest, nearestCurve, type ScreenIndex } from './screen-index';
import type { AxisIndex } from './space';

/**
 * How far in pixels the pointer may be off a guide to be pulled onto it, and how far it must be from the guide's origin
 * along the guide for that (closer, every direction is nearly each).
 */
export const INFERENCE_PX = 7;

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

/** What the pointer snapped to. */
export type SnapTarget =
  | { readonly kind: 'point'; readonly point: NameId }
  | { readonly kind: 'midpoint'; readonly line: NameId }
  | { readonly kind: 'curve'; readonly curve: NameId }
  /** A point the kernel offers, which says what it is. */
  | { readonly kind: 'offered'; readonly offered: Revived<SnapKindView> }
  | { readonly kind: 'free' };

/**
 * How the segment from the anchor to a position lies: along an axis (x, y, and in a 3D sketch z: `depth`), along or
 * across a line, tangent to a curve, which each make the relation of their name; or on the angle raster, which makes
 * none.
 */
export type Inference =
  | { readonly kind: 'horizontal' | 'vertical' | 'depth' }
  | { readonly kind: 'parallel' | 'perpendicular' | 'tangent'; readonly curve: NameId }
  | { readonly kind: 'angle' };

/** A position aligned with a point: it has the y of the point (`horizontal`) or its x (`vertical`). */
export interface Alignment {
  readonly axis: 'horizontal' | 'vertical';
  readonly point: NameId;
}

/**
 * A position on the path that goes on from an end of a curve: on the straight extension of a line, or on the tangent at
 * the end of an arc.
 */
export interface PathFollow {
  /** The line or arc. */
  readonly curve: NameId;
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
  /** Where the guides it lies on start, which they are drawn from. */
  readonly guideOrigins: readonly SketchPosition[];
}

/** A direction a line from the anchor can follow, with what following it means; `direction` has length 1. */
export interface Direction {
  readonly inference: Inference;
  readonly direction: Planar;
}

/** A point a position can align with. */
export interface AlignmentPoint {
  readonly name: NameId;
  readonly position: SketchPosition;
}

/** Turns a screen position into the sketch's coordinates, or none if the view looks along the plane there. */
export type ToSketch = (at: ScreenPoint) => SketchPosition | null;

/**
 * What lies under the pointer, without snapping: for selecting, trimming and dimensioning. A point or a curve may be
 * an object of the model before the sketch; a face is always one, which can only be selected (e.g. to convert it); so
 * is a plane, a construction plane of the model or a plane of the frame of a 3D sketch (to put points and lines on it).
 */
export type SketchHit =
  | { readonly kind: 'point'; readonly name: NameId }
  /**
   * A curve, with the position of the hit: the point of the curve under the pointer where the drawn curve has its
   * positions (in a 3D sketch off the work plane), else where the pointer meets the plane positions go on.
   */
  | { readonly kind: 'curve'; readonly name: NameId; readonly position: SketchPosition }
  | { readonly kind: 'label'; readonly constraint: NameId }
  | { readonly kind: 'face'; readonly name: NameId }
  | { readonly kind: 'plane'; readonly name: NameId };

/**
 * An object under the pointer that the sketch does not draw: a vertex or a point of an earlier sketch (`point`), an
 * edge or a curve of an earlier sketch (`curve`), a face, or a plane (a construction plane, or a base plane as the plane
 * of the frame of a 3D sketch it is); with the position in the sketch's plane under the point picked.
 */
export interface ModelTarget {
  readonly kind: 'point' | 'curve' | 'face' | 'plane';
  readonly name: NameId;
  readonly position: SketchPosition;
  /** A curve's polyline on the screen, where it is known, which a guide can cross; none where a point lies behind. */
  readonly screen?: readonly (ScreenPoint | null)[];
}

/** What of the model before the sketch lies under a screen position (the viewer's pick), or none. */
export type ModelPick = (at: ScreenPoint) => ModelTarget | null;

/** A pick that finds nothing, where no model is shown. */
export const NO_MODEL: ModelPick = () => null;

/** What a position can snap to: everything, only existing points, or what lies on a circle. */
export type SnapScope =
  | { readonly kind: 'everything' }
  | { readonly kind: 'points' }
  | { readonly kind: 'circle'; readonly center: SketchPosition; readonly radius: number };

/** Everything. */
export const WHOLE_SCOPE: SnapScope = { kind: 'everything' };

/** What else snapping depends on besides the sketch on the screen. */
export interface SnapOptions {
  /** Whether snapping is off for this position (Ctrl held): it is the free position, which makes no relation. */
  readonly suppressed: boolean;
  /** Objects that are no targets: what is being dragged and what hangs on it. */
  readonly excluded: ReadonlySet<NameId>;
  /** The points positions align with. */
  readonly alignWith: readonly AlignmentPoint[];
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
  /** The screen position of a position of the sketch, or none behind the camera; needed for a circle as the scope. */
  readonly toScreen: (position: SketchPosition) => ScreenPoint | null;
}

/** Nothing else. */
export const NO_OPTIONS: SnapOptions = {
  suppressed: false,
  excluded: new Set(),
  alignWith: [],
  directions: [],
  paths: [],
  angleRaster: false,
  grid: false,
  scope: WHOLE_SCOPE,
  toScreen: () => null,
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

/** The kernel's point says which curves it hangs on. */
function offeredCurves(offered: Revived<SnapKindView>): readonly NameId[] {
  return offered.type === 'intersection' ? [offered.curveA, offered.curveB] : [offered.curve];
}

/** The index without the excluded objects. */
function without(index: ScreenIndex, excluded: ReadonlySet<NameId>): ScreenIndex {
  if (excluded.size === 0) {
    return index;
  }
  return {
    ...index,
    points: index.points.filter((point) => !excluded.has(point.name)),
    curves: index.curves.filter((curve) => !excluded.has(curve.name)),
    midpoints: index.midpoints.filter((middle) => !excluded.has(middle.line)),
    snapPoints: index.snapPoints.filter((point) => !offeredCurves(point.offered).some((name) => excluded.has(name))),
  };
}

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
  for (const { name, position } of options.alignWith) {
    if (options.excluded.has(name) || (anchor && position[0] === anchor[0] && position[1] === anchor[1])) {
      continue;
    }
    guides.push(
      {
        origin: position,
        direction: X_DIRECTION,
        alignment: { axis: 'horizontal', point: name },
      },
      {
        origin: position,
        direction: Y_DIRECTION,
        alignment: { axis: 'vertical', point: name },
      },
    );
  }
  for (const { curve, straight, origin, direction } of options.paths) {
    if (!options.excluded.has(curve) && !(anchor && origin[0] === anchor[0] && origin[1] === anchor[1])) {
      guides.push({ origin, direction, path: { curve, straight } });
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

/** A position on a curve, on the guide in reach that crosses it there if there is one. */
function onCurve(
  curve: NameId,
  position: SketchPosition,
  screen: readonly (ScreenPoint | null)[] | null,
  guides: readonly Guide[],
  at: ScreenPoint,
  toSketch: ToSketch,
): Snap {
  const target: SnapTarget = { kind: 'curve', curve };
  const free = toSketch(at);
  const pixel = free && pixelAt(at, free, toSketch);
  const crossing = screen && free && pixel !== null && crossingOn(screen, inReach(free, pixel, guides), at, toSketch);
  return crossing ? onGuides(crossing.position, target, [crossing.guide]) : plain(position, target);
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
  const point = nearest(index.points.filter(fits), screen, POINT_PICK_RADIUS);
  if (point) {
    return plain(point.position, { kind: 'point', point: point.name });
  }
  const middle = nearest(index.midpoints.filter(fits), screen, POINT_PICK_RADIUS);
  if (middle) {
    return plain(middle.position, { kind: 'midpoint', line: middle.line });
  }
  const picked = model(screen);
  if (picked?.kind === 'point' && fits(picked)) {
    return plain(picked.position, { kind: 'point', point: picked.name });
  }
  const offered = nearest(index.snapPoints.filter(fits), screen, POINT_PICK_RADIUS);
  if (offered) {
    return plain(offered.position, { kind: 'offered', offered: offered.offered });
  }
  for (const curve of index.curves) {
    const position = curveOnCircle(curve.screen, scope, screen, image, toSketch);
    if (position) {
      return plain(position, { kind: 'curve', curve: curve.name });
    }
  }
  if (picked?.kind === 'curve' && picked.screen) {
    const position = curveOnCircle(picked.screen, scope, screen, image, toSketch);
    if (position) {
      return plain(position, { kind: 'curve', curve: picked.name });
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
  if (options.suppressed) {
    const position = toSketch(at);
    return position && plain(position, { kind: 'free' });
  }
  const index = without(drawn, options.excluded);
  const { scope } = options;
  if (scope.kind === 'circle') {
    return snapOnCircle(at, index, toSketch, model, options, scope);
  }
  const point = nearest(index.points, at, POINT_PICK_RADIUS);
  if (point) {
    return plain(point.position, { kind: 'point', point: point.name });
  }
  if (scope.kind === 'points') {
    const vertex = model(at);
    if (vertex?.kind === 'point') {
      return plain(vertex.position, { kind: 'point', point: vertex.name });
    }
    const position = toSketch(at);
    return position && plain(position, { kind: 'free' });
  }
  const middle = nearest(index.midpoints, at, POINT_PICK_RADIUS);
  if (middle) {
    return plain(middle.position, { kind: 'midpoint', line: middle.line });
  }
  const picked = model(at);
  if (picked?.kind === 'point') {
    return plain(picked.position, { kind: 'point', point: picked.name });
  }
  const offered = nearest(index.snapPoints, at, POINT_PICK_RADIUS);
  if (offered) {
    return plain(offered.position, { kind: 'offered', offered: offered.offered });
  }
  const guides = guidesOf(anchor, options);
  const curve = nearestCurve(index, at, CURVE_PICK_RADIUS);
  const nearestPosition = curve && toSketch(curve.point);
  if (curve && nearestPosition) {
    const screen = index.curves.find((candidate) => candidate.name === curve.name)?.screen ?? null;
    return onCurve(curve.name, nearestPosition, screen, guides, at, toSketch);
  }
  if (picked?.kind === 'curve') {
    return onCurve(picked.name, picked.position, picked.screen ?? null, guides, at, toSketch);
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
}

/**
 * Snaps a screen position in a 3D sketch, in the order of priority of the plane where it means something in space: an
 * existing point, the middle of a line, a point of the model, then an axis of the frame through the anchor (along x, y
 * or z, which makes its relation), then a curve of the sketch or of the model at the point under the pointer, and else
 * the free position on the work plane (`toSketch`). Guides of the plane (alignments, directions, paths, the angle
 * raster, the grid) and the points the kernel offers in a plane have no place here.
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
  const index = without(drawn, options.excluded);
  const point = nearest(index.points, at, POINT_PICK_RADIUS);
  if (point) {
    return plain(point.position, { kind: 'point', point: point.name });
  }
  const picked = model(at);
  if (options.scope.kind === 'points') {
    const position = picked?.kind === 'point' ? null : toSketch(at);
    return picked?.kind === 'point'
      ? plain(picked.position, { kind: 'point', point: picked.name })
      : position && plain(position, { kind: 'free' });
  }
  const middle = nearest(index.midpoints, at, POINT_PICK_RADIUS);
  if (middle) {
    return plain(middle.position, { kind: 'midpoint', line: middle.line });
  }
  if (picked?.kind === 'point') {
    return plain(picked.position, { kind: 'point', point: picked.name });
  }
  const axis = anchor && space.axisAt(at, anchor);
  const along = anchor && axis !== null ? space.onAxis(at, anchor, axis) : null;
  if (anchor && axis !== null && along) {
    return { ...plain(along, { kind: 'free' }), inference: ALONG[axis] ?? null, guideOrigins: [anchor] };
  }
  const curve = nearestCurve(index, at, CURVE_PICK_RADIUS);
  if (curve?.position) {
    return plain(curve.position, { kind: 'curve', curve: curve.name });
  }
  if (picked?.kind === 'curve') {
    return plain(picked.position, { kind: 'curve', curve: picked.name });
  }
  const free = toSketch(at);
  return free && plain(free, { kind: 'free' });
}

/**
 * What lies under a screen position: a label, else a point, else an axis of the origin (the origin, which a point lying
 * on it would cover), else a point of the model, else a curve, else a curve of the model, else a face or a plane of it.
 *
 * # Cost
 * O(labels + points + segments of the drawn sketch), and one pick in the model.
 */
export function hitTest(
  at: ScreenPoint,
  index: ScreenIndex,
  toSketch: ToSketch,
  model: ModelPick = NO_MODEL,
): SketchHit | null {
  const label = index.labels.find((candidate) => inBox(candidate.box, at));
  if (label) {
    return { kind: 'label', constraint: label.constraint };
  }
  const point = nearest(index.points, at, POINT_PICK_RADIUS);
  if (point) {
    return { kind: 'point', name: point.name };
  }
  const { origin } = index;
  if (origin && origin.ends.some((end) => nearestOnSegment(at, origin.screen, end).distance <= CURVE_PICK_RADIUS)) {
    return { kind: 'point', name: origin.name };
  }
  const picked = model(at);
  if (picked?.kind === 'point') {
    return { kind: 'point', name: picked.name };
  }
  const curve = nearestCurve(index, at, CURVE_PICK_RADIUS);
  const position = curve && (curve.position ?? toSketch(curve.point));
  if (curve && position) {
    return { kind: 'curve', name: curve.name, position };
  }
  if (picked === null) {
    return null;
  }
  if (picked.kind === 'curve') {
    return { kind: 'curve', name: picked.name, position: picked.position };
  }
  return picked.kind === 'plane' ? { kind: 'plane', name: picked.name } : { kind: 'face', name: picked.name };
}
