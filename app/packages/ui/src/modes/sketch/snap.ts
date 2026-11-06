// Snapping of the pointer in the sketch, in pixels on the screen, in one order of priority: an existing point, the
// middle of a line, a vertex of the model, a point the kernel offers (an intersection, a quadrant, a tangent point, a
// foot, the middle or centre of an edge), a curve, an edge of the model, and else the free position.
//
// Guides are lines through the anchor and through points the user rested on (the horizontal and vertical of each, the
// directions the tool gives). A position within reach of a guide lies on it, and where two guides meet it lies on both;
// a position on a curve near a guide lies where the guide crosses the curve, so that it keeps both. Without a guide in
// reach, the angle raster and then the grid pull at it, if they are on. Holding Ctrl gives the free position.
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
 * How the segment from the anchor to a position lies: along an axis, along or across a line, tangent to a curve, which
 * each make the relation of their name; or on the angle raster, which makes none.
 */
export type Inference =
  | { readonly kind: 'horizontal' | 'vertical' }
  | { readonly kind: 'parallel' | 'perpendicular' | 'tangent'; readonly curve: NameId }
  | { readonly kind: 'angle' };

/** A position aligned with a point: it has the y of the point (`horizontal`) or its x (`vertical`). */
export interface Alignment {
  readonly axis: 'horizontal' | 'vertical';
  readonly point: NameId;
  /** Where the point is, which the guide is drawn from. */
  readonly from: SketchPosition;
}

/** A snapped position. */
export interface Snap {
  readonly position: SketchPosition;
  readonly target: SnapTarget;
  readonly inference: Inference | null;
  /** The points it is aligned with. */
  readonly alignments: readonly Alignment[];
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
 * an object of the model before the sketch; a face is always one, which can only be selected (e.g. to convert it).
 */
export type SketchHit =
  | { readonly kind: 'point'; readonly name: NameId }
  | { readonly kind: 'curve'; readonly name: NameId; readonly position: SketchPosition }
  | { readonly kind: 'label'; readonly constraint: NameId }
  | { readonly kind: 'face'; readonly name: NameId };

/**
 * An object of the model before the sketch under the pointer: a vertex (`point`), an edge or a curve of an earlier
 * sketch (`curve`), or a face; with the position in the sketch's plane under the point picked.
 */
export interface ModelTarget {
  readonly kind: 'point' | 'curve' | 'face';
  readonly name: NameId;
  readonly position: SketchPosition;
  /** A curve's polyline on the screen, where it is known, which a guide can cross; none where a point lies behind. */
  readonly screen?: readonly (ScreenPoint | null)[];
}

/** What of the model before the sketch lies under a screen position (the viewer's pick), or none. */
export type ModelPick = (at: ScreenPoint) => ModelTarget | null;

/** A pick that finds nothing, where no model is shown. */
export const NO_MODEL: ModelPick = () => null;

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
  /** Whether the segment from the anchor is pulled onto the angle raster. */
  readonly angleRaster: boolean;
  /** Whether a free position is pulled onto the grid. */
  readonly grid: boolean;
}

/** Nothing else. */
export const NO_OPTIONS: SnapOptions = {
  suppressed: false,
  excluded: new Set(),
  alignWith: [],
  directions: [],
  angleRaster: false,
  grid: false,
};

/** A line a position can be pulled onto, and what lying on it means. */
interface Guide {
  readonly origin: SketchPosition;
  readonly direction: Planar;
  readonly inference?: Inference;
  readonly alignment?: Alignment;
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
        alignment: { axis: 'horizontal', point: name, from: position },
      },
      {
        origin: position,
        direction: Y_DIRECTION,
        alignment: { axis: 'vertical', point: name, from: position },
      },
    );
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
    if (distance < tolerance && Math.abs(dot(offset, guide.direction)) > tolerance) {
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
  };
}

/** A snapped position that has no guide. */
function plain(position: SketchPosition, target: SnapTarget): Snap {
  return { position, target, inference: null, alignments: [] };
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
  const point = nearest(index.points, at, POINT_PICK_RADIUS);
  if (point) {
    return plain(point.position, { kind: 'point', point: point.name });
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

/**
 * What lies under a screen position: a label, else a point, else an axis of the origin (the origin, which a point lying
 * on it would cover), else a vertex of the model, else a curve, else an edge of the model, else a face of it.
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
  const position = curve && toSketch(curve.point);
  if (curve && position) {
    return { kind: 'curve', name: curve.name, position };
  }
  if (picked === null) {
    return null;
  }
  return picked.kind === 'curve'
    ? { kind: 'curve', name: picked.name, position: picked.position }
    : { kind: 'face', name: picked.name };
}
