// The pointer in a 3D sketch: the three work planes of the sketch's frame (XY, YZ and ZX) through a point, on which a
// position under the pointer lies, the axes of the frame through a point, which it can follow, and the conversion
// between the sketch's coordinates and the world. The UI computes no geometry of the model here, only pointing.
import type { FrameView, Revived } from '@purrametric/protocol';
import type { SketchPosition } from '@purrametric/store';
import { type ScreenPoint, vec3 } from '@purrametric/viewer/api';

import type { Planar } from './planar';

/** A work plane of a 3D sketch, by the axes of the sketch's frame it holds. */
export type WorkPlane = 'xy' | 'yz' | 'zx';

/** The work planes in the order Tab steps through them. */
export const WORK_PLANES: readonly WorkPlane[] = ['xy', 'yz', 'zx'];

/** An axis of the sketch's frame by the index of its coordinate. */
export type AxisIndex = 0 | 1 | 2;

/** The three axes of the sketch's frame. */
export const AXES: readonly AxisIndex[] = [0, 1, 2];

/** The axes of a work plane: the two in it, in the order of its name, and the one across it. */
const PLANE_AXES: Readonly<
  Record<WorkPlane, { readonly first: AxisIndex; readonly second: AxisIndex; readonly normal: AxisIndex }>
> = {
  xy: { first: 0, second: 1, normal: 2 },
  yz: { first: 1, second: 2, normal: 0 },
  zx: { first: 2, second: 0, normal: 1 },
};

/** The axes of the work plane `plane`: the two in it, in the order of its name, and the one across it. */
export function workPlaneAxes(plane: WorkPlane): (typeof PLANE_AXES)[WorkPlane] {
  return PLANE_AXES[plane];
}

/**
 * The absolute cosine between the view direction and the normal of a work plane below which the plane is seen edge-on
 * and a position on it under the pointer goes far with every pixel: a third is an angle of about 19° between the plane
 * and the line of sight, where one pixel on the screen is three on the plane, as far as the kernel lets anything go with
 * what is dragged. One of the three planes always faces the view more, with a cosine of 1/√3 at least.
 */
export const EDGE_ON = 1 / 3;

/** The unit vector along an axis of the sketch's frame, in its coordinates. */
export function axisVector(axis: AxisIndex): SketchPosition {
  return [axis === 0 ? 1 : 0, axis === 1 ? 1 : 0, axis === 2 ? 1 : 0];
}

/** The work plane after `plane` in the order of Tab. */
export function nextWorkPlane(plane: WorkPlane): WorkPlane {
  return WORK_PLANES[(WORK_PLANES.indexOf(plane) + 1) % WORK_PLANES.length] ?? 'xy';
}

/**
 * The work plane positions go on: `chosen`, unless it is seen edge-on from the direction `view` (in the sketch's
 * coordinates, see [`EDGE_ON`]); then the plane that faces the view most, the first of equal ones.
 */
export function shownWorkPlane(chosen: WorkPlane, view: SketchPosition): WorkPlane {
  const facing = (plane: WorkPlane) => Math.abs(view[PLANE_AXES[plane].normal]);
  if (facing(chosen) >= EDGE_ON) {
    return chosen;
  }
  return WORK_PLANES.reduce((best, plane) => (facing(plane) > facing(best) ? plane : best));
}

/** A position of the sketch in world coordinates. */
export function sketchToWorld(frame: Revived<FrameView>, [x, y, z]: SketchPosition): SketchPosition {
  const { origin, x: ax, y: ay, z: az } = frame;
  return [
    origin[0] + x * ax[0] + y * ay[0] + z * az[0],
    origin[1] + x * ax[1] + y * ay[1] + z * az[1],
    origin[2] + x * ax[2] + y * ay[2] + z * az[2],
  ];
}

/** A direction of the sketch in world coordinates. */
export function sketchToWorldVector(frame: Revived<FrameView>, [x, y, z]: SketchPosition): SketchPosition {
  const { x: ax, y: ay, z: az } = frame;
  return [x * ax[0] + y * ay[0] + z * az[0], x * ax[1] + y * ay[1] + z * az[1], x * ax[2] + y * ay[2] + z * az[2]];
}

/**
 * A direction in world coordinates in those of the sketch.
 *
 * # Preconditions
 * The axes of `frame` are orthonormal, as every frame of a sketch is.
 */
export function worldToSketchVector(frame: Revived<FrameView>, w: SketchPosition): SketchPosition {
  const dot = (a: readonly number[]) => w[0] * (a[0] ?? 0) + w[1] * (a[1] ?? 0) + w[2] * (a[2] ?? 0);
  return [dot(frame.x), dot(frame.y), dot(frame.z)];
}

/**
 * A position in world coordinates in those of the sketch.
 *
 * # Preconditions
 * As for [`worldToSketchVector`].
 */
export function worldToSketch(frame: Revived<FrameView>, w: SketchPosition): SketchPosition {
  const { origin } = frame;
  return worldToSketchVector(frame, [w[0] - origin[0], w[1] - origin[1], w[2] - origin[2]]);
}

/** The directions x and y of the coordinates in a plane, in the sketch's coordinates: perpendicular unit vectors. */
export interface PlaneAxes {
  readonly x: SketchPosition;
  readonly y: SketchPosition;
}

/** The directions of a planar sketch: its own. */
export const FLAT: PlaneAxes = { x: axisVector(0), y: axisVector(1) };

/** The way `v` as it is seen along the normal of a plane, in the coordinates of the plane. */
export function alongPlane({ x, y }: PlaneAxes, v: SketchPosition): Planar {
  return [vec3.dot(v, x), vec3.dot(v, y)];
}

/** The direction the plane is seen from with its y counterclockwise of its x: x × y. */
export function normalOf({ x, y }: PlaneAxes): SketchPosition {
  return vec3.cross(x, y);
}

/**
 * A plane of the sketch's space with coordinates of its own, in the sketch's coordinates: (u, v) is the position
 * `origin` + u · `x` + v · `y`; its normal is x × y.
 *
 * # Invariants
 * `x` and `y` are perpendicular unit vectors; whoever makes the plane establishes it ([`workPlaneAt`], [`planeAcross`]).
 */
export interface SketchPlane extends PlaneAxes {
  readonly origin: SketchPosition;
}

/** The work plane `plane` through `through`: its x and y the two axes of the sketch's frame in it, in its name's order. */
export function workPlaneAt(plane: WorkPlane, through: SketchPosition): SketchPlane {
  const { first, second } = PLANE_AXES[plane];
  return { origin: through, x: axisVector(first), y: axisVector(second) };
}

/**
 * The plane through `origin` across the unit `normal`: its x the viewer's perpendicular of the normal (the same for the
 * same normal), its y normal × x.
 *
 * # Preconditions
 * `normal` has unit length.
 */
export function planeAcross(origin: SketchPosition, normal: SketchPosition): SketchPlane {
  const x = vec3.perpendicular(normal);
  return { origin, x, y: vec3.cross(normal, x) };
}

/** The position of the sketch at the coordinates (u, v) of a plane. */
export function inPlane({ origin, x, y }: SketchPlane, [u, v]: readonly [number, number]): SketchPosition {
  return vec3.addScaled(vec3.addScaled(origin, x, u), y, v);
}

/**
 * A plane of the sketch as a frame in world coordinates, for picking on it: its origin, x and y those of the plane,
 * its z the normal. The coordinates of a point in this frame are its (u, v) in the plane ([`inPlane`]) and 0.
 */
export function planeFrame(frame: Revived<FrameView>, plane: SketchPlane): Revived<FrameView> {
  return {
    origin: sketchToWorld(frame, plane.origin),
    x: sketchToWorldVector(frame, plane.x),
    y: sketchToWorldVector(frame, plane.y),
    z: sketchToWorldVector(frame, vec3.cross(plane.x, plane.y)),
  };
}

/**
 * The sine of the angle between an axis and the line of sight below which the axis points at the viewer and has no
 * direction on the screen to follow: 0.15, about 9°, where one millimetre along the axis is less than a sixth of one
 * across it.
 */
export const AXIS_FORESHORTENED = 0.15;

/** How far in pixels the pointer may be off an axis through the anchor to follow it, as for the guides of the plane. */
export const AXIS_PX = 7;

/** How a 3D sketch is seen: what tells where the pointer is against the axes of the sketch's frame. */
export interface SpaceView {
  /** Where a position of the sketch is seen, or none behind the viewer. */
  readonly toScreen: (position: SketchPosition) => ScreenPoint | null;
  /** The line of sight in the sketch's coordinates. */
  readonly sight: SketchPosition;
  /** The position on an axis through the anchor nearest the pointer, or none where the axis runs along the view. */
  readonly onAxis: (at: ScreenPoint, anchor: SketchPosition, axis: AxisIndex) => SketchPosition | null;
}

/**
 * Where the pointer at `at` is seen against the axis `axis` through `anchor`, in pixels: how far `along` it from the
 * anchor, negative against it, and how far `off` it. None for an axis that points at the viewer (see
 * [`AXIS_FORESHORTENED`]) or an anchor that is not seen.
 *
 * # Cost
 * Two projections.
 */
export function axisSeen(
  at: ScreenPoint,
  anchor: SketchPosition,
  axis: AxisIndex,
  { toScreen, sight }: SpaceView,
): { readonly along: number; readonly off: number } | null {
  const unit = axisVector(axis);
  // |axis × sight| for the unit axis.
  if (vec3.length(vec3.cross(unit, sight)) < AXIS_FORESHORTENED) {
    return null;
  }
  const [origin, end] = [toScreen(anchor), toScreen(vec3.addScaled(anchor, unit, 1))];
  if (!origin || !end) {
    return null;
  }
  const [ux, uy] = [end.x - origin.x, end.y - origin.y];
  const length = Math.hypot(ux, uy);
  const [wx, wy] = [at.x - origin.x, at.y - origin.y];
  return { along: (wx * ux + wy * uy) / length, off: Math.abs(wx * uy - wy * ux) / length };
}

/**
 * The axis among `axes` of the sketch's frame through `anchor` that the pointer at `at` follows, with how far in pixels
 * it is off it: the one it is nearest to on the screen, within [`AXIS_PX`] of it and more than twice that far from the
 * anchor along it (nearer, every axis is nearly each); none if there is none, and never one that points at the viewer
 * (see [`axisSeen`]).
 *
 * # Cost
 * Two projections per axis.
 */
export function axisNear(
  at: ScreenPoint,
  anchor: SketchPosition,
  view: SpaceView,
  axes: readonly AxisIndex[] = AXES,
): { readonly axis: AxisIndex; readonly off: number } | null {
  let best: { readonly axis: AxisIndex; readonly off: number } | null = null;
  for (const axis of axes) {
    const seen = axisSeen(at, anchor, axis, view);
    if (seen && Math.abs(seen.along) > 2 * AXIS_PX && seen.off < AXIS_PX && (!best || seen.off < best.off)) {
      best = { axis, off: seen.off };
    }
  }
  return best;
}
