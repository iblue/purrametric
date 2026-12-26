// The way of a drag in a 3D sketch: on the work plane, or along the axis across it.
//
// The place of the pointer in space is a choice: the work plane, the axis across it and an edge of the model may lie
// under the same pixel, far from each other in depth. The user sees none of that before the view turns. So a drag keeps
// to the way it sets out on, and what it only passes over, the axis or an object, does not take it out of its depth.
import type { SketchPosition } from '@purrametric/store';
import type { ScreenPoint } from '@purrametric/viewer/api';

import { AXIS_PX, type AxisIndex, axisNear, axisSeen, type SpaceView, type WorkPlane, workPlaneAxes } from './space';

/**
 * The way a drag goes: `open` while the pointer is too near the beginning to tell, on the work plane through the
 * beginning, or along the axis of the sketch's frame through it that lies across the plane.
 */
export type DragWay = 'open' | 'plane' | AxisIndex;

/** How far in pixels the pointer goes from the beginning before the way is told: as for an axis to follow. */
const SET_OUT_PX = 2 * AXIS_PX;

/**
 * How far in pixels the pointer may be off the axis across the plane as the way is told to go along it: half the reach
 * of an axis, about 14° to either side at `SET_OUT_PX`. A drag on the plane sets out in any direction, and in a wider
 * angle many would be taken for one along the axis.
 */
const CATCH_PX = AXIS_PX / 2;

/** How far in pixels the pointer may come off that axis later: wide enough that a hand that shakes stays on it. */
const LEAVE_PX = 2 * AXIS_PX;

/**
 * How far the pointer may come off that axis for every pixel it has gone along it, where that is more: about 27° to
 * either side, twice the angle that is taken for the axis at the beginning. So a drag straight on never leaves the axis
 * it set out along, only one that turns away from it.
 */
const LEAVE_SLOPE = 0.5;

/**
 * The way of a drag from `from` with the pointer at `at`, after it was `way`:
 *
 * | the way so far | the pointer | the way now |
 * |---|---|---|
 * | open | near the beginning | open |
 * | open | away from it, within `CATCH_PX` of the axis across the plane and no axis of the plane as near | along that axis |
 * | open | away from it elsewhere | on the plane |
 * | along the axis across the plane | within `LEAVE_PX` of it, or `LEAVE_SLOPE` times as far as it is along it | along it |
 * | along the axis across the plane | farther off it | on the plane |
 * | on the plane | anywhere | on the plane |
 *
 * Where an axis of the plane is seen nearly on the one across it, the plane is meant, the one the user chose and sees
 * marked; Tab takes one that holds the other axis. The same pointer in the same view gives the same way again.
 *
 * # Parameters
 * - `plane`: the work plane; where the axis of `way` is not the one across it any more, the drag goes on on the plane.
 * - `follows`: whether the pointer follows axes at all; without it the drag goes on the plane.
 *
 * # Cost
 * Up to eight projections.
 */
export function wayAt(
  way: DragWay,
  from: SketchPosition,
  at: ScreenPoint,
  plane: WorkPlane,
  view: SpaceView,
  follows: boolean,
): DragWay {
  if (way === 'plane') {
    return way;
  }
  const { first, second, normal } = workPlaneAxes(plane);
  const across = follows ? axisSeen(at, from, normal, view) : null;
  if (way !== 'open') {
    const stays = across && across.off <= Math.max(LEAVE_PX, LEAVE_SLOPE * Math.abs(across.along));
    return way === normal && stays ? way : 'plane';
  }
  const begun = view.toScreen(from);
  if (!begun || Math.hypot(at.x - begun.x, at.y - begun.y) <= SET_OUT_PX) {
    return way;
  }
  const inPlane = axisNear(at, from, view, [first, second]);
  return across && across.off <= CATCH_PX && !(inPlane && inPlane.off <= across.off + CATCH_PX) ? normal : 'plane';
}

/**
 * The axis the pointer at `at` follows in a drag from `from` that goes `way`: the one across the work plane `plane`
 * while the drag goes along it, else the one of the plane it is near (see `axisNear`), if any.
 */
export function axisOfWay(
  way: DragWay,
  from: SketchPosition,
  at: ScreenPoint,
  plane: WorkPlane,
  view: SpaceView,
): AxisIndex | null {
  if (typeof way === 'number') {
    return way;
  }
  const { first, second } = workPlaneAxes(plane);
  return axisNear(at, from, view, [first, second])?.axis ?? null;
}
