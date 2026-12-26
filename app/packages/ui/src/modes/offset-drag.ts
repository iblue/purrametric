// The drag of an offset by the manipulator, shared by the handles that move control points (those of an Edit Curve and
// those of the net of a Freeform): which handles of the manipulator move a point (the arrows and the squares), the
// plane a drag of the knob of a point moves it in, and the offset a drag reaches, each component it changes on whole
// steps. Screen work alone: the travel of the pointer along the projected axes; the kernel moves the points.
import { screenLength, type ScreenPoint } from '@purrametric/viewer/api';

import { onSteps, VALUE_STEPS } from '../features/stepping';
import {
  AXIS_INDICES,
  type AxisIndex,
  type Handle,
  type ManipulatorFrame,
  otherAxes,
  type Projection,
  screenPerMillimetre,
  shiftOf,
  type ShownHandle,
  WORLD_FRAME_AXES,
} from './manipulator';

/** An offset along the three axes of a frame, in millimetres. */
export type Offset = readonly [number, number, number];

/**
 * The handles of the manipulator a control point takes: the arrows and the squares, which shift it.
 *
 * # Preconditions
 * None.
 */
export function shifting(shown: readonly ShownHandle[]): readonly ShownHandle[] {
  return shown.filter(({ handle }) => handle.kind === 'move' || handle.kind === 'plane');
}

/**
 * The plane a drag of a knob moves its control point in: that of the two axes of `frame` other than the one whose
 * millimetre shows shortest on the screen (the first of equal ones), which runs most nearly along the view.
 *
 * # Preconditions
 * None.
 */
export function knobPlane(project: Projection, frame: ManipulatorFrame): Handle {
  const shown = (axis: AxisIndex) => {
    const step = screenPerMillimetre(project, frame, axis);
    return step === null ? 0 : screenLength(step);
  };
  const dropped = AXIS_INDICES.reduce<AxisIndex>(
    (shortest, axis) => (shown(axis) < shown(shortest) ? axis : shortest),
    0,
  );
  return { kind: 'plane', axes: otherAxes(dropped) };
}

/** What a drag of an offset holds: what it changes and the state at the grab. */
export interface OffsetDrag {
  /** The handle dragged: an arrow or a square of the manipulator, or the plane of a knob (see `knobPlane`). */
  readonly handle: Handle;
  /** The frame of the manipulator at the grab, which stays while the drag lasts. */
  readonly frame: ManipulatorFrame;
  /** Where the pointer grabbed. */
  readonly grab: ScreenPoint;
  /** The offset at the grab. */
  readonly offset: Offset;
}

/**
 * The components of an offset a handle changes: the axis of an arrow, the two of a square; none for the others.
 *
 * # Preconditions
 * None.
 */
export function changedComponents(handle: Handle): readonly AxisIndex[] {
  switch (handle.kind) {
    case 'move':
      return [handle.axis];
    case 'plane':
      return handle.axes;
    case 'turn':
    case 'scale':
    case 'scaleAll':
      return [];
  }
}

/**
 * The offset a drag reaches with the pointer at `screen`: each component the handle moves along changed by the travel
 * of the pointer along that axis of the frame from the grab (see `shiftOf`), on whole steps of `step` mm; the other
 * components as they were. None where the manipulator gives no travel (an end of an axis behind the camera,
 * a plane seen edge on).
 *
 * # Preconditions
 * An arrow of `drag` is one the manipulator shows for its frame: its axis is not seen end on. `step` is above 0.
 */
export function draggedOffset(
  project: Projection,
  drag: OffsetDrag,
  screen: ScreenPoint,
  step: number = VALUE_STEPS.length,
): Offset | null {
  // Read in the axes of the world, the shift of the frame's axes gives the travel along each of them.
  const travel = shiftOf(project, drag.frame, drag.handle, WORLD_FRAME_AXES, drag.grab, screen);
  if (travel === null) {
    return null;
  }
  const offset: [number, number, number] = [drag.offset[0], drag.offset[1], drag.offset[2]];
  for (const c of changedComponents(drag.handle)) {
    offset[c] = onSteps(drag.offset[c] + travel[c], step);
  }
  return offset;
}
