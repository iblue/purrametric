// The one place where values received from the kernel (deeply readonly) become the mutable protocol types the viewer's
// interface takes. The viewer does not change them; its interface is merely typed with the plain protocol types.
import type { BasePlaneView, FrameView, Revived } from '@purrametric/protocol';

type Vector = readonly [number, number, number];

function vector(value: Vector): [number, number, number] {
  return [value[0], value[1], value[2]];
}

/** A frame for the viewer. */
export function frameForViewer(frame: Revived<FrameView>): FrameView {
  return { origin: vector(frame.origin), x: vector(frame.x), y: vector(frame.y), z: vector(frame.z) };
}

/** Base planes for the viewer. */
export function basePlanesForViewer(planes: readonly Revived<BasePlaneView>[]): BasePlaneView[] {
  return planes.map((plane) => ({ plane: plane.plane, frame: frameForViewer(plane.frame) }));
}
