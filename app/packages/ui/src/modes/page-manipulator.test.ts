import type { DriverView, FrameView, Revived } from '@purrametric/protocol';
import type { Mode, Spec } from '@purrametric/store';
import { describe, expect, it } from 'vitest';

import { NEUTRAL_MOTION } from '../features/move-face-feature';
import { handles, sameHandle, shownHandles, type Handle } from './manipulator';
import {
  allowedHandles,
  draggedMotion,
  type ManipulatorDrag,
  manipulatorFrame,
  type ManipulatorView,
  pageManipulator,
  withDraggedMotion,
} from './page-manipulator';

/** The view from above, one pixel per millimetre: the world's x to the right, its y up the screen, z toward the eye. */
const FROM_ABOVE: ManipulatorView = {
  project: (point) => ({ x: point[0], y: 0 - point[1] }),
  viewDirection: () => [0, 0, -1],
};

/** The frame the kernel reports: at (10, 20, 5), with the axes of the world. */
const REPORTED: Revived<FrameView> = { origin: [10, 20, 5], x: [1, 0, 0], y: [0, 1, 0], z: [0, 0, 1] };

/** A move of the face 4 with `motion` over the motion that moves nothing. */
function moved(motion: Partial<typeof NEUTRAL_MOTION> = {}): Spec {
  return { type: 'moveFace', faces: [4], distance: 0, flip: false, motion: { ...NEUTRAL_MOTION, ...motion } };
}

/** The page of `spec` with the preview shown, the manipulator at `frame`, and the numbers `expressions` drive. */
function editing(spec: Spec, frame: Revived<FrameView> | null, expressions: readonly Revived<DriverView>[] = []): Mode {
  return {
    kind: 'editFeature',
    draft: {
      target: null,
      spec,
      awaiting: [],
      previewable: true,
      expressions,
      accepted: null,
      previewMode: 'ghost',
      reference: 'Main',
      preview: {
        status: 'shown',
        feature: null,
        parameters: [],
        connectors: null,
        instances: [],
        seedParameters: [],
        fillet: null,
        curve: null,
        freeform: null,
        manipulator: frame,
        changedObjects: [],
      },
    },
  };
}

/** Whether `list` has the handle. */
function has(list: readonly Handle[], handle: Handle): boolean {
  return list.some((candidate) => sameHandle(candidate, handle));
}

/** A drag of `handle` at the reported frame from the parameters `spec`, grabbed at `grab`. */
function dragOf(handle: Handle, spec: Spec, grab: { x: number; y: number }): ManipulatorDrag {
  return { handle, frame: manipulatorFrame(REPORTED), spec, grab, last: grab, turn: 0 };
}

describe('the manipulator of the open page', () => {
  it('stands at the frame the kernel reports, with the handles of the feature', () => {
    const manipulator = pageManipulator({ mode: editing(moved(), REPORTED) });
    expect(manipulator?.frame).toEqual({
      origin: [10, 20, 5],
      axes: [
        [1, 0, 0],
        [0, 1, 0],
        [0, 0, 1],
      ],
    });
    const shown = manipulator?.handles ?? [];
    expect(shown).toHaveLength(10);
    expect(has(shown, { kind: 'move', axis: 0 })).toBe(true);
    expect(has(shown, { kind: 'plane', axes: [0, 1] })).toBe(true);
    expect(has(shown, { kind: 'turn', axis: 1 })).toBe(true);
    expect(has(shown, { kind: 'scaleAll' })).toBe(true);
    expect(has(shown, { kind: 'scale', axis: 0 })).toBe(false);
  });

  it('is none in the model, without a frame, and for a feature without a motion', () => {
    expect(pageManipulator({ mode: { kind: 'model' } })).toBeNull();
    expect(pageManipulator({ mode: editing(moved(), null) })).toBeNull();
    const hollow: Spec = { type: 'hollow', faces: [], bodies: [1], thickness: 1, side: 'inside' };
    expect(pageManipulator({ mode: editing(hollow, REPORTED) })).toBeNull();
  });

  it('has only the arc of the turn while the motion turns', () => {
    const shown = pageManipulator({ mode: editing(moved({ axis: 'x', angle: 0.5 }), REPORTED) })?.handles ?? [];
    expect(has(shown, { kind: 'turn', axis: 0 })).toBe(true);
    expect(has(shown, { kind: 'turn', axis: 1 })).toBe(false);
    expect(has(shown, { kind: 'turn', axis: 2 })).toBe(false);
    expect(shown).toHaveLength(8);
  });

  it('has no handle that would change a number that follows an expression', () => {
    const driven: Revived<DriverView>[] = [
      { number: { type: 'vector', axis: 'x' }, expression: 'a' },
      { number: { type: 'factor' }, expression: 'k' },
    ];
    const shown = pageManipulator({ mode: editing(moved(), REPORTED, driven) })?.handles ?? [];
    expect(has(shown, { kind: 'move', axis: 0 })).toBe(false);
    expect(has(shown, { kind: 'plane', axes: [0, 1] })).toBe(false);
    expect(has(shown, { kind: 'plane', axes: [2, 0] })).toBe(false);
    expect(has(shown, { kind: 'scaleAll' })).toBe(false);
    expect(has(shown, { kind: 'move', axis: 1 })).toBe(true);
    expect(has(shown, { kind: 'plane', axes: [1, 2] })).toBe(true);
    expect(has(shown, { kind: 'turn', axis: 0 })).toBe(true);
  });

  it('takes of the handles on the screen those it has', () => {
    const frame = manipulatorFrame(REPORTED);
    const shown = shownHandles(FROM_ABOVE.project, frame, 1);
    const kept = allowedHandles(shown, [{ kind: 'move', axis: 0 }, { kind: 'scaleAll' }]);
    expect(kept.map(({ handle }) => handle.kind).toSorted()).toEqual(['move', 'scaleAll']);
    expect(allowedHandles(shown, handles()).length).toBe(shown.length);
  });
});

describe('a drag of a handle of the page', () => {
  const at = { x: 10, y: -20 };

  it('shifts along the axis of an arrow by the travel of the pointer along it', () => {
    const drag = dragOf({ kind: 'move', axis: 0 }, moved(), { x: 40, y: -20 });
    const { motion } = draggedMotion(FROM_ABOVE, drag, { x: 47, y: -31 });
    expect(motion).toEqual({ kind: 'shift', shift: [7, 0, 0] });
  });

  it('shifts in the plane of a square, in the coordinates of the frame also where the frame is turned', () => {
    const drag = dragOf({ kind: 'plane', axes: [0, 1] }, moved(), { x: 20, y: -30 });
    expect(draggedMotion(FROM_ABOVE, drag, { x: 23, y: -34 }).motion).toEqual({ kind: 'shift', shift: [3, 4, 0] });
    // A frame turned a quarter about z: its x is the world's y. The pointer going up the screen travels along x.
    const turned: ManipulatorDrag = {
      ...drag,
      frame: {
        origin: [10, 20, 5],
        axes: [
          [0, 1, 0],
          [-1, 0, 0],
          [0, 0, 1],
        ],
      },
    };
    const { motion } = draggedMotion(FROM_ABOVE, turned, { x: 20, y: -36 });
    expect(motion?.kind).toBe('shift');
    const shift = motion?.kind === 'shift' ? motion.shift : [NaN, NaN, NaN];
    expect(shift[0]).toBeCloseTo(6);
    expect(shift[1]).toBeCloseTo(0);
    expect(shift[2]).toBeCloseTo(0);
  });

  it('turns about the axis of an arc, step by step past a half turn, the other way about an axis that points away', () => {
    let drag = dragOf({ kind: 'turn', axis: 2 }, moved(), { x: 40, y: -20 });
    let angle = 0;
    // Three quarter turns counter-clockwise as the eye sees them: right, up, left, down.
    for (const to of [
      { x: 10, y: -50 },
      { x: -20, y: -20 },
      { x: 10, y: 10 },
    ]) {
      const step = draggedMotion(FROM_ABOVE, drag, to);
      drag = step.drag;
      angle = step.motion?.kind === 'turn' ? step.motion.angle : NaN;
      expect(step.motion?.kind === 'turn' && step.motion.axis).toBe(2);
    }
    expect(angle).toBeCloseTo(1.5 * Math.PI);
    const below: ManipulatorView = { ...FROM_ABOVE, viewDirection: () => [0, 0, 1] };
    const away = draggedMotion(below, dragOf({ kind: 'turn', axis: 2 }, moved(), { x: 40, y: -20 }), { x: 10, y: -50 });
    expect(away.motion?.kind === 'turn' ? away.motion.angle : NaN).toBeCloseTo(-Math.PI / 2);
  });

  it('scales by the ratio of the distances of the pointer from the centre, and not when grabbed at the centre', () => {
    const drag = dragOf({ kind: 'scaleAll' }, moved(), { x: 20, y: -20 });
    expect(draggedMotion(FROM_ABOVE, drag, { x: 10, y: -45 }).motion).toEqual({ kind: 'scale', factor: 2.5 });
    expect(draggedMotion(FROM_ABOVE, dragOf({ kind: 'scaleAll' }, moved(), at), { x: 30, y: -20 }).motion).toBeNull();
  });

  it('gives no motion for a box of one axis and where the centre is not seen', () => {
    const drag = dragOf({ kind: 'scale', axis: 0 }, moved(), { x: 40, y: -20 });
    expect(draggedMotion(FROM_ABOVE, drag, { x: 50, y: -20 }).motion).toBeNull();
    const blind: ManipulatorView = { ...FROM_ABOVE, project: () => null };
    for (const handle of [{ kind: 'turn', axis: 2 }, { kind: 'scaleAll' }, { kind: 'move', axis: 0 }] as const) {
      expect(draggedMotion(blind, dragOf(handle, moved(), { x: 40, y: -20 }), { x: 50, y: -30 }).motion).toBeNull();
    }
  });

  it('changes the parameters it began with through the module of their kind', () => {
    const start = moved({ shift: [1, 2, 3], axis: 'z', angle: 0, factor: 2 });
    expect(withDraggedMotion(start, { kind: 'shift', shift: [4.4, 0, 0] })).toEqual(
      moved({ shift: [5, 2, 3], factor: 2 }),
    );
    const turned = withDraggedMotion(start, { kind: 'turn', axis: 0, angle: Math.PI / 6 });
    const angle = turned.type === 'moveFace' ? turned.motion.angle : NaN;
    expect(angle).toBeCloseTo(Math.PI / 6);
    expect(turned).toEqual(moved({ shift: [1, 2, 3], axis: 'x', angle, factor: 2 }));
    expect(withDraggedMotion(start, { kind: 'scale', factor: 0.5 })).toEqual(moved({ shift: [1, 2, 3], factor: 1 }));
    const hollow: Spec = { type: 'hollow', faces: [], bodies: [1], thickness: 1, side: 'inside' };
    expect(withDraggedMotion(hollow, { kind: 'scale', factor: 2 })).toBe(hollow);
  });
});
