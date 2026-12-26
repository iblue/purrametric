import type { FrameView, Revived } from '@purrametric/protocol';
import type { SketchPosition } from '@purrametric/store';
import { type ScreenPoint, vec3 } from '@purrametric/viewer/api';
import { describe, expect, it } from 'vitest';

import { EMPTY_INDEX, type ScreenIndex } from './screen-index';
import {
  INFERENCE_PX,
  type ModelPick,
  NO_MODEL,
  NO_OPTIONS,
  snapInSpace,
  type SpaceOptions,
  type ToSketch,
} from './snap';
import {
  AXIS_FORESHORTENED,
  AXIS_PX,
  axisNear,
  axisSeen,
  EDGE_ON,
  nextWorkPlane,
  shownWorkPlane,
  type SpaceView,
  sketchToWorld,
  WORK_PLANES,
  inPlane,
  planeAcross,
  planeFrame,
  workPlaneAt,
  worldToSketch,
} from './space';

const { cross, dot, length: vecLength, sub } = vec3;

/** A frame turned a quarter about z and moved: its x is the world's y. */
const TURNED: Revived<FrameView> = { origin: [10, 20, 30], x: [0, 1, 0], y: [-1, 0, 0], z: [0, 0, 1] };

/** A view looking down along −z with one pixel per millimetre, y up on the screen: z is not seen. */
const fromAbove = ([x, y]: SketchPosition): ScreenPoint => ({ x, y: -y });

/** An oblique view in which z goes up and to the left on the screen. */
const oblique = ([x, y, z]: SketchPosition): ScreenPoint => ({ x: x - 0.5 * z, y: -y - 0.5 * z });

describe('the work planes', () => {
  it('follow each other in the order of Tab, around', () => {
    expect(WORK_PLANES.map(nextWorkPlane)).toEqual(['yz', 'zx', 'xy']);
  });

  it('keep the chosen plane unless it is seen edge-on, then the one facing the view', () => {
    expect(shownWorkPlane('yz', [0.6, 0, -0.8])).toBe('yz');
    // Looking down z, the plane yz is seen edge-on: positions go on xy.
    expect(shownWorkPlane('yz', [0, 0, -1])).toBe('xy');
    expect(shownWorkPlane('zx', [0, 1, 0])).toBe('zx');
    expect(shownWorkPlane('xy', [Math.sqrt(1 - (EDGE_ON / 2) ** 2), 0, EDGE_ON / 2])).toBe('yz');
  });

  it('put a point of the plane through a position at its coordinates, and the frame through it in the world', () => {
    const through: SketchPosition = [1, 2, 3];
    expect(inPlane(workPlaneAt('yz', through), [4, 5])).toEqual([1, 6, 8]);
    expect(inPlane(workPlaneAt('zx', through), [4, 5])).toEqual([6, 2, 7]);
    const frame = planeFrame(TURNED, workPlaneAt('zx', through));
    expect(frame.origin).toEqual(sketchToWorld(TURNED, through));
    // x of the plane zx is z of the sketch; its normal y of the sketch, the world's −x.
    expect(frame.x).toEqual([0, 0, 1]);
    expect(frame.z).toEqual([-1, 0, 0]);
  });

  it('have the same coordinates as any plane across their normal', () => {
    const across = planeAcross([1, 2, 3], [0, 0, 1]);
    expect(vecLength(sub(inPlane(across, [3, 4]), [1, 2, 3]))).toBeCloseTo(5);
    expect(inPlane(across, [3, 4])[2]).toBeCloseTo(3);
    const { x, y } = across;
    expect(dot(x, y)).toBeCloseTo(0);
    expect(cross(x, y)).toEqual([0, 0, 1].map((c) => expect.closeTo(c)));
  });

  it('turn positions into the world and back', () => {
    const p: SketchPosition = [1, -2, 5];
    expect(sketchToWorld(TURNED, p)).toEqual([12, 21, 35]);
    expect(worldToSketch(TURNED, sketchToWorld(TURNED, p))).toEqual(p);
  });
});

/** A view along `sight` that shows positions where `toScreen` says. */
function view(toScreen: SpaceView['toScreen'], sight: SketchPosition): SpaceView {
  return { toScreen, sight, onAxis: () => null };
}

describe('the axis the pointer follows', () => {
  const anchor: SketchPosition = [0, 0, 0];
  const fromTheSide = view(oblique, [0.3, 0.3, -0.9]);

  it('is the one the pointer is near on the screen, not near the anchor', () => {
    expect(axisNear({ x: 50, y: 3 }, anchor, fromTheSide)).toEqual({ axis: 0, off: 3 });
    expect(axisNear({ x: -40, y: -42 }, anchor, fromTheSide)?.axis).toBe(2);
    expect(axisNear({ x: 2 * AXIS_PX - 1, y: 0 }, anchor, fromTheSide)).toBeNull();
    expect(axisNear({ x: 50, y: AXIS_PX + 1 }, anchor, fromTheSide)).toBeNull();
  });

  it('is one of those asked about', () => {
    expect(axisNear({ x: 50, y: 3 }, anchor, fromTheSide, [1, 2])).toBeNull();
    expect(axisNear({ x: 50, y: 3 }, anchor, fromTheSide, [0, 1])?.axis).toBe(0);
  });

  it('is never one that points at the viewer', () => {
    // From above, z points at the viewer and has no direction on the screen.
    expect(axisNear({ x: 0, y: -50 }, anchor, view(fromAbove, [0, 0, -1]))?.axis).toBe(1);
    const nearlyAlongZ: SketchPosition = [AXIS_FORESHORTENED / 2, 0, -1];
    expect(axisNear({ x: 1, y: 40 }, anchor, view(oblique, nearlyAlongZ))?.axis).not.toBe(2);
  });

  it('is seen in pixels along it from the anchor and off it, or not at all', () => {
    expect(axisSeen({ x: -30, y: 4 }, anchor, 0, fromTheSide)).toEqual({ along: -30, off: 4 });
    expect(axisSeen({ x: 0, y: 0 }, anchor, 2, view(fromAbove, [0, 0, -1]))).toBeNull();
    expect(
      axisSeen(
        { x: 0, y: 0 },
        anchor,
        0,
        view(() => null, [0, 0, -1]),
      ),
    ).toBeNull();
  });
});

/** The work plane z = 2 under the pointer, seen from above. */
const onPlane: ToSketch = ({ x, y }) => [x, -y, 2];

/** An edge of the model through the point (100, 0, 5), wherever the pointer is. */
const edge: ModelPick = (seen) => ({ kind: 'curve', name: 201, seen, source: [100, 0, 5], position: [100, 0, 5] });

describe('the snap in space', () => {
  /** Follows x wherever the pointer is, at the pointer's x. */
  const alongX: SpaceOptions = {
    axisAt: () => 0,
    onAxis: (at, anchor) => [at.x, anchor[1], anchor[2]],
    pixel: 1,
  };
  const noAxis: SpaceOptions = { axisAt: () => null, onAxis: () => null, pixel: 1 };
  const index: ScreenIndex = {
    ...EMPTY_INDEX,
    points: [{ name: 1, turn: 0, screen: { x: 0, y: 0 }, position: [0, 0, 7] }],
    curves: [
      {
        name: 5,
        turn: 0,
        screen: [
          { x: 100, y: -50 },
          { x: 100, y: 50 },
        ],
        positions: [
          [100, 50, 0],
          [100, -50, 10],
        ],
      },
    ],
  };

  it('takes an existing point where it lies in space', () => {
    expect(snapInSpace({ x: 1, y: 1 }, index, onPlane, null, NO_MODEL, NO_OPTIONS, noAxis)?.position).toEqual([
      0, 0, 7,
    ]);
  });

  it('follows an axis through the anchor with its relation, before a curve that passes it in front or behind', () => {
    const above: SketchPosition = [3, 4, 5 + 2 * INFERENCE_PX];
    const snapped = snapInSpace({ x: 100, y: 0 }, index, onPlane, above, NO_MODEL, NO_OPTIONS, alongX);
    expect(snapped?.position).toEqual([100, 4, above[2]]);
    expect(snapped?.inference).toEqual({ kind: 'horizontal' });
    expect(snapped?.target).toEqual({ kind: 'free' });
  });

  it('keeps an axis and the curve it meets under the pointer, of the sketch or of the model', () => {
    const onBoth = { position: [100, 1, 5], inference: { kind: 'horizontal' }, guideOrigins: [[3, 1, 5]] };
    const snapped = snapInSpace({ x: 100, y: 0 }, index, onPlane, [3, 1, 5], NO_MODEL, NO_OPTIONS, alongX);
    expect(snapped).toMatchObject({ ...onBoth, target: { kind: 'curve', curve: 5, turn: 0 } });
    const onEdge = snapInSpace({ x: 100, y: 0 }, EMPTY_INDEX, onPlane, [3, 1, 5], edge, NO_OPTIONS, alongX);
    expect(onEdge).toMatchObject({ ...onBoth, target: { kind: 'curve', curve: 201, turn: 0 } });
  });

  it('takes a curve at its point in space under the pointer', () => {
    const snapped = snapInSpace({ x: 100, y: 0 }, index, onPlane, null, NO_MODEL, NO_OPTIONS, noAxis);
    expect(snapped?.target).toEqual({ kind: 'curve', curve: 5, turn: 0 });
    expect(snapped?.position).toEqual([100, 0, 5]);
  });

  it('takes no point and no curve where the scope is nothing, but still follows an axis', () => {
    const nothing = { ...NO_OPTIONS, scope: { kind: 'nothing' } } as const;
    const onAxis = snapInSpace({ x: 100, y: 0 }, index, onPlane, [3, 1, 5], edge, nothing, alongX);
    expect(onAxis).toMatchObject({ position: [100, 1, 5], target: { kind: 'free' }, guideOrigins: [[3, 1, 5]] });
    const free = snapInSpace({ x: 1, y: 1 }, index, onPlane, [3, 1, 5], edge, nothing, noAxis);
    expect(free).toMatchObject({ position: [1, -1, 2], target: { kind: 'free' }, guideOrigins: [] });
  });

  it('else puts the position on the work plane', () => {
    const snapped = snapInSpace({ x: 40, y: -30 }, index, onPlane, null, NO_MODEL, NO_OPTIONS, noAxis);
    expect(snapped).toEqual({
      position: [40, 30, 2],
      target: { kind: 'free' },
      inference: null,
      alignments: [],
      paths: [],
      guideOrigins: [],
    });
  });
});
