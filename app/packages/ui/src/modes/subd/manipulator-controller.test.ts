// The manipulator on the kernel double and the viewer double, which sees one millimetre as one pixel from above: a drag
// of an arrow changes the amount of the Transform tool at every step, the kernel is asked to preview it, and the release
// applies it as one edit.
import type { FrameView } from '@purrametric/protocol';
import { describe, expect, it, vi } from 'vitest';

import type { PointerInput } from '../controller';
import { shownHandles } from '../manipulator';
import { createManipulator, NEUTRAL_AMOUNT } from './manipulator-controller';
import { face, openCage, type OpenCage, vertex } from './subd.fixture';
import { defaultValues } from './tool';
import { TRANSFORM_TOOL } from './tools-shape';
import { followPreview } from './tool-run';

/** A pointer event of the primary button at a position of the screen. */
const at = (x: number, y: number, behind = false): PointerInput => ({
  screen: { x, y },
  button: 0,
  toggle: false,
  suppressSnap: false,
  behind,
  fine: false,
});

/** Where the arrow along x of a manipulator at the centre of the first face is grabbed: on its shaft. */
const GRAB = { x: 50 + 0.75 * 90, y: -50 } as const;

/** The mode open with the first face selected, and a manipulator at its centre. */
async function selected(): Promise<OpenCage & { readonly manipulator: ReturnType<typeof createManipulator> }> {
  const context = await openCage();
  const manipulator = createManipulator(context.app, context.viewer);
  followPreview(context.app);
  context.app.actions.setSubdSelection([face(1)]);
  return { ...context, manipulator };
}

/** The values of the tool the store holds. */
function values(context: OpenCage) {
  return context.app.store.getState().subd?.tool?.values;
}

describe('a drag of an arrow', () => {
  it('is not taken where no handle is, and is where one is', async () => {
    const { manipulator } = await selected();
    expect(manipulator.takes({ x: 5000, y: 5000 })).toBe(false);
    expect(manipulator.takes(GRAB)).toBe(true);
    expect(manipulator.pointerDown(at(5000, 5000))).toBe(false);
  });

  it('is not offered without a selection', async () => {
    const context = await openCage();
    const manipulator = createManipulator(context.app, context.viewer);
    expect(manipulator.takes(GRAB)).toBe(false);
  });

  it('moves along the axis by the distance of the pointer in mm, with the Transform tool chosen by the press', async () => {
    const context = await selected();
    const { manipulator } = context;
    expect(manipulator.pointerDown(at(GRAB.x, GRAB.y))).toBe(true);
    expect(manipulator.dragging()).toBe(true);
    expect(context.app.store.getState().subd?.tool?.id).toBe('transform');
    // The drag begins with no amount, in the world, with the pivot where the manipulator stands.
    expect(values(context)).toMatchObject({ ...NEUTRAL_AMOUNT, space: 'world', pivotSet: 1, pivotX: 50, pivotY: 50 });
    manipulator.pointerMove(at(GRAB.x + 10, GRAB.y));
    expect(values(context)).toMatchObject({ moveX: 10, moveY: 0, moveZ: 0 });
    manipulator.pointerMove(at(GRAB.x + 25, GRAB.y + 30));
    // Across the axis changes nothing.
    expect(values(context)).toMatchObject({ moveX: 25, moveY: 0, moveZ: 0 });
  });

  it('asks the kernel for a preview of the amount, from the state before the drag, and applies it once on release', async () => {
    const context = await selected();
    const { manipulator, transport } = context;
    manipulator.pointerDown(at(GRAB.x, GRAB.y));
    manipulator.pointerMove(at(GRAB.x + 20, GRAB.y));
    await vi.waitFor(() => expect(transport.requestsOf('previewSubd').length).toBeGreaterThan(0));
    const preview = transport.requestsOf('previewSubd').at(-1);
    expect(preview?.ops[0]).toMatchObject({ type: 'transform', motion: { type: 'translation', offset: [20, 0, 0] } });
    expect(transport.requestsOf('editSubd')).toHaveLength(0);
    manipulator.pointerUp();
    await vi.waitFor(() => expect(transport.requestsOf('editSubd')).toHaveLength(1));
    expect(transport.requestsOf('editSubd')[0]?.ops[0]).toMatchObject({
      type: 'transform',
      motion: { type: 'translation', offset: [20, 0, 0] },
    });
    expect(manipulator.dragging()).toBe(false);
    await vi.waitFor(() => expect(values(context)).toMatchObject(NEUTRAL_AMOUNT));
  });

  it('is given up by Escape without an edit, and the amount returns to none', async () => {
    const context = await selected();
    const { manipulator, transport } = context;
    manipulator.pointerDown(at(GRAB.x, GRAB.y));
    manipulator.pointerMove(at(GRAB.x + 20, GRAB.y));
    expect(manipulator.cancel()).toBe(true);
    expect(manipulator.cancel()).toBe(false);
    expect(values(context)).toMatchObject(NEUTRAL_AMOUNT);
    manipulator.pointerUp();
    expect(transport.requestsOf('editSubd')).toHaveLength(0);
  });

  it('is given up where the pointer leaves the view', async () => {
    const context = await selected();
    const { manipulator } = context;
    manipulator.pointerDown(at(GRAB.x, GRAB.y));
    manipulator.pointerMove(at(GRAB.x + 20, GRAB.y));
    manipulator.pointerLeave();
    expect(manipulator.dragging()).toBe(false);
    expect(values(context)).toMatchObject(NEUTRAL_AMOUNT);
  });

  it('with Alt extrudes the faces by nothing first and moves what the extrusion left, in one batch and one edit', async () => {
    const context = await selected();
    const { manipulator, transport } = context;
    expect(manipulator.pointerDown(at(GRAB.x, GRAB.y, true))).toBe(true);
    // No request waits for the extrusion: the drag begins at once, with the extrusion in its values.
    expect(manipulator.dragging()).toBe(true);
    expect(values(context)).toMatchObject({ extrude: true });
    manipulator.pointerMove(at(GRAB.x + 20, GRAB.y));
    await vi.waitFor(() => expect(transport.requestsOf('previewSubd').length).toBeGreaterThan(0));
    const preview = transport.requestsOf('previewSubd').at(-1)?.ops;
    expect(preview).toHaveLength(2);
    expect(preview?.[0]).toMatchObject({ type: 'extrudeFaces', distance: 0 });
    expect(preview?.[1]).toMatchObject({
      type: 'transform',
      elements: { type: 'left' },
      motion: { type: 'translation', offset: [20, 0, 0] },
    });
    expect(transport.requestsOf('editSubd')).toHaveLength(0);
    manipulator.pointerUp();
    await vi.waitFor(() => expect(transport.requestsOf('editSubd')).toHaveLength(1));
    // The release is one request with both operations: one step of the history of the cage.
    expect(transport.requestsOf('editSubd')[0]?.ops.map((op) => op.type)).toEqual(['extrudeFaces', 'transform']);
    await vi.waitFor(() => expect(values(context)).toMatchObject({ extrude: false, ...NEUTRAL_AMOUNT }));
  });

  it('does not extrude where only vertices are selected, even with Alt', async () => {
    const context = await selected();
    context.app.actions.setSubdSelection([vertex(1)]);
    context.manipulator.pointerDown(at(GRAB.x - 50 + 0, GRAB.y + 50, true));
    expect(values(context)).toMatchObject({ extrude: false });
  });
});

/** A frame the kernel double reports: at the centre of the first face, turned a quarter about z. */
const TURNED: FrameView = { origin: [50, 50, 0], x: [0, 1, 0], y: [-1, 0, 0], z: [0, 0, 1] };

/** The mode open with the first face selected, and the Transform tool chosen in a space. */
async function inSpace(space: string) {
  const context = await selected();
  context.kernel.frame = TURNED;
  const { manipulator } = context;
  context.app.actions.setSubdTool({
    id: 'transform',
    values: { ...defaultValues(TRANSFORM_TOOL), space },
    selective: true,
  });
  await vi.waitFor(() => expect(manipulator.takes({ x: 50, y: -(50 + 0.75 * 90) })).toBe(true));
  return context;
}

/** The frame of the kernel double for the turns: the world turned an eighth of a turn about x, so that its arcs show. */
const TILTED: FrameView = {
  origin: [50, 50, 0],
  x: [1, 0, 0],
  y: [0, Math.SQRT1_2, Math.SQRT1_2],
  z: [0, -Math.SQRT1_2, Math.SQRT1_2],
};

/** The values of the tool after the arc about the third axis of the tilted frame is dragged a few pixels in a space. */
async function turned(space: string) {
  const context = await selected();
  context.kernel.frame = TILTED;
  context.app.actions.setSubdTool({
    id: 'transform',
    values: { ...defaultValues(TRANSFORM_TOOL), space },
    selective: true,
  });
  const shown = () =>
    shownHandles(
      (point) => ({ x: point[0], y: -point[1] }),
      { origin: TILTED.origin, axes: [TILTED.x, TILTED.y, TILTED.z] },
      1,
    )
      .filter((handle) => handle.handle.kind === 'turn' && handle.handle.axis === 2)
      .flatMap((handle) => handle.path);
  const arc = shown();
  const grab = arc[Math.floor(arc.length / 2)];
  if (grab === undefined) {
    throw new Error('the arc has a path');
  }
  await vi.waitFor(() => expect(context.manipulator.takes(grab)).toBe(true));
  expect(context.manipulator.pointerDown(at(grab.x, grab.y))).toBe(true);
  context.manipulator.pointerMove(at(grab.x + 6, grab.y + 6));
  return values(context) ?? {};
}

describe('the spaces of the manipulator', () => {
  it('stands in the world axes in the space World and asks the kernel for no frame', async () => {
    const context = await selected();
    expect(context.transport.requestsOf('subdFrame')).toHaveLength(0);
    expect(context.manipulator.takes(GRAB)).toBe(true);
  });

  it('stands in the frame the kernel reports for the selection in the space Selection', async () => {
    const context = await inSpace('selection');
    const { manipulator, transport } = context;
    expect(transport.requestsOf('subdFrame')).toHaveLength(1);
    expect(transport.requestsOf('subdFrame')[0]?.elements).toEqual([face(1)]);
    // The arrow of the first axis of the frame points along the world y axis: up on the screen, not to the right.
    expect(manipulator.takes(GRAB)).toBe(false);
    const up = { x: 50, y: -(50 + 0.75 * 90) };
    expect(manipulator.pointerDown(at(up.x, up.y))).toBe(true);
    manipulator.pointerMove(at(up.x, up.y - 10));
    // The amount along the axis of the frame is a vector of the world, and the kernel reads it in the world.
    expect(values(context)).toMatchObject({ space: 'selection', moveX: 0, moveY: 10, moveZ: 0, pivotSet: 1 });
    expect(values(context)).toMatchObject({ pivotX: 50, pivotY: 50, pivotZ: 0 });
    await vi.waitFor(() => expect(transport.requestsOf('previewSubd').length).toBeGreaterThan(0));
    expect(transport.requestsOf('previewSubd').at(-1)?.ops[0]).toMatchObject({
      type: 'transform',
      motion: { type: 'translation', offset: [0, 10, 0] },
      space: 'world',
    });
  });

  it('stands in the same frame in the space Normal, with the amount in coordinates of it for the kernel to read in each vertex', async () => {
    const context = await inSpace('normal');
    const { manipulator, transport } = context;
    const up = { x: 50, y: -(50 + 0.75 * 90) };
    expect(manipulator.pointerDown(at(up.x, up.y))).toBe(true);
    manipulator.pointerMove(at(up.x, up.y - 10));
    // Ten along the first axis of the frame: the coordinates (10, 0, 0), not a vector of the world.
    expect(values(context)).toMatchObject({ space: 'normal', moveX: 10, moveY: 0, moveZ: 0 });
    await vi.waitFor(() => expect(transport.requestsOf('previewSubd').length).toBeGreaterThan(0));
    expect(transport.requestsOf('previewSubd').at(-1)?.ops[0]).toMatchObject({
      type: 'transform',
      motion: { type: 'translation', offset: [10, 0, 0] },
      space: 'normal',
    });
  });

  it('turns about the axis of the frame as a vector of the world in the space Selection', async () => {
    expect(await turned('selection')).toMatchObject({ space: 'selection', about: 'drag', axisX: 0 });
    const dragged = await turned('selection');
    expect(Number(dragged['axisY'])).toBeCloseTo(-Math.SQRT1_2, 9);
    expect(Number(dragged['axisZ'])).toBeCloseTo(Math.SQRT1_2, 9);
  });

  it('turns about the axis of the frame in coordinates, the third axis of the world, in the space Normal', async () => {
    expect(await turned('normal')).toMatchObject({ space: 'normal', about: 'drag', axisX: 0, axisY: 0, axisZ: 1 });
  });

  it('stands in the axes of the camera in the space View, as vectors of the world, without asking the kernel for a frame', async () => {
    const context = await selected();
    // The camera is turned a quarter about z: its right axis is the world y axis.
    const half = Math.SQRT1_2;
    context.viewer.cameraState = { orientation: [0, 0, half, half], target: [0, 0, 0], height: 100 };
    context.app.actions.setSubdTool({
      id: 'transform',
      values: { ...defaultValues(TRANSFORM_TOOL), space: 'view' },
      selective: true,
    });
    const up = { x: 50, y: -(50 + 0.75 * 90) };
    await vi.waitFor(() => expect(context.manipulator.takes(up)).toBe(true));
    context.manipulator.pointerDown(at(up.x, up.y));
    context.manipulator.pointerMove(at(up.x, up.y - 10));
    expect(values(context)).toMatchObject({ space: 'view' });
    expect(Number(values(context)?.['moveX'])).toBeCloseTo(0, 9);
    expect(Number(values(context)?.['moveY'])).toBeCloseTo(10, 9);
    expect(context.transport.requestsOf('subdFrame')).toHaveLength(0);
    await vi.waitFor(() => expect(context.transport.requestsOf('previewSubd').length).toBeGreaterThan(0));
    expect(context.transport.requestsOf('previewSubd').at(-1)?.ops[0]).toMatchObject({ space: 'world' });
  });

  it('asks again when the selection is another, and shows no frame of the earlier one', async () => {
    const context = await inSpace('selection');
    context.app.actions.setSubdSelection([face(2)]);
    await vi.waitFor(() => expect(context.transport.requestsOf('subdFrame')).toHaveLength(2));
    expect(context.transport.requestsOf('subdFrame')[1]?.elements).toEqual([face(2)]);
  });

  it('asks again after an edit changed the cage, and keeps the frame it has until the answer comes', async () => {
    const context = await inSpace('selection');
    context.kernel.leaves = [face(1)];
    await context.app.actions.editSubd([{ type: 'flip', faces: [face(1)] }]);
    await vi.waitFor(() => expect(context.transport.requestsOf('subdFrame').length).toBeGreaterThanOrEqual(2));
  });

  it('does not ask while a preview is shown, which the manipulator does not follow', async () => {
    const context = await inSpace('selection');
    const before = context.transport.requestsOf('subdFrame').length;
    await context.app.actions.previewSubd([{ type: 'flip', faces: [face(1)] }]);
    expect(context.transport.requestsOf('subdFrame')).toHaveLength(before);
  });
});

describe('a drag of the box in the centre', () => {
  it('scales along every axis by the ratio of the distances of the pointer from the centre', async () => {
    const context = await selected();
    const { manipulator } = context;
    // The centre of the first face lies at (50, -50) on the screen; grab the box a few pixels off it.
    manipulator.pointerDown(at(50 + 5, -50));
    manipulator.pointerMove(at(50 + 10, -50));
    expect(values(context)).toMatchObject({ scaleX: 2, scaleY: 2, scaleZ: 2 });
  });
});
