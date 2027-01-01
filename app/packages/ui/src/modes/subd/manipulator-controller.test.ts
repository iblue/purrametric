// The handle on the selection, on the kernel double and the viewer double, which sees one millimetre as one pixel from
// above: where it stands and in which axes, what a drag of a handle and of an element itself asks the kernel for, that a
// release is one edit without a tool chosen, and what the settings of the handle change.
import type { FrameView, Revived, SubdOp } from '@purrametric/protocol';
import { settle } from '@purrametric/kernel-client/testing';
import { describe, expect, it, vi } from 'vitest';

import type { PointerInput } from '../controller';
import { ASIDE_PX, shownHandles } from '../manipulator';
import { NEUTRAL_AMOUNT } from './handle-amounts';
import { DEFAULT_HANDLE_SETTINGS, type HandleSpace } from './handle-settings';
import { createManipulator } from './manipulator-controller';
import { edge, face, openCage, type OpenCage, vertex } from './subd.fixture';
import { defaultValues } from './tool';
import { toolById } from './tool-registry';
import { followPreview } from './tool-run';
import { TRANSFORM_TOOL } from './tools-shape';

/** A pointer event of the primary button at a position of the screen. */
const at = (x: number, y: number, modifiers: Partial<PointerInput> = {}): PointerInput => ({
  screen: { x, y },
  button: 0,
  toggle: false,
  suppressSnap: false,
  behind: false,
  fine: false,
  ...modifiers,
});

/** Where the arrow along x of a handle at the centre of the first face is grabbed: on its shaft. */
const GRAB = { x: 50 + 0.75 * 90, y: -50 } as const;

/** Where the arrow along y of it is grabbed, or that along x of a frame turned a quarter. */
const UP = { x: 50, y: -(50 + 0.75 * 90) } as const;

/** Sets the space of the handle. */
function setSpace(context: OpenCage, space: HandleSpace): void {
  context.ui.setState({ handleSettings: { ...DEFAULT_HANDLE_SETTINGS, space } });
}

/** Makes the selection follow softly by some rings. */
function setRings(context: OpenCage, rings: number): void {
  const { softness } = DEFAULT_HANDLE_SETTINGS;
  context.ui.setState({ handleSettings: { ...DEFAULT_HANDLE_SETTINGS, softness: { ...softness, rings } } });
}

/** The mode open with the first face selected and a handle at its centre, in a space, the frame of the kernel known. */
async function selected(
  space: HandleSpace = 'world',
  frame?: FrameView,
): Promise<OpenCage & { readonly manipulator: ReturnType<typeof createManipulator> }> {
  const context = await openCage();
  context.kernel.frame = frame ?? context.kernel.frame;
  // As the kernel does, a Transform leaves what it moved selected.
  context.kernel.leaves = [face(1)];
  setSpace(context, space);
  const manipulator = createManipulator(context.app, context.ui, context.viewer);
  followPreview(context.app);
  context.app.actions.setSubdSelection([face(1)]);
  await settle();
  return { ...context, manipulator };
}

/** The operations the kernel was last asked to show. */
function previewed(context: OpenCage): readonly Revived<SubdOp>[] | undefined {
  return context.transport.requestsOf('previewSubd').at(-1)?.ops;
}

/** The batches of operations the kernel was asked to make. */
function edits(context: OpenCage): readonly (readonly Revived<SubdOp>[])[] {
  return context.transport.requestsOf('editSubd').map(({ ops }) => ops);
}

/** A translation as the kernel is asked for it. */
const translation = (offset: readonly number[], space = 'world') => ({
  type: 'transform',
  motion: { type: 'translation', offset },
  space,
});

describe('a drag of an arrow', () => {
  it('is not taken where no handle is, and is where one is, without a tool chosen', async () => {
    const { manipulator, app } = await selected();
    expect(app.store.getState().subd?.tool).toBeNull();
    expect(manipulator.takes({ x: 5000, y: 5000 })).toBe(false);
    expect(manipulator.takes(GRAB)).toBe(true);
    expect(manipulator.pointerDown(at(5000, 5000))).toBe(false);
  });

  it('is not offered while the view shows the shape before the last change', async () => {
    const { manipulator, app } = await selected();
    app.actions.lookBackSubd(true);
    expect(manipulator.takes(GRAB)).toBe(false);
    app.actions.lookBackSubd(false);
    expect(manipulator.takes(GRAB)).toBe(true);
  });

  it('is not offered without a selection, nor while another tool is chosen', async () => {
    const { manipulator, app } = await selected();
    app.actions.setSubdTool({ id: 'extrude', values: defaultValues(toolById('extrude')), selective: true });
    expect(manipulator.takes(GRAB)).toBe(false);
    app.actions.setSubdTool(null);
    expect(manipulator.takes(GRAB)).toBe(true);
    app.actions.setSubdSelection([]);
    expect(manipulator.takes(GRAB)).toBe(false);
  });

  it('shows the cage moved by the way of the pointer along the axis, and is one edit on release', async () => {
    const context = await selected();
    const { manipulator, app } = context;
    expect(manipulator.pointerDown(at(GRAB.x, GRAB.y))).toBe(true);
    expect(manipulator.dragging()).toBe(true);
    manipulator.pointerMove(at(GRAB.x + 10, GRAB.y));
    await settle();
    expect(previewed(context)?.[0]).toMatchObject(translation([10, 0, 0]));
    // Across the axis changes nothing.
    manipulator.pointerMove(at(GRAB.x + 20, GRAB.y + 30));
    await settle();
    expect(previewed(context)?.[0]).toMatchObject(translation([20, 0, 0]));
    expect(edits(context)).toHaveLength(0);
    expect(manipulator.pointerUp()).toBe(true);
    await settle();
    expect(edits(context)).toHaveLength(1);
    expect(edits(context)[0]?.[0]).toMatchObject(translation([20, 0, 0]));
    expect(manipulator.dragging()).toBe(false);
    expect(app.store.getState().subd?.tool).toBeNull();
  });

  it('goes a tenth of the way while Shift is held, without a jump when it is pressed or released', async () => {
    const context = await selected();
    const { manipulator } = context;
    manipulator.pointerDown(at(GRAB.x, GRAB.y));
    manipulator.pointerMove(at(GRAB.x + 10, GRAB.y));
    manipulator.pointerMove(at(GRAB.x + 10, GRAB.y, { fine: true }));
    manipulator.pointerMove(at(GRAB.x + 30, GRAB.y, { fine: true }));
    manipulator.pointerMove(at(GRAB.x + 33, GRAB.y));
    manipulator.pointerUp();
    await settle();
    const [op] = edits(context)[0] ?? [];
    const x = op?.type === 'transform' && op.motion.type === 'translation' ? op.motion.offset[0] : null;
    expect(x).toBeCloseTo(15, 9);
  });

  it('that ends where it began, or never moved, is no edit', async () => {
    const context = await selected();
    const { manipulator, app } = context;
    manipulator.pointerDown(at(GRAB.x, GRAB.y));
    manipulator.pointerUp();
    manipulator.pointerDown(at(GRAB.x, GRAB.y));
    manipulator.pointerMove(at(GRAB.x + 20, GRAB.y));
    manipulator.pointerMove(at(GRAB.x, GRAB.y));
    manipulator.pointerUp();
    await settle();
    expect(edits(context)).toHaveLength(0);
    expect(app.store.getState().subd?.previewing).toBe(false);
  });

  it.each([
    ['Escape', (manipulator: ReturnType<typeof createManipulator>) => manipulator.cancel()],
    ['the pointer leaving the view', (manipulator: ReturnType<typeof createManipulator>) => manipulator.pointerLeave()],
  ])('is given up by %s without an edit', async (_, giveUp) => {
    const context = await selected();
    const { manipulator, app } = context;
    manipulator.pointerDown(at(GRAB.x, GRAB.y));
    manipulator.pointerMove(at(GRAB.x + 20, GRAB.y));
    await settle();
    expect(app.store.getState().subd?.previewing).toBe(true);
    giveUp(manipulator);
    expect(manipulator.dragging()).toBe(false);
    expect(manipulator.cancel()).toBe(false);
    manipulator.pointerUp();
    await settle();
    expect(edits(context)).toHaveLength(0);
    expect(app.store.getState().subd?.previewing).toBe(false);
  });

  it('with Alt extrudes the faces by nothing first and moves what the extrusion left, in one edit', async () => {
    const context = await selected();
    const { manipulator } = context;
    expect(manipulator.pointerDown(at(GRAB.x, GRAB.y, { behind: true }))).toBe(true);
    manipulator.pointerMove(at(GRAB.x + 20, GRAB.y));
    manipulator.pointerUp();
    await settle();
    expect(edits(context)).toHaveLength(1);
    expect(edits(context)[0]).toMatchObject([
      { type: 'extrudeFaces', distance: 0 },
      { ...translation([20, 0, 0]), elements: { type: 'left' } },
    ]);
  });

  it('does not extrude where only vertices are selected, even with Alt', async () => {
    const context = await selected();
    context.app.actions.setSubdSelection([vertex(1)]);
    // The arrow along x at the vertex, which stands at the origin.
    expect(context.manipulator.pointerDown(at(0.75 * 90, 0, { behind: true }))).toBe(true);
    context.manipulator.pointerMove(at(0.75 * 90 + 5, 0));
    context.manipulator.pointerUp();
    await settle();
    expect(edits(context)[0]?.map(({ type }) => type)).toEqual(['transform']);
  });

  it('leaves the tool Transform chosen where it is, with no amount in its fields', async () => {
    const context = await selected();
    const { app, manipulator } = context;
    app.actions.setSubdTool({
      id: TRANSFORM_TOOL.id,
      values: { ...defaultValues(TRANSFORM_TOOL), space: 'world', moveX: 7 },
      selective: true,
    });
    manipulator.pointerDown(at(GRAB.x, GRAB.y));
    manipulator.pointerMove(at(GRAB.x + 20, GRAB.y));
    manipulator.pointerUp();
    await settle();
    expect(edits(context)).toHaveLength(1);
    expect(edits(context)[0]?.[0]).toMatchObject(translation([20, 0, 0]));
    expect(app.store.getState().subd?.tool?.values).toMatchObject(NEUTRAL_AMOUNT);
  });
});

describe('the handles of one vertex', () => {
  it('are those that move it, and with softness those that turn and scale what follows', async () => {
    const context = await selected();
    const { app, manipulator } = context;
    app.actions.setSubdSelection([vertex(1)]);
    // The arc about z at the vertex, half way along it.
    const arc = { x: Math.SQRT1_2 * 0.82 * 90, y: -Math.SQRT1_2 * 0.82 * 90 };
    expect(manipulator.takes({ x: 0.75 * 90, y: 0 })).toBe(true);
    expect(manipulator.takes(arc)).toBe(false);
    setRings(context, 2);
    await settle();
    expect(manipulator.takes(arc)).toBe(true);
  });

  it('leave the press at the centre to what is selected there', async () => {
    const { app, manipulator } = await selected();
    expect(manipulator.takes({ x: 50, y: -50 })).toBe(false);
    app.actions.setSubdSelection([vertex(1)]);
    expect(manipulator.takes({ x: 0, y: 0 })).toBe(false);
    expect(manipulator.takes({ x: 3, y: 0 })).toBe(false);
  });
});

describe('a drag of an element itself', () => {
  /** A frame whose normal points to the right on the screen. */
  const SIDEWAYS: FrameView = { origin: [50, 50, 0], x: [0, 1, 0], y: [0, 0, 1], z: [1, 0, 0] };

  it('moves the selection along the normal of the surface there, whatever the space of the handle', async () => {
    const context = await selected('world', SIDEWAYS);
    const { manipulator } = context;
    expect(manipulator.dragsElements()).toBe(true);
    manipulator.dragElement(face(1), { x: 60, y: -40 }, at(65, -40));
    manipulator.pointerMove(at(72, -20));
    manipulator.pointerUp();
    await settle();
    expect(edits(context)).toHaveLength(1);
    expect(edits(context)[0]?.[0]).toMatchObject(translation([12, 0, 0]));
  });

  it('that is not selected selects it alone and waits for its normal, also when it is released before', async () => {
    const context = await selected('normal', SIDEWAYS);
    const { manipulator, app } = context;
    manipulator.dragElement(edge(2), { x: 100, y: 0 }, at(104, 0));
    manipulator.pointerMove(at(108, 0));
    expect(manipulator.pointerUp()).toBe(true);
    expect([...(app.store.getState().subd?.selection.values() ?? [])]).toEqual([edge(2)]);
    await settle();
    expect(edits(context)).toHaveLength(1);
    expect(edits(context)[0]?.[0]).toMatchObject({ ...translation([8, 0, 0]), elements: { elements: [edge(2)] } });
    expect(manipulator.dragging()).toBe(false);
  });

  it('that is given up before its normal is known is none', async () => {
    const context = await selected('normal', SIDEWAYS);
    context.manipulator.dragElement(edge(2), { x: 100, y: 0 }, at(104, 0));
    expect(context.manipulator.cancel()).toBe(true);
    await settle();
    context.manipulator.pointerUp();
    await settle();
    expect(edits(context)).toHaveLength(0);
  });

  it('along a normal seen end on goes by the way of the pointer up the screen', async () => {
    const context = await selected();
    context.manipulator.dragElement(face(1), { x: 60, y: -40 }, at(64, -45));
    context.manipulator.pointerMove(at(90, -52));
    context.manipulator.pointerUp();
    await settle();
    expect(edits(context)[0]?.[0]).toMatchObject(translation([0, 0, 12]));
  });

  it('makes the shape a tool that adds a component shows first, and ends the tool', async () => {
    const context = await selected('normal', SIDEWAYS);
    const { app, manipulator } = context;
    app.actions.setSubdSelection([]);
    app.actions.setSubdTool({ id: 'box', values: defaultValues(toolById('box')), selective: false });
    await settle();
    expect(manipulator.dragsElements()).toBe(true);
    manipulator.dragElement(face(2), { x: 150, y: -40 }, at(155, -40));
    await settle();
    manipulator.pointerUp();
    await settle();
    expect(app.store.getState().subd?.tool).toBeNull();
    expect(edits(context)).toHaveLength(2);
    expect(edits(context)[1]?.[0]).toMatchObject(translation([5, 0, 0]));
  });

  it('is not offered while a tool that works on the selection is chosen', async () => {
    const { app, manipulator } = await selected();
    app.actions.setSubdTool({ id: 'extrude', values: defaultValues(toolById('extrude')), selective: true });
    expect(manipulator.dragsElements()).toBe(false);
  });
});

describe('the number of a drag', () => {
  it('is shown while it lasts, can be typed after it, and takes the place of the move', async () => {
    const context = await selected();
    const { manipulator, ui, transport } = context;
    manipulator.pointerDown(at(GRAB.x, GRAB.y));
    manipulator.pointerMove(at(GRAB.x + 20, GRAB.y));
    expect(ui.getState().handleValue).toMatchObject({ label: 'handle.moved', value: 20, apply: null });
    manipulator.pointerUp();
    await settle();
    const shown = ui.getState().handleValue;
    expect(shown?.value).toBe(20);
    shown?.apply?.(12.5);
    await settle();
    expect(transport.requestsOf('replaceSubdEdit')).toHaveLength(1);
    expect(transport.requestsOf('replaceSubdEdit')[0]?.ops[0]).toMatchObject(translation([12.5, 0, 0]));
    expect(edits(context)).toHaveLength(1);
    // It stays for another number.
    expect(ui.getState().handleValue).toMatchObject({ value: 12.5 });
  });

  it('of nothing takes the move back', async () => {
    const context = await selected();
    const { manipulator, ui, transport } = context;
    manipulator.pointerDown(at(GRAB.x, GRAB.y));
    manipulator.pointerMove(at(GRAB.x + 20, GRAB.y));
    manipulator.pointerUp();
    await settle();
    ui.getState().handleValue?.apply?.(0);
    await settle();
    expect(transport.requestsOf('undoSubd')).toHaveLength(1);
    expect(ui.getState().handleValue).toBeNull();
  });

  it('goes where the edit leaves nothing selected', async () => {
    const context = await selected();
    const { manipulator, ui, kernel } = context;
    kernel.leaves = [];
    manipulator.pointerDown(at(GRAB.x, GRAB.y));
    manipulator.pointerMove(at(GRAB.x + 20, GRAB.y));
    manipulator.pointerUp();
    await settle();
    expect(edits(context)).toHaveLength(1);
    expect(ui.getState().handleValue).toBeNull();
  });

  it.each([
    ['another selection', async (context: OpenCage) => context.app.actions.setSubdSelection([face(2)])],
    ['an undo', (context: OpenCage) => context.app.actions.undoSubd()],
    [
      'another tool',
      async (context: OpenCage) =>
        context.app.actions.setSubdTool({
          id: 'extrude',
          values: defaultValues(toolById('extrude')),
          selective: true,
        }),
    ],
  ])('goes with %s', async (_, change) => {
    const context = await selected();
    const { manipulator, ui } = context;
    manipulator.pointerDown(at(GRAB.x, GRAB.y));
    manipulator.pointerMove(at(GRAB.x + 20, GRAB.y));
    manipulator.pointerUp();
    await settle();
    expect(ui.getState().handleValue).not.toBeNull();
    await change(context);
    await settle();
    expect(ui.getState().handleValue).toBeNull();
  });

  it('goes with a drag that is given up, and with one the kernel refuses', async () => {
    const context = await selected();
    const { manipulator, ui, kernel, app } = context;
    manipulator.pointerDown(at(GRAB.x, GRAB.y));
    manipulator.pointerMove(at(GRAB.x + 20, GRAB.y));
    manipulator.cancel();
    expect(ui.getState().handleValue).toBeNull();
    manipulator.pointerDown(at(GRAB.x, GRAB.y));
    manipulator.pointerMove(at(GRAB.x + 20, GRAB.y));
    await settle();
    kernel.refuse = { code: 'Cage.Test', elements: [], names: [], numbers: [] };
    manipulator.pointerUp();
    await settle();
    expect(ui.getState().handleValue).toBeNull();
    expect(app.store.getState().subd?.previewing).toBe(false);
  });
});

/** A frame the kernel double reports: at the centre of the first face, turned a quarter about z. */
const TURNED: FrameView = { origin: [50, 50, 0], x: [0, 1, 0], y: [-1, 0, 0], z: [0, 0, 1] };

/** The frame of the kernel double for the turns: the world turned an eighth of a turn about x, so that its arcs show. */
const TILTED: FrameView = {
  origin: [50, 50, 0],
  x: [1, 0, 0],
  y: [0, Math.SQRT1_2, Math.SQRT1_2],
  z: [0, -Math.SQRT1_2, Math.SQRT1_2],
};

/** The rotation asked for after the arc about the third axis of the tilted frame is dragged a few pixels in a space. */
async function turned(space: HandleSpace) {
  const context = await selected(space, TILTED);
  const arc = shownHandles(
    (point) => ({ x: point[0], y: -point[1] }),
    { origin: TILTED.origin, axes: [TILTED.x, TILTED.y, TILTED.z] },
    1,
  )
    .filter((handle) => handle.handle.kind === 'turn' && handle.handle.axis === 2)
    .flatMap((handle) => handle.path);
  const grab = arc[Math.floor(arc.length / 2)];
  if (grab === undefined) {
    throw new Error('the arc has a path');
  }
  expect(context.manipulator.pointerDown(at(grab.x, grab.y))).toBe(true);
  context.manipulator.pointerMove(at(grab.x + 6, grab.y + 6));
  context.manipulator.pointerUp();
  await settle();
  const [op] = edits(context)[0] ?? [];
  if (op?.type !== 'transform' || op.motion.type !== 'rotation') {
    throw new Error('the drag of an arc turns');
  }
  return { motion: op.motion, space: op.space, shown: context.ui.getState().handleValue };
}

describe('the spaces of the handle', () => {
  it('stands along the normal by default, once the kernel answered', async () => {
    const context = await openCage();
    context.kernel.frame = TURNED;
    const manipulator = createManipulator(context.app, context.ui, context.viewer);
    context.app.actions.setSubdSelection([face(1)]);
    expect(manipulator.takes(UP)).toBe(false);
    await settle();
    expect(manipulator.takes(UP)).toBe(true);
    expect(context.transport.requestsOf('subdFrame')).toHaveLength(1);
    expect(context.transport.requestsOf('subdFrame')[0]?.elements).toEqual([face(1)]);
  });

  it('moves by a vector of the world along the axes of the frame in the space Selection', async () => {
    const context = await selected('selection', TURNED);
    // The arrow of the first axis of the frame points along the world y axis: up on the screen, not to the right.
    expect(context.manipulator.takes(GRAB)).toBe(false);
    context.manipulator.pointerDown(at(UP.x, UP.y));
    context.manipulator.pointerMove(at(UP.x, UP.y - 10));
    await settle();
    expect(previewed(context)?.[0]).toMatchObject(translation([0, 10, 0]));
  });

  it('moves by coordinates of the frame in the space Normal, for the kernel to read in each vertex', async () => {
    const context = await selected('normal', TURNED);
    context.manipulator.pointerDown(at(UP.x, UP.y));
    context.manipulator.pointerMove(at(UP.x, UP.y - 10));
    await settle();
    // Ten along the first axis of the frame: the coordinates (10, 0, 0), not a vector of the world.
    expect(previewed(context)?.[0]).toMatchObject(translation([10, 0, 0], 'normal'));
  });

  it('turns about the axis of the frame as a vector of the world in the space Selection', async () => {
    const { motion, space, shown } = await turned('selection');
    expect(space).toBe('world');
    expect(motion.axis[0]).toBeCloseTo(0, 9);
    expect(motion.axis[1]).toBeCloseTo(-Math.SQRT1_2, 9);
    expect(motion.axis[2]).toBeCloseTo(Math.SQRT1_2, 9);
    expect(shown).toMatchObject({ label: 'handle.turned', unit: 'angle', value: motion.angle });
  });

  it('turns about the axis of the frame in coordinates, the third axis of the world, in the space Normal', async () => {
    expect(await turned('normal')).toMatchObject({ space: 'normal', motion: { axis: [0, 0, 1] } });
  });

  it('stands in the axes of the camera in the space View, as vectors of the world', async () => {
    const context = await selected('view');
    // The camera is turned a quarter about z: its right axis is the world y axis.
    const half = Math.SQRT1_2;
    context.viewer.cameraState = { orientation: [0, 0, half, half], target: [0, 0, 0], height: 100 };
    context.manipulator.pointerDown(at(UP.x, UP.y));
    context.manipulator.pointerMove(at(UP.x, UP.y - 10));
    await settle();
    const op = previewed(context)?.[0];
    const offset = op?.type === 'transform' && op.motion.type === 'translation' ? op.motion.offset : [];
    expect(offset[0]).toBeCloseTo(0, 9);
    expect(offset[1]).toBeCloseTo(10, 9);
  });

  it('asks again when the selection is another, and shows no frame of the earlier one', async () => {
    const context = await selected('selection', TURNED);
    context.app.actions.setSubdSelection([face(2)]);
    expect(context.manipulator.takes({ x: 150, y: UP.y })).toBe(false);
    await settle();
    expect(context.manipulator.takes({ x: 150, y: UP.y })).toBe(true);
    expect(context.transport.requestsOf('subdFrame')[1]?.elements).toEqual([face(2)]);
  });

  it('asks again after an edit changed the cage, but not while a preview is shown', async () => {
    const context = await selected('selection', TURNED);
    const asked = () => context.transport.requestsOf('subdFrame').length;
    const before = asked();
    await context.app.actions.previewSubd([{ type: 'flip', faces: [face(1)] }]);
    await settle();
    expect(asked()).toBe(before);
    context.kernel.leaves = [face(1)];
    await context.app.actions.editSubd([{ type: 'flip', faces: [face(1)] }]);
    await vi.waitFor(() => expect(asked()).toBeGreaterThan(before));
  });
});

describe('a drag of the box beside the centre', () => {
  it('scales along every axis by the ratio of the distances of the pointer from the centre', async () => {
    const context = await selected();
    const { manipulator, ui } = context;
    // The centre of the first face lies at (50, -50) on the screen; the box stands opposite to the arrows of x and y.
    const aside = ASIDE_PX * Math.SQRT1_2;
    expect(manipulator.pointerDown(at(50 - aside, -50 + aside))).toBe(true);
    manipulator.pointerMove(at(50 - 2 * aside, -50 + 2 * aside));
    await settle();
    const op = previewed(context)?.[0];
    const factors = op?.type === 'transform' && op.motion.type === 'scaling' ? op.motion.factors : [];
    expect(factors).toHaveLength(3);
    factors.forEach((factor) => expect(factor).toBeCloseTo(2, 9));
    expect(ui.getState().handleValue).toMatchObject({ label: 'handle.scaled', unit: 'factor' });
  });
});

describe('the settings of the handle and the tool Transform', () => {
  it('are the same: a change in the values of the tool is one of the handle', async () => {
    const { app, ui } = await selected();
    app.actions.setSubdTool({ id: TRANSFORM_TOOL.id, values: defaultValues(TRANSFORM_TOOL), selective: true });
    // Choosing the tool alone changes nothing.
    expect(ui.getState().handleSettings.space).toBe('world');
    app.actions.setSubdValues({ space: 'view', soft: true, reach: 'rings', rings: 4 });
    expect(ui.getState().handleSettings).toMatchObject({ space: 'view', softness: { reach: 'rings', rings: 4 } });
  });

  it('make a drag soft', async () => {
    const context = await selected();
    setRings(context, 2);
    await settle();
    context.manipulator.dragElement(face(1), { x: 60, y: -40 }, at(60, -50));
    context.manipulator.pointerUp();
    await settle();
    expect(edits(context)[0]?.[0]).toMatchObject({ soft: { reach: { type: 'rings', count: 2 }, falloff: 'smooth' } });
  });
});
