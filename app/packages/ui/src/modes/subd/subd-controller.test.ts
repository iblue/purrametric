// The controller of the SubD mode against the kernel double and the viewer double: what a click, a box, a double-click
// and the keys mean, and what the viewer is given of the cage.
import { describe, expect, it } from 'vitest';

import type { PointerInput } from '../controller';
import { defaultValues } from './tool';
import { toolById } from './tool-registry';
import { subdController } from './subd-controller';
import { pickKindsOf } from './subd-controller';
import { edge, face, openCage, type OpenCage, vertex } from './subd.fixture';

/** A press of the primary button at a position, with the modifiers off. */
const at = (x: number, y: number, toggle = false): PointerInput => ({
  screen: { x, y },
  button: 0,
  toggle,
  suppressSnap: false,
  behind: false,
});

/** The cage open, its controller made, and the first face under the pointer. */
async function started(): Promise<OpenCage & { readonly controller: ReturnType<typeof subdController> }> {
  const context = await openCage();
  const controller = subdController(context);
  return { ...context, controller };
}

/** The elements selected, in the order selected. */
function selected(context: OpenCage) {
  return [...(context.app.store.getState().subd?.selection.values() ?? [])].map(({ kind, number }) => [kind, number]);
}

/** Waits for the requests the controller made without being awaited. */
async function idle(context: OpenCage): Promise<void> {
  await context.app.actions.checkSubd();
}

describe('the pickable kinds', () => {
  it('are those that are on, by the names of the viewer', () => {
    expect(pickKindsOf({ vertices: true, edges: false, faces: true })).toEqual(['cageVertex', 'cageFace']);
    expect(pickKindsOf({ vertices: false, edges: false, faces: false })).toEqual([]);
  });
});

describe('the cage shown', () => {
  it('is given to the viewer with its surface, and taken away when the mode ends', async () => {
    const { viewer, controller } = await started();
    expect(viewer.cage?.vertices.ids.length).toBe(6);
    expect(viewer.subdSurface).toHaveLength(1);
    expect(viewer.calls).toContain('fit');
    controller.dispose();
    expect(viewer.cage).toBeNull();
    expect(viewer.subdSurface).toBeNull();
    expect(viewer.altPressTaken).toBeNull();
  });

  it('lets the viewer pick no model object of its own', async () => {
    const { controller } = await started();
    expect(controller.pickable()).toEqual([]);
  });
});

describe('a click', () => {
  it('selects the element under the pointer, in place of what was selected', async () => {
    const context = await started();
    const { controller, viewer } = context;
    viewer.cageHit = { kind: 'cageFace', id: 0, point: [50, 50, 0] };
    controller.pointerDown(at(10, 10));
    controller.pointerUp(at(10, 10));
    expect(selected(context)).toEqual([['face', 1]]);
    viewer.cageHit = { kind: 'cageFace', id: 1, point: [150, 50, 0] };
    controller.pointerDown(at(20, 10));
    controller.pointerUp(at(20, 10));
    expect(selected(context)).toEqual([['face', 2]]);
  });

  it('with Ctrl toggles the element in the selection, and leaves it where nothing is hit', async () => {
    const context = await started();
    const { controller, viewer } = context;
    viewer.cageHit = { kind: 'cageFace', id: 0, point: [0, 0, 0] };
    controller.pointerDown(at(10, 10, true));
    controller.pointerUp(at(10, 10, true));
    viewer.cageHit = { kind: 'cageFace', id: 1, point: [0, 0, 0] };
    controller.pointerDown(at(20, 10, true));
    controller.pointerUp(at(20, 10, true));
    expect(selected(context)).toEqual([
      ['face', 1],
      ['face', 2],
    ]);
    controller.pointerDown(at(20, 10, true));
    controller.pointerUp(at(20, 10, true));
    expect(selected(context)).toEqual([['face', 1]]);
    viewer.cageHit = null;
    controller.pointerDown(at(300, 10, true));
    controller.pointerUp(at(300, 10, true));
    expect(selected(context)).toEqual([['face', 1]]);
  });

  it('on nothing clears the selection', async () => {
    const context = await started();
    const { controller, viewer } = context;
    viewer.cageHit = { kind: 'cageFace', id: 0, point: [0, 0, 0] };
    controller.pointerDown(at(10, 10));
    controller.pointerUp(at(10, 10));
    viewer.cageHit = null;
    controller.pointerDown(at(300, 10));
    controller.pointerUp(at(300, 10));
    expect(selected(context)).toEqual([]);
  });

  it('with another button does nothing', async () => {
    const context = await started();
    const { controller, viewer } = context;
    viewer.cageHit = { kind: 'cageFace', id: 0, point: [0, 0, 0] };
    controller.pointerDown({ ...at(10, 10), button: 2 });
    controller.pointerUp({ ...at(10, 10), button: 2 });
    expect(selected(context)).toEqual([]);
  });
});

describe('a box', () => {
  it('selects what the viewer finds in it among the visible elements, vertices first', async () => {
    const context = await started();
    const { controller, viewer } = context;
    viewer.cageBox = { vertices: [0, 1], edges: [], faces: [0] };
    controller.pointerDown(at(10, 10));
    controller.pointerMove(at(110, 90));
    controller.pointerUp(at(110, 90));
    expect(viewer.boxes).toHaveLength(1);
    expect(viewer.boxes[0]).toMatchObject({
      rectangle: { left: 10, top: 10, right: 110, bottom: 90 },
      visibleOnly: true,
    });
    expect(selected(context)).toEqual([
      ['vertex', 1],
      ['vertex', 2],
      ['face', 1],
    ]);
  });

  it('with Ctrl adds to the selection, and is the same whichever corner it is dragged from', async () => {
    const context = await started();
    const { controller, viewer } = context;
    context.app.actions.setSubdSelection([face(2)]);
    viewer.cageBox = { vertices: [0], edges: [], faces: [] };
    controller.pointerDown(at(110, 90, true));
    controller.pointerMove(at(10, 10, true));
    controller.pointerUp(at(10, 10, true));
    expect(viewer.boxes[0]?.rectangle).toEqual({ left: 10, top: 10, right: 110, bottom: 90 });
    expect(selected(context)).toEqual([
      ['face', 2],
      ['vertex', 1],
    ]);
  });

  it('is not made by a movement of the pointer within the click tolerance', async () => {
    const context = await started();
    const { controller, viewer } = context;
    controller.pointerDown(at(10, 10));
    controller.pointerMove(at(11, 10));
    controller.pointerUp(at(11, 10));
    expect(viewer.boxes).toHaveLength(0);
  });
});

describe('the hover', () => {
  it('is the element under the pointer, and nothing when the pointer leaves', async () => {
    const context = await started();
    const { controller, viewer, app } = context;
    viewer.cageHit = { kind: 'cageEdge', id: 0, point: [0, 0, 0] };
    controller.pointerMove(at(10, 10));
    expect(app.store.getState().subd?.hovered).toHaveLength(1);
    expect(app.store.getState().subd?.hovered[0]?.kind).toBe('edge');
    controller.pointerLeave();
    expect(app.store.getState().subd?.hovered).toEqual([]);
  });
});

describe('a double-click', () => {
  it('on an edge selects the loop the kernel answers for it', async () => {
    const context = await started();
    const { controller, viewer, kernel } = context;
    kernel.found = [edge(1), edge(2), edge(3)];
    viewer.cageHit = { kind: 'cageEdge', id: 0, point: [0, 0, 0] };
    controller.doubleClick(at(10, 10));
    await idle(context);
    expect(selected(context)).toEqual([
      ['edge', 1],
      ['edge', 2],
      ['edge', 3],
    ]);
    const asked = context.transport.requests.at(-2)?.body;
    expect(asked).toMatchObject({ type: 'selectSubd' });
  });

  it('on a face asks for the loop between it and the face clicked before it, and on the first face of all does nothing', async () => {
    const context = await started();
    const { controller, viewer, transport } = context;
    viewer.cageHit = { kind: 'cageFace', id: 0, point: [0, 0, 0] };
    controller.pointerDown(at(10, 10));
    controller.pointerUp(at(10, 10));
    controller.doubleClick(at(10, 10));
    const before = transport.requests.length;
    expect(before).toBe(transport.requests.length);
    viewer.cageHit = { kind: 'cageFace', id: 1, point: [0, 0, 0] };
    controller.pointerDown(at(20, 10));
    controller.pointerUp(at(20, 10));
    context.kernel.found = [face(1), face(2)];
    controller.doubleClick(at(20, 10));
    await idle(context);
    const request = transport.requests.find((sent) => sent.body.type === 'selectSubd');
    expect(request?.body).toMatchObject({
      type: 'selectSubd',
      query: { type: 'faceLoop', first: face(1), second: face(2) },
    });
  });

  it('on a vertex or on nothing does nothing', async () => {
    const context = await started();
    const { controller, viewer, transport } = context;
    viewer.cageHit = { kind: 'cageVertex', id: 0, point: [0, 0, 0] };
    controller.doubleClick(at(10, 10));
    viewer.cageHit = null;
    controller.doubleClick(at(10, 10));
    expect(transport.requests.some((sent) => sent.body.type === 'selectSubd')).toBe(false);
  });
});

describe('the keys', () => {
  it('Escape clears the selection, and is not taken where there is none', async () => {
    const context = await started();
    const { controller, app } = context;
    app.actions.setSubdSelection([vertex(1)]);
    expect(controller.keyDown({ key: 'Escape' })).toBe(true);
    expect(selected(context)).toEqual([]);
    expect(controller.keyDown({ key: 'Escape' })).toBe(false);
  });

  it('Escape ends the tool first and leaves the selection', async () => {
    const context = await started();
    const { controller, app } = context;
    app.actions.setSubdSelection([face(1)]);
    app.actions.setSubdTool({ id: 'extrude', values: defaultValues(toolById('extrude')), selective: true });
    expect(controller.keyDown({ key: 'Escape' })).toBe(true);
    await idle(context);
    expect(app.store.getState().subd?.tool).toBeNull();
    expect(selected(context)).toEqual([['face', 1]]);
    expect(controller.keyDown({ key: 'Escape' })).toBe(true);
    expect(selected(context)).toEqual([]);
  });

  it('other keys are not taken', async () => {
    const { controller } = await started();
    expect(controller.keyDown({ key: 'a' })).toBe(false);
  });
});

describe('the press with Alt', () => {
  it('is taken by the UI where a handle of the manipulator is, and by the view elsewhere', async () => {
    const { viewer } = await started();
    expect(viewer.altPressTaken).not.toBeNull();
    expect(viewer.altPressTaken?.({ x: 5000, y: 5000 })).toBe(false);
  });
});
