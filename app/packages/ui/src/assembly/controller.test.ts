// The 3D view on the pages of an assembly, on the kernel double and the viewer double, which sees one millimetre as one
// pixel from above: a click puts a component, a face or a base plane into a page or places the component chosen to
// insert, the chosen one follows the pointer, and a drag of a handle moves a component or adds a step to an exploded
// view once it ends; in the model a drag of a component pulls it by its mates.
import type { ScriptedTransport } from '@purrametric/kernel-client/testing';
import type { AssemblyRequest } from '@purrametric/protocol';
import type { OverlayContext } from '@purrametric/viewer/api';
import { silentContext } from '@purrametric/viewer/testing';
import { describe, expect, it, vi } from 'vitest';

import { RAY_HEIGHT, ViewerDouble } from '../components/shell.fixture';
import type { PointerInput } from '../modes/controller';
import { ARC_RADIUS, HANDLE_LENGTH_PX, type ManipulatorFrame, WORLD_FRAME_AXES } from '../modes/manipulator';
import { modelController } from '../modes/model-controller';
import { BOLT, EXPLODE, PLACED, startedAssembly } from './assembly.fixture';
import { assemblyController } from './controller';
import { DRAG_THRESHOLD, grabbedBy } from './drag';
import { createGizmo } from './gizmo';
import { MATE_B_FIELD, matePage, newMate } from './mate-draft';
import { closeAssemblyPage, openAssemblyPage, PLANE_FIELD, SEEDS_FIELD } from './pages';

/** A press or a move of the primary button at a position of the screen. */
const at = (x: number, y: number): PointerInput => ({
  screen: { x, y },
  button: 0,
  toggle: false,
  suppressSnap: false,
  behind: false,
  fine: false,
});

/** The frame the handles stand at in the tests of the gizmo: at (11, 0, 0), along the axes of the world. */
const FRAME: ManipulatorFrame = { origin: [11, 0, 0], axes: WORLD_FRAME_AXES };

/** Where the arrow along x of a frame at (11, 0, 0) is grabbed, from above: on its shaft. */
const GRAB = { x: 11 + 0.75 * HANDLE_LENGTH_PX, y: 0 } as const;

/** A point on the arc about z of a frame at (11, 0, 0), seen from above, at `turn` radians from x. */
function onArc(turn: number) {
  return { x: 11 + Math.cos(turn) * ARC_RADIUS * HANDLE_LENGTH_PX, y: -Math.sin(turn) * ARC_RADIUS * HANDLE_LENGTH_PX };
}

/** The requests of the assembly of the type `type` sent so far (the store also saves the assembly after a change). */
function sent<T extends AssemblyRequest['type']>(transport: ScriptedTransport, type: T) {
  return transport
    .requestsOf('assembly')
    .map((body) => body.request)
    .filter((request): request is AssemblyRequest & { type: T } => request.type === type);
}

/** An overlay from above whose context records the dashes set. */
function dashedOverlay(): { readonly overlay: OverlayContext; readonly dashes: number[][] } {
  const dashes: number[][] = [];
  const context = silentContext({ setLineDash: (dash: number[]) => dashes.push(dash) });
  return {
    overlay: { context, project: (p) => ({ x: p[0], y: -p[1] }), pixel: 1, occluded: () => false, theme: 'light' },
    dashes,
  };
}

describe('the handles of a rigid motion', () => {
  it('take a press on a handle only, and none while they stand nowhere', () => {
    const gizmo = createGizmo(new ViewerDouble(), () => FRAME);
    expect(gizmo.pointerMove(at(GRAB.x, GRAB.y))).toBe(true);
    expect(gizmo.pointerMove(at(500, 500))).toBe(false);
    expect(gizmo.pointerDown(at(500, 500))).toBe(false);
    expect(createGizmo(new ViewerDouble(), () => null).pointerDown(at(GRAB.x, GRAB.y))).toBe(false);
  });

  it('stand for the shift of a drag of an arrow, given when the drag ends, and for none without a move', () => {
    const gizmo = createGizmo(new ViewerDouble(), () => FRAME);
    expect(gizmo.pointerDown(at(GRAB.x, GRAB.y))).toBe(true);
    expect(gizmo.pointerUp()).toBeNull();
    gizmo.pointerDown(at(GRAB.x, GRAB.y));
    gizmo.pointerMove(at(GRAB.x + 20, GRAB.y + 7));
    const motion = gizmo.pointerUp();
    expect(motion?.kind === 'shift' && motion.shift.map((value) => Math.round(value))).toEqual([20, 0, 0]);
    expect(gizmo.pointerUp()).toBeNull();
  });

  it('stand for the turn of a drag along an arc, about its axis through the frame', () => {
    const gizmo = createGizmo(new ViewerDouble(), () => FRAME);
    const turn = 0.3;
    expect(gizmo.pointerDown(at(onArc(Math.PI / 4).x, onArc(Math.PI / 4).y))).toBe(true);
    gizmo.pointerMove(at(onArc(Math.PI / 4 + turn).x, onArc(Math.PI / 4 + turn).y));
    const motion = gizmo.pointerUp();
    expect(motion).toMatchObject({ kind: 'turn', origin: [11, 0, 0], axis: [0, 0, 1] });
    expect(motion?.kind === 'turn' && motion.angle).toBeCloseTo(turn);
  });

  it('end a drag without a motion when the pointer leaves the view', () => {
    const gizmo = createGizmo(new ViewerDouble(), () => FRAME);
    gizmo.pointerDown(at(GRAB.x, GRAB.y));
    gizmo.pointerMove(at(GRAB.x + 20, GRAB.y));
    gizmo.pointerLeave();
    expect(gizmo.pointerUp()).toBeNull();
  });

  it('draw the path of a shift while it is dragged', () => {
    const gizmo = createGizmo(new ViewerDouble(), () => FRAME);
    const { overlay, dashes } = dashedOverlay();
    gizmo.paint(overlay);
    expect(dashes).toEqual([]);
    gizmo.pointerDown(at(GRAB.x, GRAB.y));
    gizmo.pointerMove(at(GRAB.x + 20, GRAB.y));
    gizmo.paint(overlay);
    expect(dashes).toHaveLength(1);
  });
});

describe('the 3D view on a page of the assembly', () => {
  it('lets the user pick what the active field takes, and puts a component clicked into the seeds of a mirror', async () => {
    const context = await startedAssembly();
    const { app, ui, viewer } = context;
    const controller = assemblyController(context);
    openAssemblyPage(app, ui, { kind: 'mirror', target: null, seeds: [], plane: null });
    expect(ui.getState().activeField).toBe(SEEDS_FIELD);
    expect(controller.pickable()).toEqual(['placement']);
    viewer.hit = { kind: 'placement', placement: 2, object: 'face', name: 7, point: [0, 0, 0], local: [0, 0, 0] };
    controller.pointerDown(at(0, 0));
    expect(app.store.getState().mode).toMatchObject({ kind: 'assembly', page: { seeds: [14] } });
    ui.setState({ activeField: PLANE_FIELD });
    expect(controller.pickable()).toEqual(['placement', 'basePlane']);
  });

  it('marks the component under the pointer as hovered, and none on a base plane', async () => {
    const context = await startedAssembly();
    const { app, ui, viewer } = context;
    const controller = assemblyController(context);
    openAssemblyPage(app, ui, { kind: 'mirror', target: null, seeds: [], plane: null });
    viewer.hit = { kind: 'placement', placement: 0, object: 'face', name: 7, point: [0, 0, 0], local: [0, 0, 0] };
    controller.pointerMove(at(0, 0));
    expect(app.store.getState().hover).toBe(11);
    viewer.hit = { kind: 'basePlane', plane: 'Top', point: [0, 0, 0] };
    controller.pointerMove(at(0, 0));
    expect([app.store.getState().hover, ui.getState().hoverPlane]).toEqual([null, 'Top']);
  });

  it('follows the pointer with the component chosen, places it where a click hits, and closes the page', async () => {
    const context = await startedAssembly();
    const { app, ui, viewer, transport } = context;
    const controller = assemblyController(context);
    const source = { source: { type: 'existing', definition: BOLT }, label: 'Bolt' } as const;
    openAssemblyPage(app, ui, { kind: 'insert', source });
    viewer.hit = { kind: 'placement', placement: 0, object: 'face', name: 7, point: [4, 5, 6], local: [4, 5, 6] };
    controller.pointerMove(at(4, -5));
    expect(ui.getState().placing).toEqual({ definition: BOLT, at: [4, 5, 6] });
    controller.pointerLeave();
    expect(ui.getState().placing).toBeNull();
    controller.pointerDown(at(4, -5));
    await vi.waitFor(() => expect(app.store.getState().mode.kind).toBe('model'));
    expect(sent(transport, 'insertComponent')).toMatchObject([
      {
        type: 'insertComponent',
        source: { type: 'existing', definition: BOLT },
        at: [4, 5, 6],
      },
    ]);
  });

  it('moves a component by a drag of an arrow, sent once the drag ends', async () => {
    const context = await startedAssembly();
    const { app, ui, transport } = context;
    const controller = assemblyController(context);
    openAssemblyPage(app, ui, { kind: 'move', component: 11 });
    controller.pointerDown(at(GRAB.x, GRAB.y));
    controller.pointerMove(at(GRAB.x + 20, GRAB.y));
    expect(sent(transport, 'moveComponent')).toEqual([]);
    controller.pointerUp(at(GRAB.x + 20, GRAB.y));
    await vi.waitFor(() => expect(sent(transport, 'moveComponent')).toHaveLength(1));
    const [request] = sent(transport, 'moveComponent');
    expect(request).toMatchObject({ component: 11, motion: { type: 'translate' } });
    expect(request?.motion.type === 'translate' && request.motion.shift).toEqual([20, 0, 0]);
    expect(app.store.getState().mode).toMatchObject({ kind: 'assembly', page: { component: 11 } });
  });

  it('adds a step to the exploded view by a drag of the handles at the first component it moves', async () => {
    const context = await startedAssembly();
    const { app, ui, transport } = context;
    const controller = assemblyController(context);
    openAssemblyPage(app, ui, { kind: 'explode', view: EXPLODE, moved: [11, 12] });
    controller.pointerDown(at(GRAB.x, GRAB.y));
    controller.pointerMove(at(GRAB.x + 20, GRAB.y));
    controller.pointerUp(at(GRAB.x + 20, GRAB.y));
    await vi.waitFor(() =>
      expect(sent(transport, 'editExplodeStep').at(0)).toMatchObject({
        view: EXPLODE,
        step: null,
        moved: [
          { path: [11], body: null },
          { path: [12], body: null },
        ],
        motion: { type: 'translate', direction: [1, 0, 0], distance: 20 },
      }),
    );
    closeAssemblyPage(app, ui);
    expect([app.store.getState().mode.kind, ui.getState().activeField]).toEqual(['model', null]);
  });

  it('takes the next empty reference of a mate after a pick into the first', async () => {
    const context = await startedAssembly();
    const { app, ui, viewer } = context;
    const controller = assemblyController(context);
    openAssemblyPage(app, ui, matePage(null, newMate()));
    viewer.hit = { kind: 'placement', placement: 0, object: 'face', name: 7, point: [0, 0, 0], local: [0, 0, 0] };
    controller.pointerDown(at(0, 0));
    expect(ui.getState().activeField).toBe(MATE_B_FIELD);
    viewer.hit = { kind: 'basePlane', plane: 'Top', point: [0, 0, 0] };
    controller.pointerDown(at(0, 0));
    expect(app.store.getState().mode).toMatchObject({
      page: {
        draft: {
          a: { type: 'on', source: { path: [11], reference: 7 } },
          b: { type: 'assembly', base: { type: 'plane', plane: 'Top' } },
        },
      },
    });
    expect(ui.getState().activeField).toBe(MATE_B_FIELD);
  });
});

/** A press on the placement `placement` at the point (1, 2, 3) of its definition. */
const onPlacement = (placement: number) =>
  ({ kind: 'placement', placement, object: 'face', name: 7, point: [0, 0, 0], local: [1, 2, 3] }) as const;

describe('dragging a component of the assembly that is the model', () => {
  it('pulls the point grabbed along the ray under the pointer once it moved, and ends as one step', async () => {
    const context = await startedAssembly();
    const { app, viewer, transport } = context;
    const controller = modelController(context);
    viewer.hit = onPlacement(0);
    controller.pointerDown(at(0, 0));
    expect(app.store.getState().selection).toEqual([11]);
    controller.pointerMove(at(DRAG_THRESHOLD - 1, 0));
    expect(sent(transport, 'drag')).toEqual([]);
    controller.pointerMove(at(20, 10));
    await vi.waitFor(() => expect(app.store.getState().assembly?.placed?.occurrences).toEqual(PLACED));
    expect(sent(transport, 'drag')).toEqual([
      { type: 'drag', path: [11], grab: [1, 2, 3], origin: [20, -10, RAY_HEIGHT], direction: [0, 0, -1] },
    ]);
    controller.pointerUp(at(20, 10));
    await vi.waitFor(() => expect(sent(transport, 'endDrag')).toHaveLength(1));
    await vi.waitFor(() => expect(app.store.getState().assembly?.placed).toBeNull());
  });

  it('grabs a component placed by the user only, in its nested occurrence, and a click stays a click', async () => {
    const context = await startedAssembly();
    const { app, transport } = context;
    expect(grabbedBy(app, onPlacement(2))).toEqual({ path: [14, 15], grab: [1, 2, 3] });
    // Fixed, a pattern instance, a mirror image, a base plane: nothing to drag.
    for (const hit of [onPlacement(1), onPlacement(3), onPlacement(4)]) {
      expect(grabbedBy(app, hit)).toBeNull();
    }
    expect(grabbedBy(app, { kind: 'basePlane', plane: 'Top', point: [0, 0, 0] })).toBeNull();
    const controller = modelController(context);
    context.viewer.hit = onPlacement(0);
    controller.pointerDown(at(0, 0));
    controller.pointerUp(at(0, 0));
    controller.pointerDown({ ...at(0, 0), toggle: true });
    controller.pointerMove(at(20, 0));
    controller.pointerLeave();
    expect([sent(transport, 'drag'), sent(transport, 'endDrag')]).toEqual([[], []]);
  });
});
