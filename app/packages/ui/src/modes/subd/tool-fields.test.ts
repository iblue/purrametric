// Picking objects of the model into the fields of the tools of the SubD mode: which field is active when a tool starts, what
// the 3D view lets the pointer pick while one is, what a click puts into it, and how the cage gets the pointer back.
import type { ModelHit } from '@purrametric/viewer/api';
import { describe, expect, it } from 'vitest';

import type { PointerInput } from '../controller';
import { subdController } from './subd-controller';
import { activeField, firstFieldId, pickableByTool, sectionFieldId, toolFields } from './tool-fields';
import { applyTool, startTool } from './tool-run';
import { toolById } from './tool-registry';
import { defaultValues } from './tool';
import { face, openCage, type OpenCage, vertex } from './subd.fixture';

/** A press of the primary button at a position. */
const at = (x: number, y: number): PointerInput => ({
  screen: { x, y },
  button: 0,
  toggle: false,
  suppressSnap: false,
  behind: false,
  fine: false,
});

/** A hit of a curve of a sketch under the pointer. */
const curve = (name: number, point: readonly [number, number, number] = [1, 2, 3]): ModelHit => ({
  kind: 'sketchCurve',
  name,
  point,
});

/** The cage open and the controller of its mode made. */
async function started(): Promise<OpenCage & { readonly controller: ReturnType<typeof subdController> }> {
  const context = await openCage();
  return { ...context, controller: subdController(context) };
}

/** The values of the tool the store holds. */
function values(context: OpenCage) {
  return context.app.store.getState().subd?.tool?.values;
}

describe('the fields of a tool', () => {
  it('are one per list of objects, one per section, and one per point, in the order of the parameters', () => {
    const sweep = toolById('sweep');
    expect(toolFields(sweep, defaultValues(sweep)).map((field) => field.id)).toEqual([
      'profiles',
      'path',
      'rail',
      'mark',
    ]);
    const loft = toolById('loft');
    expect(toolFields(loft, defaultValues(loft)).map((field) => field.id)).toEqual([
      sectionFieldId('sections', 0),
      sectionFieldId('sections', 1),
    ]);
    expect(toolFields(toolById('box'), defaultValues(toolById('box')))).toEqual([]);
  });

  it('start with the first of them active, and a tool without any has none', () => {
    expect(firstFieldId(toolById('revolve'), defaultValues(toolById('revolve')))).toBe('curves');
    expect(firstFieldId(toolById('cylinder'), defaultValues(toolById('cylinder')))).toBeNull();
  });
});

describe('a tool that takes objects of the model', () => {
  it('starts with its first field active, so that the view picks the kinds of the field and not the cage', async () => {
    const context = await started();
    expect(context.controller.pickable()).toEqual([]);
    await startTool(context.app, context.ui, toolById('revolve'));
    expect(context.ui.getState().activeField).toBe('curves');
    expect(context.controller.pickable()).toEqual(['sketchCurve', 'sketchPiece', 'edge', 'edgePiece']);
    expect(activeField(context.app, context.ui)?.id).toBe('curves');
  });

  it('puts the curve under the pointer into the active field on a press, and takes it out on another', async () => {
    const context = await started();
    await startTool(context.app, context.ui, toolById('pipe'));
    context.viewer.hit = curve(7);
    context.controller.pointerDown(at(10, 10));
    expect(values(context)?.['path']).toEqual([7]);
    context.viewer.hit = curve(9);
    context.controller.pointerDown(at(10, 10));
    expect(values(context)?.['path']).toEqual([7, 9]);
    context.viewer.hit = curve(7);
    context.controller.pointerDown(at(10, 10));
    expect(values(context)?.['path']).toEqual([9]);
    // The press took the object: it selected nothing of the cage.
    expect(context.app.store.getState().subd?.selection.size).toBe(0);
  });

  it('previews what the tool builds from the objects picked', async () => {
    const context = await started();
    await startTool(context.app, context.ui, toolById('pipe'));
    context.viewer.hit = curve(7);
    context.controller.pointerDown(at(10, 10));
    await Promise.resolve();
    await context.app.actions.checkSubd();
    const previews = context.transport.requestsOf('previewSubd');
    expect(previews.at(-1)?.ops[0]).toMatchObject({ type: 'pipe', path: [7] });
  });

  it('gives the view back to the cage once the tool is applied', async () => {
    const context = await started();
    await startTool(context.app, context.ui, toolById('pipe'));
    context.viewer.hit = curve(7);
    context.controller.pointerDown(at(10, 10));
    await applyTool(context.app);
    expect(context.app.store.getState().subd?.tool).toBeNull();
    expect(context.ui.getState().activeField).toBeNull();
    expect(context.controller.pickable()).toEqual([]);
  });

  it('takes no object that does not fit the field, and the press then falls to the cage', async () => {
    const context = await started();
    await startTool(context.app, context.ui, toolById('revolve'));
    context.viewer.hit = { kind: 'face', name: 3, point: [0, 0, 0] };
    context.viewer.cageHit = { kind: 'cageFace', id: 0, point: [0, 0, 0] };
    context.controller.pointerDown(at(10, 10));
    expect(values(context)?.['curves']).toEqual([]);
  });

  it('keeps one box per section, and a click goes to the section that is active', async () => {
    const context = await started();
    await startTool(context.app, context.ui, toolById('loft'));
    context.viewer.hit = curve(1);
    context.controller.pointerDown(at(1, 1));
    context.ui.setState({ activeField: sectionFieldId('sections', 1) });
    context.viewer.hit = curve(2);
    context.controller.pointerDown(at(1, 1));
    expect(values(context)?.['sections']).toEqual([[1], [2]]);
    context.app.actions.setSubdValues({ sections: [[1], [2], []] });
    context.ui.setState({ activeField: sectionFieldId('sections', 2) });
    context.viewer.hit = curve(3);
    context.controller.pointerDown(at(1, 1));
    expect(values(context)?.['sections']).toEqual([[1], [2], [3]]);
  });

  it('takes the point of a pick on a rail into the field of the point', async () => {
    const context = await started();
    await startTool(context.app, context.ui, toolById('sweep'));
    context.ui.setState({ activeField: 'mark' });
    context.viewer.hit = curve(4, [5, 6, 7]);
    context.controller.pointerDown(at(1, 1));
    expect(values(context)).toMatchObject({ markX: 5, markY: 6, markZ: 7, markSet: 1 });
  });

  it('puts the faces under the pointer into the faces of a Pull', async () => {
    const context = await started();
    context.app.actions.setSubdSelection([vertex(1)]);
    await startTool(context.app, context.ui, toolById('pull'));
    context.viewer.hit = { kind: 'face', name: 12, point: [0, 0, 0] };
    context.controller.pointerDown(at(1, 1));
    expect(values(context)?.['faces']).toEqual([12]);
    expect(values(context)?.['bodies']).toEqual([]);
  });

  it('emphasizes the object the field would take under the pointer, and not the cage under it', async () => {
    const context = await started();
    await startTool(context.app, context.ui, toolById('pipe'));
    context.viewer.hit = curve(7);
    context.viewer.cageHit = { kind: 'cageVertex', id: 0, point: [0, 0, 0] };
    context.controller.pointerMove(at(1, 1));
    expect(context.app.store.getState().hover).toBe(7);
    expect(context.app.store.getState().subd?.hovered).toEqual([]);
    context.viewer.hit = null;
    context.controller.pointerMove(at(1, 1));
    expect(context.app.store.getState().hover).toBeNull();
  });

  it('gives the view back to the cage on Escape, and ends the tool on the next', async () => {
    const context = await started();
    await startTool(context.app, context.ui, toolById('pipe'));
    expect(pickableByTool(context.app, context.ui)).not.toEqual([]);
    expect(context.controller.keyDown({ key: 'Escape' })).toBe(true);
    expect(context.ui.getState().activeField).toBeNull();
    expect(context.controller.pickable()).toEqual([]);
    expect(context.app.store.getState().subd?.tool?.id).toBe('pipe');
    expect(context.controller.keyDown({ key: 'Escape' })).toBe(true);
    expect(context.app.store.getState().subd?.tool).toBeNull();
  });

  it('lets the cage select while a field is active but no object of it is under the pointer', async () => {
    const context = await started();
    context.app.actions.setSubdSelection([face(1)]);
    await startTool(context.app, context.ui, toolById('match'));
    context.viewer.hit = null;
    context.viewer.cageHit = { kind: 'cageVertex', id: 1, point: [0, 0, 0] };
    context.controller.pointerDown(at(1, 1));
    context.controller.pointerUp(at(1, 1));
    expect([...(context.app.store.getState().subd?.selection.values() ?? [])]).toEqual([vertex(2)]);
  });
});
