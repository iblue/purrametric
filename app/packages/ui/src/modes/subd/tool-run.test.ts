// Tests of running tools: what a tool starts with from the selection of the model, Finish commits what the cage shows
// while a tool is chosen, a closed cage is asked nothing more about its preview, what Transform starts with, and the
// vertices of a selection.
import { change, mesh } from '@purrametric/protocol/testing';
import { describe, expect, it } from 'vitest';

import { centreOf, finishWithTool, followPreview, startTool, verticesOfSelection } from './tool-run';
import { toolById } from './tool-registry';
import { face, openCage, type OpenCage, vertex } from './subd.fixture';
import { type SubdTool, type Values } from './tool';

/** The cage open on the kernel double, its preview following the chosen tool as the mode's controller has it. */
async function following(): Promise<OpenCage & { readonly stop: () => void }> {
  const context = await openCage();
  return { ...context, stop: followPreview(context.app) };
}

/** Lets the requests the store sends without waiting go out and be answered: one turn of the task queue. */
function settle(): Promise<void> {
  return new Promise((resolve) => {
    setTimeout(resolve, 0);
  });
}

/** The types of the requests after the cage was opened, in order, without the autosaves of the part. */
function sentAfterOpen(context: OpenCage): string[] {
  const types = context.transport.requests.map((request) => request.body.type);
  return types.slice(types.lastIndexOf('openSubd') + 1).filter((type) => type !== 'savePart');
}

/** The values `tool` starts with where the faces 31 and 32 of one body and their edge 41 are there, some selected. */
async function startedWith(tool: SubdTool, selection: readonly number[]): Promise<Values | undefined> {
  const context = await openCage();
  context.kernel.model = [
    change({ bodies: [{ name: 9, solid: true, faces: [31, 32] }], faces: [mesh(31, 9, [41]), mesh(32, 9, [41])] }),
  ];
  await context.app.actions.cancelSubd();
  context.app.actions.select(selection);
  await startTool(context.app, context.ui, tool);
  return context.app.store.getState().subd?.tool?.values;
}

describe('starting a tool from the model', () => {
  it('takes the selected objects its first list takes, in the order they were selected', async () => {
    const fromFaces = toolById('fromFaces');
    expect((await startedWith(fromFaces, [32, 41, 31]))?.faces).toEqual([32, 31]);
    expect((await startedWith(fromFaces, []))?.faces).toEqual([]);
    expect((await startedWith(toolById('pipe'), [32, 41]))?.path).toEqual([41]);
  });

  it('leaves the sections of a loft empty, which the selection does not divide', async () => {
    expect((await startedWith(toolById('loft'), [41]))?.sections).toEqual([[], []]);
  });
});

describe('finishing the cage', () => {
  it('applies the tool whose preview is shown, so that a box clicked and finished is a box', async () => {
    const context = await following();
    await startTool(context.app, context.ui, toolById('box'));
    await settle();
    expect(context.transport.requestsOf('previewSubd')).not.toHaveLength(0);
    await finishWithTool(context.app);
    await settle();
    const sent = sentAfterOpen(context);
    const edit = sent.lastIndexOf('editSubd');
    expect(edit).toBeGreaterThan(-1);
    expect(sent.indexOf('finishSubd')).toBeGreaterThan(edit);
    expect(context.transport.requestsOf('editSubd').at(-1)?.ops[0]).toMatchObject({ type: 'box' });
    expect(context.app.store.getState().subd).toBeNull();
    context.stop();
  });

  it('asks the closed cage nothing more about its preview', async () => {
    const context = await following();
    await startTool(context.app, context.ui, toolById('box'));
    await settle();
    await finishWithTool(context.app);
    await settle();
    const sent = sentAfterOpen(context);
    expect(sent.slice(sent.indexOf('finishSubd') + 1)).not.toContain('endSubdPreview');
    context.stop();
  });

  it('finishes at once without a tool', async () => {
    const context = await following();
    await finishWithTool(context.app);
    await settle();
    expect(sentAfterOpen(context)).toEqual(['finishSubd']);
    context.stop();
  });

  it('stays open with the refusal shown when the kernel refuses the tool', async () => {
    const context = await following();
    await startTool(context.app, context.ui, toolById('box'));
    await settle();
    context.kernel.refuse = { code: 'Cage.CountOutOfRange.LengthFaces', elements: [], numbers: [], names: [] };
    await finishWithTool(context.app);
    await settle();
    expect(sentAfterOpen(context)).not.toContain('finishSubd');
    expect(context.app.store.getState().subd).not.toBeNull();
    context.stop();
  });
});

describe('the vertices of a selection', () => {
  it('are counted once, also where selected elements share them, and give its centre', async () => {
    const { app } = await openCage();
    const read = () => {
      const open = app.store.getState().subd;
      return open === null
        ? null
        : {
            count: verticesOfSelection(open.held.cage, open.selection).size,
            centre: centreOf(open.held.cage, open.selection),
          };
    };
    expect(read()).toEqual({ count: 0, centre: null });
    app.actions.setSubdSelection([vertex(1)]);
    expect(read()).toEqual({ count: 1, centre: [0, 0, 0] });
    // Two quads side by side have six vertices, and one of them, selected as well, counts no second time.
    app.actions.setSubdSelection([face(1), face(2), vertex(1)]);
    expect(read()).toEqual({ count: 6, centre: [100, 50, 0] });
  });
});

describe('the tool Transform', () => {
  it('starts with the space and the softness of the handle', async () => {
    const { app, ui } = await openCage();
    app.actions.setSubdSelection([face(1)]);
    ui.setState({
      handleSettings: { space: 'view', softness: { reach: 'rings', rings: 3, length: 0, falloff: 'linear' } },
    });
    await startTool(app, ui, toolById('transform'));
    expect(app.store.getState().subd?.tool?.values).toMatchObject({
      space: 'view',
      soft: true,
      reach: 'rings',
      rings: 3,
      falloff: 'linear',
    });
  });
});
