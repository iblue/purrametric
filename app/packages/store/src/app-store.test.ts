import { type ScriptedAnswer, ScriptedTransport } from '@purrametric/kernel-client/testing';
import {
  type FeatureView,
  type ModelView,
  type NameNode,
  type PartView,
  PROTOCOL_VERSION,
  type Request,
  type SketchView,
} from '@purrametric/protocol';
import { describe, expect, it } from 'vitest';

import { type App, createApp, PREVIEW_TAG } from './app-store';
import type { SketchAction } from './sketch-actions';

const FRAME = { origin: [0, 0, 0], x: [1, 0, 0], y: [0, 1, 0], z: [0, 0, 1] } satisfies SketchView['frame'];
const SKETCH_NAME = 10;

/** A view change that resets the view to nothing of the kind. */
function emptyView(kind: ModelView['kind']): ModelView {
  return { kind, reset: true, bodies: [], faces: [], removedFaces: [], sketches: [] };
}

/**
 * A kernel double with a part of sketch features and one sketch, enough for the flows of the store. Names count up
 * from 100 for the objects of the sketch.
 */
class FakeKernel {
  features: FeatureView[] = [];
  sketch: SketchView | null = null;
  nextName = 100;
  failSketchOps = false;

  part(): PartView {
    return { features: this.features, rollback: this.features.length, canUndo: true, canRedo: false };
  }

  answer = (request: Request): ScriptedAnswer => {
    const body = request.body;
    switch (body.type) {
      case 'hello':
        return { kind: 'ok', body: { type: 'hello', version: PROTOCOL_VERSION, build: 'fake', basePlanes: [] } };
      case 'newPart':
        this.features = [];
        return { kind: 'ok', body: { type: 'part', part: this.part(), views: [emptyView('Main')] } };
      case 'openPart':
        return { kind: 'ok', body: { type: 'part', part: this.part(), views: [emptyView('Main')] } };
      case 'savePart':
        return { kind: 'ok', body: { type: 'partFile', content: `part with ${this.features.length}` } };
      case 'edit': {
        if (body.edit.type !== 'insert') {
          return { kind: 'failed', error: { type: 'unsupported', code: 'Edit' } };
        }
        const names: NameNode[] = [
          { id: SKETCH_NAME, body: { type: 'numbered', owner: null, kind: 'Sketch', number: 1 } },
        ];
        this.features = [{ name: SKETCH_NAME, spec: body.edit.spec, suppressed: false, status: { type: 'ok' } }];
        return { kind: 'ok', body: { type: 'part', part: this.part(), views: [] }, names };
      }
      case 'preview': {
        if (body.edit.type !== 'insert') {
          return { kind: 'failed', error: { type: 'unsupported', code: 'Edit' } };
        }
        const status = {
          type: 'failed' as const,
          error: { code: 'Parameter.LengthNotPositive', objects: [], numbers: [0], position: null },
        };
        const features = [...this.features, { name: 1, spec: body.edit.spec, suppressed: false, status }];
        return {
          kind: 'ok',
          body: { type: 'part', part: { ...this.part(), features }, views: [emptyView('Preview')] },
        };
      }
      case 'endPreview':
        return { kind: 'ok', body: { type: 'part', part: this.part(), views: [] } };
      case 'openSketch':
        this.sketch = {
          feature: body.feature,
          frame: FRAME,
          points: [],
          entities: [],
          constraints: [],
          regions: [],
          created: [],
          conflicting: [],
          canUndo: false,
          canRedo: false,
        };
        return { kind: 'ok', body: { type: 'sketch', sketch: this.sketch } };
      case 'editSketch': {
        if (!this.sketch || this.failSketchOps) {
          return { kind: 'failed', error: { type: 'wrongState', code: 'SketchOpen' } };
        }
        const name = this.nextName++;
        this.sketch = { ...this.sketch, created: [name] };
        return { kind: 'ok', body: { type: 'sketch', sketch: this.sketch } };
      }
      case 'finishSketch':
      case 'cancelSketch':
        this.sketch = null;
        return { kind: 'ok', body: { type: 'sketchClosed', part: this.part(), views: [] } };
      case 'undo':
      case 'redo':
      case 'undoSketch':
      case 'redoSketch':
        return { kind: 'failed', error: { type: 'wrongState', code: 'History' } };
    }
  };
}

/** A started store on the fake kernel. */
async function started(kernel = new FakeKernel(), autosave: string | null = null) {
  const transport = new ScriptedTransport(kernel.answer);
  let clock = 0;
  const app = createApp({
    transport,
    storage: { load: () => autosave, save: () => true },
    now: () => clock++,
  });
  await app.actions.start();
  return { app, transport, kernel };
}

/** Lets the store's queued requests run. */
async function settle(): Promise<void> {
  await new Promise((resolve) => setTimeout(resolve, 0));
}

/** The sketch-related requests sent, without the client's own. */
function sketchOps(transport: ScriptedTransport) {
  return transport.requestsOf('editSketch').map((body) => body.op);
}

/** An extrusion of region 5 by a length. */
function extrusion(length: number) {
  return {
    type: 'extrude' as const,
    regions: [5],
    extent: { type: 'oneSide' as const, end: { type: 'blind' as const, length } },
    flip: false,
    operation: { type: 'newBody' as const },
  };
}

async function openNewSketch(app: App): Promise<void> {
  app.actions.beginFeature({ type: 'sketch', placement: { type: 'base', plane: 'Top' }, flip: false }, null, false);
  await app.actions.commitFeature();
}

describe('createApp', () => {
  it('starts with a new part when nothing was autosaved', async () => {
    const { app, transport } = await started();
    expect(app.store.getState().connection.status).toBe('ready');
    expect(app.store.getState().part?.features).toEqual([]);
    expect(transport.requestsOf('newPart')).toHaveLength(1);
  });

  it('starts with the autosaved part', async () => {
    const { transport } = await started(new FakeKernel(), 'kept');
    expect(transport.requestsOf('openPart')).toEqual([{ type: 'openPart', content: 'kept' }]);
  });

  it('passes the views of every reply to its listeners', async () => {
    const transport = new ScriptedTransport(new FakeKernel().answer);
    const app = createApp({ transport, storage: null, now: () => 0 });
    const kinds: string[] = [];
    app.onModelView((view) => kinds.push(view.kind));
    await app.actions.start();
    expect(kinds).toEqual(['Main']);
  });

  it('keeps the names the kernel sends', async () => {
    const { app } = await started();
    await openNewSketch(app);
    expect(app.store.getState().names.get(SKETCH_NAME)).toEqual({
      type: 'numbered',
      owner: null,
      kind: 'Sketch',
      number: 1,
    });
  });

  it('opens the sketch of a new sketch feature after inserting it', async () => {
    const { app, transport } = await started();
    await openNewSketch(app);
    expect(transport.requestsOf('openSketch')).toEqual([{ type: 'openSketch', feature: SKETCH_NAME }]);
    expect(app.store.getState().mode).toEqual({ kind: 'sketch', feature: SKETCH_NAME });
    expect(app.store.getState().sketch?.feature).toBe(SKETCH_NAME);
  });

  it('runs drawing actions, resolving tickets to the names the kernel created', async () => {
    const { app, transport } = await started();
    await openNewSketch(app);
    const start = app.actions.ticket();
    const end = app.actions.ticket();
    const line = app.actions.ticket();
    const actions: SketchAction[] = [
      { type: 'addPoint', ticket: start, position: [0, 0, 0] },
      { type: 'addPoint', ticket: end, position: [10, 0, 0] },
      { type: 'addEntity', ticket: line, geometry: { type: 'line', start, end }, construction: false },
      { type: 'addConstraint', constraint: { type: 'horizontalLine', line } },
    ];
    expect((await app.actions.applySketchActions(actions)).kind).toBe('ok');
    expect(sketchOps(transport)).toEqual([
      { type: 'addPoint', position: [0, 0, 0] },
      { type: 'addPoint', position: [10, 0, 0] },
      { type: 'addEntity', geometry: { type: 'line', start: 100, end: 101 }, construction: false },
      { type: 'addConstraint', constraint: { type: 'horizontalLine', line: 102 } },
    ]);
    expect(app.actions.resolvedTicket(end)).toBe(101);
  });

  it('stops a drawing at the first refused operation and tells the user', async () => {
    const { app, transport, kernel } = await started();
    await openNewSketch(app);
    kernel.failSketchOps = true;
    const point = app.actions.ticket();
    const result = await app.actions.applySketchActions([
      { type: 'addPoint', ticket: point, position: [0, 0, 0] },
      { type: 'addEntity', ticket: null, geometry: { type: 'point', point }, construction: false },
    ]);
    expect(result.kind).toBe('failed');
    expect(sketchOps(transport)).toHaveLength(1);
    expect(app.store.getState().notices.map((notice) => notice.message.kind)).toEqual(['requestFailed']);
  });

  it('previews a draft and shows the status of the previewed feature', async () => {
    const { app } = await started();
    const spec = {
      type: 'extrude' as const,
      regions: [5],
      extent: { type: 'oneSide' as const, end: { type: 'blind' as const, length: 0 } },
      flip: false,
      operation: { type: 'newBody' as const },
    };
    app.actions.beginFeature(spec, null, true);
    await settle();
    const { mode } = app.store.getState();
    expect(mode.kind === 'editFeature' && mode.draft.preview).toMatchObject({
      status: 'shown',
      feature: { status: { type: 'failed' } },
    });
    expect(app.store.getState().views.Preview.faces.size).toBe(0);
  });

  it('sends only the newest of several waiting previews', async () => {
    const { app, transport } = await started();
    transport.setScript((request) => {
      const kernel = new FakeKernel();
      return request.body.type === 'preview' && transport.requestsOf('preview').length === 1
        ? { kind: 'hold', answer: kernel.answer(request) }
        : kernel.answer(request);
    });
    app.actions.beginFeature(extrusion(1), null, true);
    await settle();
    app.actions.updateDraft(extrusion(2), true);
    app.actions.updateDraft(extrusion(3), true);
    transport.release();
    await settle();
    const lengths = transport
      .requestsOf('preview')
      .map((body) => (body.edit.type === 'insert' && body.edit.spec.type === 'extrude' ? body.edit.spec.extent : null));
    expect(lengths).toEqual([
      { type: 'oneSide', end: { type: 'blind', length: 1 } },
      { type: 'oneSide', end: { type: 'blind', length: 3 } },
    ]);
    expect(
      app.store.getState().requestLog.some((entry) => entry.tag === PREVIEW_TAG && entry.status === 'superseded'),
    ).toBe(true);
  });

  it('ends the preview when the page is cancelled', async () => {
    const { app, transport } = await started();
    const spec = {
      type: 'fillet' as const,
      sets: [{ targets: [3], radius: 1 }],
      propagate: true,
    };
    app.actions.beginFeature(spec, null, true);
    await settle();
    await app.actions.cancelFeature();
    expect(transport.requestsOf('endPreview')).toHaveLength(1);
    expect(app.store.getState().mode.kind).toBe('model');
  });

  it('keeps the page open when the kernel refuses the edit', async () => {
    const { app } = await started();
    app.actions.beginFeature({ type: 'fillet', sets: [], propagate: true }, 4, false);
    expect(await app.actions.commitFeature()).toBe(false);
    expect(app.store.getState().mode.kind).toBe('editFeature');
    expect(app.store.getState().notices).toHaveLength(1);
  });

  it('closes the sketch and takes the part', async () => {
    const { app } = await started();
    await openNewSketch(app);
    await app.actions.finishSketch();
    expect(app.store.getState().mode.kind).toBe('model');
    expect(app.store.getState().sketch).toBeNull();
    expect(app.store.getState().part?.features).toHaveLength(1);
  });

  it('drops the session state when the kernel dies and takes the restored part', async () => {
    const kernel = new FakeKernel();
    const { app, transport } = await started(kernel);
    await openNewSketch(app);
    transport.setScript((request) =>
      request.body.type === 'editSketch' ? { kind: 'transport', failure: 'sessionLost' } : kernel.answer(request),
    );
    await app.actions.sketchOp({ type: 'addPoint', position: [0, 0, 0] });
    await settle();
    const state = app.store.getState();
    expect(state.mode.kind).toBe('model');
    expect(state.sketch).toBeNull();
    expect(state.names.size).toBe(0);
    expect(state.part?.features).toHaveLength(1);
    expect(state.notices.map((notice) => notice.message)).toContainEqual({ kind: 'sessionLost', cause: 'crashed' });
    expect(transport.requestsOf('openPart')).toEqual([{ type: 'openPart', content: 'part with 1' }]);
  });
});
