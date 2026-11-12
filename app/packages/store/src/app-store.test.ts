import { type ScriptedAnswer, ScriptedTransport, settle } from '@purrametric/kernel-client/testing';
import {
  EMPTY_VIEWS,
  type FaceMesh,
  type FeatureView,
  type ModelView,
  type NameNode,
  type ParameterView,
  type PartView,
  PROTOCOL_VERSION,
  type Request,
  type SketchView,
  type SnapPointView,
} from '@purrametric/protocol';
import { afterEach, describe, expect, it, vi } from 'vitest';

import { type App, createApp, PREVIEW_TAG, REFRESH_DELAY_MS } from './app-store';
import { DRAG_MESH_ANGLE, dragQuality, fineQuality, MESH_ANGLE } from './mesh-quality';
import { activeView } from './selectors';
import { named, resolveRef, SketchBatch } from './sketch-batch';
import type { Held } from './held';
import { REGION_NAMES } from './held.fixture';

const FRAME = { origin: [0, 0, 0], x: [1, 0, 0], y: [0, 1, 0], z: [0, 0, 1] } satisfies SketchView['frame'];
const SKETCH_NAME = 10;
/** Where the length of a previewed extrusion lies: up from the origin. */
const PARAMETER: ParameterView = {
  parameter: { type: 'extent' },
  geometry: { type: 'linear', frame: { origin: [0, 0, 0], x: [0, 0, 1], y: [1, 0, 0], z: [0, 1, 0] }, rate: 1 },
};

/** A view change that resets the view to nothing of the kind. */
function emptyView(kind: ModelView['kind']): ModelView {
  return { kind, reset: true, bodies: [], faces: [], removedFaces: [], sketches: [], planes: [], threads: [] };
}

/** A face mesh with one edge and no points, as the kernel sends it; the store looks only at its names. */
function wireMesh(face: number, edge: number): FaceMesh {
  const f32 = { $buffer: 'f32', offset: 0, len: 0 } as const;
  const u32 = { $buffer: 'u32', offset: 0, len: 0 } as const;
  return {
    face,
    body: 1,
    planar: true,
    positions: f32,
    normals: f32,
    sideNormals: f32,
    triangles: u32,
    edges: [{ edge, curve: 'line', indices: u32, tangents: f32, curvatures: f32 }],
    vertices: [],
  };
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
  /** Whether questions about the points to snap to are refused. */
  failSnapPoints = false;
  /** The points to snap to. */
  readonly snapPoints: SnapPointView[] = [
    { position: [1, 2, 0], seen: [1, 2, 0], kind: { type: 'tangent', curve: 3 } },
  ];
  /** Whether `openPart` opens the content; if not, the kernel refuses it as no part file. */
  opensParts = true;
  /** The meshes every view sends: those of a new part, a refresh and a preview. */
  meshes: FaceMesh[] = [];
  /** Whether an object is inspected; if not, the kernel refuses it as an object of no kind it inspects. */
  inspects = false;
  /** Whether bodies are measured; if not, the kernel refuses a measurement as one that does not converge. */
  measures = true;

  /** A view of the kind that resets it to the meshes of the double. */
  view(kind: ModelView['kind']): ModelView {
    return { ...emptyView(kind), faces: this.meshes };
  }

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
        return { kind: 'ok', body: { type: 'part', part: this.part(), views: [this.view('Main')] } };
      case 'openPart':
        if (!this.opensParts) {
          return { kind: 'failed', error: { type: 'badRequest', detail: 'not a part file' } };
        }
        return { kind: 'ok', body: { type: 'part', part: this.part(), views: [emptyView('Main')] } };
      case 'savePart':
        return { kind: 'ok', body: { type: 'partFile', content: `part with ${this.features.length}` } };
      case 'resync':
        return { kind: 'ok', body: { type: 'resynced', names: body.names } };
      case 'captureBug':
        return {
          kind: 'ok',
          body: {
            type: 'bugCapture',
            part: `part with ${this.features.length}`,
            attempted: body.edit === null ? null : `tried ${body.edit.type}`,
            refused: null,
            names: [],
            objects: body.objects.map((id) => ({ name: { id, text: `object ${id}` }, fields: [] })),
          },
        };
      case 'edit': {
        if (body.edit.type !== 'insert') {
          return { kind: 'failed', error: { type: 'unsupported', code: 'Edit' } };
        }
        const names: NameNode[] = [
          { id: SKETCH_NAME, body: { type: 'numbered', owner: null, kind: 'Sketch', number: 1 } },
        ];
        // As the kernel, at the rollback marker, which is at the end here.
        this.features = [
          ...this.features,
          {
            name: SKETCH_NAME,
            spec: body.edit.spec,
            suppressed: false,
            hidden: false,
            consumedBy: null,
            status: { type: 'ok' },
            warnings: [],
          },
        ];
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
        const features = [
          ...this.features,
          { name: 1, spec: body.edit.spec, suppressed: false, hidden: false, consumedBy: null, status, warnings: [] },
        ];
        return {
          kind: 'ok',
          body: {
            type: 'previewed',
            changedObjects: this.meshes.map((mesh) => mesh.face),
            part: { ...this.part(), features, rollback: features.length },
            views: [this.view('Preview')],
            parameters: [PARAMETER],
            connectors: null,
          },
        };
      }
      case 'featureInput':
        return { kind: 'ok', body: { type: 'views', views: [this.view('Base')] } };
      case 'endPreview':
        return { kind: 'ok', body: { type: 'part', part: this.part(), views: [] } };
      case 'refresh':
        return { kind: 'ok', body: { type: 'views', views: [this.view('Main')] } };
      case 'openSketch':
        this.sketch = {
          feature: body.feature,
          frame: FRAME,
          points: [{ name: 50, position: [0, 0, 0], defined: true, derivation: null }],
          origin: 50,
          entities: [],
          constraints: [],
          regions: [],
          created: [],
          previewed: false,
          revision: 0,
          derivations: [],
          canUndo: false,
          canRedo: false,
        };
        return { kind: 'ok', body: { type: 'sketch', sketch: this.sketch, views: [emptyView('Base')] } };
      case 'editSketch': {
        if (!this.sketch || this.failSketchOps) {
          return { kind: 'failed', error: { type: 'wrongState', code: 'SketchOpen' } };
        }
        const created = body.ops.map(() => [this.nextName++]);
        this.sketch = { ...this.sketch, created };
        return { kind: 'ok', body: { type: 'sketch', sketch: this.sketch, views: [] } };
      }
      case 'previewSketch': {
        if (!this.sketch || this.failSketchOps) {
          return { kind: 'failed', error: { type: 'badRequest', detail: 'no preview' } };
        }
        // The previewed sketch has the points the batch adds, which the sketch itself does not get.
        const points: SketchView['points'] = body.ops.map(() => ({
          name: this.nextName++,
          position: [1, 2, 0],
          defined: true,
          derivation: null,
        }));
        return {
          kind: 'ok',
          body: { type: 'sketch', sketch: { ...this.sketch, points: [...this.sketch.points, ...points] }, views: [] },
        };
      }
      case 'endSketchPreview':
        return this.sketch
          ? { kind: 'ok', body: { type: 'sketch', sketch: this.sketch, views: [] } }
          : { kind: 'failed', error: { type: 'wrongState', code: 'SketchOpen' } };
      case 'dragSketch':
      case 'dragSketchEntity':
        return this.sketch && !this.failSketchOps
          ? { kind: 'ok', body: { type: 'sketch', sketch: this.sketch, views: [] } }
          : {
              kind: 'failed',
              error: {
                type: 'sketch',
                error: { code: 'Sketch.NotConverged', objects: [], numbers: [], position: null },
              },
            };
      case 'endDrag':
        return this.sketch
          ? { kind: 'ok', body: { type: 'sketch', sketch: this.sketch, views: [] } }
          : { kind: 'failed', error: { type: 'wrongState', code: 'SketchOpen' } };
      case 'finishSketch':
      case 'cancelSketch':
        this.sketch = null;
        return { kind: 'ok', body: { type: 'sketchClosed', part: this.part(), views: [] } };
      case 'undo':
      case 'redo':
      case 'undoSketch':
      case 'redoSketch':
        return { kind: 'failed', error: { type: 'wrongState', code: 'History' } };
      case 'inspect':
        if (!this.inspects) {
          return { kind: 'failed', error: { type: 'unsupported', code: 'Inspect.Kind' } };
        }
        return {
          kind: 'ok',
          body: {
            type: 'inspection',
            inspection: {
              object: { kind: 'Edge', index: body.object },
              fields: [],
              drawing: { description: '', shapes: [], names: [] },
            },
          },
        };
      case 'massProperties':
        if (!this.measures) {
          return {
            kind: 'failed',
            error: {
              type: 'refused',
              error: { code: 'Measure.MassProperties', objects: [9], numbers: [], position: null },
            },
          };
        }
        return {
          kind: 'ok',
          body: {
            type: 'massProperties',
            properties: { bodies: [...body.bodies], density: body.density, area: 600, solids: null },
          },
        };
      case 'dimensionCandidates':
        return { kind: 'ok', body: { type: 'dimensionCandidates', candidates: [] } };
      case 'snapPoints':
        return this.failSnapPoints
          ? { kind: 'failed', error: { type: 'badRequest', detail: 'no snap points' } }
          : { kind: 'ok', body: { type: 'snapPoints', points: this.snapPoints } };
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
    specNames: REGION_NAMES,
  });
  await app.actions.start();
  return { app, transport, kernel };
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
  it('opens the sketch the kernel inserted, wherever the rollback marker was when the page opened', async () => {
    const { app, kernel, transport } = await started();
    app.actions.beginFeature({ type: 'sketch', placement: { type: 'base', plane: 'Top' }, flip: false }, null, false);
    // A feature the store has not heard of yet comes before the marker, so the new sketch is inserted behind it.
    kernel.features = [
      {
        name: 3,
        spec: extrusion(1),
        suppressed: false,
        hidden: false,
        consumedBy: null,
        status: { type: 'ok' },
        warnings: [],
      },
    ];
    expect(await app.actions.commitFeature()).toBe(true);
    expect(transport.requestsOf('openSketch')).toEqual([{ type: 'openSketch', feature: SKETCH_NAME, quality: null }]);
  });

  it('starts with a new part when nothing was autosaved', async () => {
    const { app, transport } = await started();
    expect(app.store.getState().connection.status).toBe('ready');
    expect(app.store.getState().part?.features).toEqual([]);
    expect(transport.requestsOf('newPart')).toHaveLength(1);
  });

  it('starts with the autosaved part', async () => {
    const { app, transport } = await started(new FakeKernel(), 'kept');
    expect(transport.requestsOf('openPart')).toEqual([{ type: 'openPart', content: 'kept', quality: null }]);
    expect(app.store.getState().unopened).toBeNull();
    expect(app.store.getState().notices).toEqual([]);
  });

  it('starts with a new part, tells the user and keeps the autosave when it does not open', async () => {
    const kernel = new FakeKernel();
    kernel.opensParts = false;
    const { app, transport } = await started(kernel, 'broken');
    const state = app.store.getState();
    expect(state.connection.status).toBe('ready');
    expect(state.part?.features).toEqual([]);
    expect(state.unopened).toBe('broken');
    expect(state.notices.map((notice) => notice.message)).toEqual([{ kind: 'autosaveUnopened' }]);
    expect(transport.requestsOf('newPart')).toHaveLength(1);
    expect(transport.requestsOf('savePart')).toEqual([]);
  });

  it('tells the user about the features that fail in the part it starts with', async () => {
    const kernel = new FakeKernel();
    const error = { code: 'Parameter.LengthNotPositive', objects: [], numbers: [0], position: null };
    kernel.features = [
      {
        name: 1,
        spec: extrusion(0),
        suppressed: false,
        hidden: false,
        consumedBy: null,
        status: { type: 'failed', error },
        warnings: [],
      },
    ];
    const { app } = await started(kernel, 'kept');
    expect(app.store.getState().notices.map((notice) => notice.message)).toEqual([{ kind: 'featureFailed', error }]);
  });

  it('inspects only a face, an edge or a vertex of the main view, and ends the inspection otherwise', async () => {
    const { app, transport } = await started();
    await app.actions.inspect(5);
    await app.actions.inspect(null);
    expect(transport.requestsOf('inspect')).toEqual([]);
    expect(app.store.getState().inspection).toBeNull();
  });

  it('measures the mass properties of bodies and keeps the answer with what was asked', async () => {
    const { app, transport } = await started();
    const query = { bodies: [9], density: 0.001 };
    const measured = app.actions.measureMass(query);
    expect(app.store.getState().massProperties).toEqual({ query, pending: true, value: null, error: null });
    await measured;
    expect(transport.requestsOf('massProperties')).toEqual([{ type: 'massProperties', bodies: [9], density: 0.001 }]);
    expect(app.store.getState().massProperties).toEqual({
      query,
      pending: false,
      value: { bodies: [9], density: 0.001, area: 600, solids: null },
      error: null,
    });
    // None ends the measurement without a request.
    await app.actions.measureMass(null);
    expect(app.store.getState().massProperties).toBeNull();
    expect(transport.requestsOf('massProperties')).toHaveLength(1);
  });

  it('keeps the refusal of a measurement for whoever shows it, without a notice', async () => {
    const kernel = new FakeKernel();
    kernel.measures = false;
    const { app } = await started(kernel);
    const query = { bodies: [], density: 0.001 };
    await app.actions.measureMass(query);
    const measurement = app.store.getState().massProperties;
    expect(measurement?.pending).toBe(false);
    expect(measurement?.value).toBeNull();
    expect(measurement?.error).toEqual({
      type: 'refused',
      error: { code: 'Measure.MassProperties', objects: [9], numbers: [], position: null },
    });
    expect(app.store.getState().notices).toEqual([]);
  });

  it('lets the answer to an earlier measurement not replace a later one', async () => {
    const { app } = await started();
    const first = app.actions.measureMass({ bodies: [1], density: 1 });
    const second = app.actions.measureMass({ bodies: [2], density: 2 });
    await Promise.all([first, second]);
    expect(app.store.getState().massProperties?.query).toEqual({ bodies: [2], density: 2 });
    expect(app.store.getState().massProperties?.value?.bodies).toEqual([2]);
  });

  it('integrates only the newest queued measurement and ignores the running answer after closing', async () => {
    const { app, transport, kernel } = await started();
    transport.setScript((request) =>
      request.body.type === 'massProperties'
        ? { kind: 'hold', answer: kernel.answer(request) }
        : kernel.answer(request),
    );
    const first = app.actions.measureMass({ bodies: [1], density: 1 });
    await settle();
    const second = app.actions.measureMass({ bodies: [2], density: 2 });
    const third = app.actions.measureMass({ bodies: [3], density: 3 });
    await second;
    await app.actions.measureMass(null);
    transport.release();
    await Promise.all([first, third]);
    expect(transport.requestsOf('massProperties')).toEqual([{ type: 'massProperties', bodies: [1], density: 1 }]);
    expect(app.store.getState().massProperties).toBeNull();
  });

  it('composes the views of every reply', async () => {
    const transport = new ScriptedTransport(new FakeKernel().answer);
    const app = createApp({ transport, storage: null, now: () => 0, specNames: REGION_NAMES });
    await app.actions.start();
    const { views } = app.store.getState();
    expect(views.Main).not.toBe(EMPTY_VIEWS.Main);
    expect(views.Preview).toBe(EMPTY_VIEWS.Preview);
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
    expect(transport.requestsOf('openSketch')).toEqual([{ type: 'openSketch', feature: SKETCH_NAME, quality: null }]);
    expect(app.store.getState().mode).toEqual({ kind: 'sketch', feature: SKETCH_NAME });
    expect(app.store.getState().sketch?.feature).toBe(SKETCH_NAME);
  });

  it('sends a drawing as one batch and keeps the created names', async () => {
    const { app, transport } = await started();
    await openNewSketch(app);
    const batch = new SketchBatch();
    const start = batch.add({ type: 'addPoint', position: [0, 0, 0] });
    const end = batch.add({ type: 'addPoint', position: [10, 0, 0] });
    const line = batch.add({ type: 'addEntity', geometry: { type: 'line', start, end }, construction: false });
    batch.add({ type: 'addConstraint', constraint: { type: 'horizontalLine', line } });
    const result = await app.actions.editSketch(batch.ops);
    expect(transport.requestsOf('editSketch')).toEqual([{ type: 'editSketch', ops: batch.ops }]);
    expect(result.kind === 'ok' && resolveRef(end, result.sketch.created)).toEqual(named(101));
    expect(line).toEqual({ type: 'created', op: 2, index: 0 });
  });

  it('tells the user when the kernel refuses a batch', async () => {
    const { app, kernel } = await started();
    await openNewSketch(app);
    kernel.failSketchOps = true;
    const result = await app.actions.editSketch([{ type: 'addPoint', position: [0, 0, 0] }]);
    expect(result.kind).toBe('refused');
    expect(app.store.getState().notices.map((notice) => notice.message.kind)).toEqual(['requestFailed']);
  });

  it('tells the same refusal once while it is told, and none of a step of a drag', async () => {
    const { app, kernel } = await started();
    await openNewSketch(app);
    kernel.failSketchOps = true;
    await app.actions.editSketch([{ type: 'addPoint', position: [0, 0, 0] }]);
    await app.actions.editSketch([{ type: 'addPoint', position: [1, 0, 0] }]);
    await app.actions.dragPoint(50, [3, 3, 0]);
    expect(app.store.getState().notices).toHaveLength(1);
  });

  it('drags without history and ends the drag as one step', async () => {
    const { app, transport } = await started();
    await openNewSketch(app);
    await app.actions.dragPoint(100, [1, 2, 0]);
    await app.actions.endDrag();
    expect(transport.requestsOf('dragSketch')).toEqual([{ type: 'dragSketch', point: 100, target: [1, 2, 0] }]);
    expect(transport.requestsOf('endDrag')).toHaveLength(1);
  });

  it('shows the base view while a sketch is open', async () => {
    const { app } = await started();
    await openNewSketch(app);
    expect(activeView(app.store.getState().mode)).toBe('Base');
    expect(app.store.getState().views.Base).not.toBe(EMPTY_VIEWS.Base);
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
      parameters: [PARAMETER],
    });
    expect(app.store.getState().views.Preview.faces.size).toBe(0);
  });

  it('defaults to Ghost, switches Ghost and Full locally and starts each edit with Ghost', async () => {
    const { app, transport } = await started();
    app.actions.beginFeature(extrusion(1), null, true);
    await settle();
    expect(app.store.getState().mode).toMatchObject({ kind: 'editFeature', draft: { previewMode: 'ghost' } });
    expect(activeView(app.store.getState().mode)).toBe('Main');
    app.actions.setPreviewMode('full');
    expect(activeView(app.store.getState().mode)).toBe('Preview');
    app.actions.setPreviewMode('ghost');
    expect(activeView(app.store.getState().mode)).toBe('Main');
    expect(transport.requestsOf('preview')).toHaveLength(1);
    app.actions.setPreviewMode('none');
    await app.actions.cancelFeature();
    app.actions.beginFeature(extrusion(2), null, true);
    await settle();
    expect(app.store.getState().mode).toMatchObject({ kind: 'editFeature', draft: { previewMode: 'ghost' } });
  });

  it('sends no preview or end request in None, including draft changes and drag completion', async () => {
    const { app, transport } = await started();
    const count = transport.requests.length;
    app.actions.beginFeature(extrusion(1), null, true, [], 'none');
    app.actions.updateDraft(extrusion(2), true);
    app.actions.setDragging(true);
    app.actions.updateDraft(extrusion(3), true);
    app.actions.setDragging(false);
    await settle();
    expect(transport.requests).toHaveLength(count);
    expect(app.store.getState().mode).toMatchObject({ draft: { previewMode: 'none', preview: { status: 'none' } } });
    app.actions.setPreviewMode('full');
    await settle();
    expect(transport.requestsOf('preview')).toHaveLength(1);
    expect(transport.requestsOf('preview')[0]?.edit).toMatchObject({ spec: extrusion(3) });
    expect(activeView(app.store.getState().mode)).toBe('Preview');
  });

  it('drops queued previews in None and ignores a late running reply without replacing the model', async () => {
    const { app, transport, kernel } = await started();
    transport.setScript((request) =>
      request.body.type === 'preview' ? { kind: 'hold', answer: kernel.answer(request) } : kernel.answer(request),
    );
    app.actions.beginFeature(extrusion(1), null, true);
    app.actions.updateDraft(extrusion(2), true);
    app.actions.setPreviewMode('none');
    await settle();
    expect(transport.requestsOf('preview')).toHaveLength(1);
    expect(transport.requestsOf('endPreview')).toHaveLength(0);
    transport.release();
    await settle();
    expect(transport.requestsOf('preview')).toHaveLength(1);
    expect(app.store.getState().mode).toMatchObject({ draft: { previewMode: 'none', preview: { status: 'none' } } });
    expect(activeView(app.store.getState().mode)).toBe('Main');
    await app.actions.cancelFeature();
    expect(transport.requestsOf('endPreview')).toHaveLength(0);
  });

  it('shows the original input in None and Ghost and reads it without constructing a preview', async () => {
    const { app, transport } = await started();
    app.actions.beginFeature(extrusion(1), 4, true, [], 'none');
    await settle();
    expect(transport.requestsOf('featureInput')).toHaveLength(1);
    expect(transport.requestsOf('preview')).toHaveLength(0);
    expect(activeView(app.store.getState().mode)).toBe('Base');
    app.actions.setPreviewMode('ghost');
    await settle();
    expect(activeView(app.store.getState().mode)).toBe('Base');
    app.actions.setPreviewMode('none');
    await settle();
    expect(transport.requestsOf('featureInput')).toHaveLength(1);
    expect(transport.requestsOf('preview')).toHaveLength(1);
  });

  it('captures the part for a bug report with the draft of the open page', async () => {
    const { app, transport } = await started();
    await expect(app.actions.captureBug([])).resolves.toEqual({
      part: 'part with 0',
      attempted: null,
      refused: null,
      names: [],
      objects: [],
    });
    app.actions.beginFeature(extrusion(3), null, false);
    await expect(app.actions.captureBug([7])).resolves.toMatchObject({
      part: 'part with 0',
      attempted: 'tried insert',
      objects: [{ name: { id: 7, text: 'object 7' } }],
    });
    expect(transport.requestsOf('captureBug').map((r) => r.edit?.type ?? null)).toEqual([null, 'insert']);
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

  it('keeps the previous preview in view while the next one is pending', async () => {
    const { app, transport } = await started();
    app.actions.beginFeature(extrusion(1), null, true);
    await settle();
    transport.setScript((request) => {
      const answer = new FakeKernel().answer(request);
      return request.body.type === 'preview' ? { kind: 'hold', answer } : answer;
    });
    app.actions.updateDraft(extrusion(2), true);
    await settle();
    const { mode } = app.store.getState();
    expect(mode.kind === 'editFeature' && mode.draft.preview).toMatchObject({
      status: 'pending',
      previous: { status: 'shown', feature: { status: { type: 'failed' } } },
    });
    expect(activeView(mode)).toBe('Main');
    transport.release();
    await settle();
    expect(activeView(app.store.getState().mode)).toBe('Main');
  });

  it('forgets the previous preview once the preview ended', async () => {
    const { app } = await started();
    app.actions.beginFeature(extrusion(1), null, true);
    await settle();
    app.actions.updateDraft(extrusion(2), false);
    await settle();
    expect(activeView(app.store.getState().mode)).toBe('Main');
    app.actions.updateDraft(extrusion(3), true);
    const { mode } = app.store.getState();
    expect(mode.kind === 'editFeature' && mode.draft.preview).toEqual({ status: 'pending', previous: null });
    expect(activeView(mode)).toBe('Main');
  });

  it('ends the preview when the page is cancelled', async () => {
    const { app, transport } = await started();
    const spec = {
      type: 'fillet' as const,
      sets: [{ targets: [3], radius: 1 }],
      propagate: true,
      overflow: 'byConvexity' as const,
    };
    app.actions.beginFeature(spec, null, true);
    await settle();
    await app.actions.cancelFeature();
    expect(transport.requestsOf('endPreview')).toHaveLength(1);
    expect(app.store.getState().mode.kind).toBe('model');
  });

  it('neither previews nor applies a draft while it awaits a field, and keeps them when not given', async () => {
    const { app, transport } = await started();
    app.actions.beginFeature(extrusion(1), null, true, ['end']);
    await settle();
    expect(transport.requestsOf('preview')).toEqual([]);
    app.actions.updateDraft(extrusion(2), true);
    await settle();
    const { mode } = app.store.getState();
    expect(mode.kind === 'editFeature' && mode.draft).toMatchObject({ awaiting: ['end'], preview: { status: 'none' } });
    expect(await app.actions.commitFeature()).toBe(false);
    expect(transport.requestsOf('edit')).toEqual([]);
    app.actions.updateDraft(extrusion(3), true, []);
    await settle();
    expect(transport.requestsOf('preview')).toHaveLength(1);
    expect(await app.actions.commitFeature()).toBe(true);
  });

  it('keeps the page open when the kernel refuses the edit', async () => {
    const { app } = await started();
    app.actions.beginFeature({ type: 'fillet', sets: [], propagate: true, overflow: 'byConvexity' }, 4, false);
    expect(await app.actions.commitFeature()).toBe(false);
    expect(app.store.getState().mode.kind).toBe('editFeature');
    expect(app.store.getState().notices).toHaveLength(1);
  });

  it('asks for the points to snap to with the start of a line, and gives none when the kernel refuses', async () => {
    const kernel = new FakeKernel();
    const { app, transport } = await started(kernel);
    await openNewSketch(app);
    await expect(app.actions.snapPoints([5, 6, 0])).resolves.toEqual(kernel.snapPoints);
    expect(transport.requestsOf('snapPoints').at(-1)).toMatchObject({ anchor: [5, 6, 0] });
    kernel.failSnapPoints = true;
    await expect(app.actions.snapPoints(null)).resolves.toBeNull();
    expect(app.store.getState().notices).toEqual([]);
  });

  it('closes the sketch and takes the part', async () => {
    const { app } = await started();
    await openNewSketch(app);
    await app.actions.finishSketch();
    expect(app.store.getState().mode.kind).toBe('model');
    expect(app.store.getState().sketch).toBeNull();
    expect(app.store.getState().part?.features).toHaveLength(1);
  });

  it('shows the preview of a batch on the sketch until it ends, and tells the refusal only to the caller', async () => {
    const kernel = new FakeKernel();
    const { app } = await started(kernel);
    await openNewSketch(app);
    const points = app.store.getState().sketch?.points.length ?? 0;
    const ops = [{ type: 'addPoint' as const, position: [1, 2, 0] as const }];
    expect((await app.actions.previewSketch(ops)).kind).toBe('ok');
    expect(app.store.getState().sketch?.points).toHaveLength(points + 1);
    expect((await app.actions.endSketchPreview()).kind).toBe('ok');
    expect(app.store.getState().sketch?.points).toHaveLength(points);
    kernel.failSketchOps = true;
    expect(await app.actions.previewSketch(ops)).toEqual({
      kind: 'refused',
      error: { type: 'badRequest', detail: 'no preview' },
    });
    expect(app.store.getState().notices).toEqual([]);
  });

  it('sends only the newest of the previews waiting', async () => {
    const { app, transport } = await started();
    await openNewSketch(app);
    const preview = (x: number) => app.actions.previewSketch([{ type: 'addPoint', position: [x, 0, 0] }]);
    const results = await Promise.all([preview(1), preview(2), preview(3)]);
    expect(results.filter((result) => result.kind === 'superseded').length).toBeGreaterThan(0);
    expect(results.at(-1)?.kind).toBe('ok');
    expect(transport.requestsOf('previewSketch').length).toBeLessThan(3);
  });

  it('drops the session state when the kernel dies, takes the restored part and opens the sketch again', async () => {
    const kernel = new FakeKernel();
    const { app, transport } = await started(kernel);
    await openNewSketch(app);
    const before = app.store.getState().mode;
    const held = app.actions.held();
    transport.setScript((request) =>
      request.body.type === 'editSketch' ? { kind: 'transport', failure: 'sessionLost' } : kernel.answer(request),
    );
    await app.actions.editSketch([{ type: 'addPoint', position: [0, 0, 0] }]);
    await settle();
    const state = app.store.getState();
    expect(state.part?.features).toHaveLength(1);
    expect(transport.requestsOf('resync')).toEqual([
      { type: 'resync', nodes: held.nodes, names: before.kind === 'sketch' ? [before.feature] : [] },
    ]);
    expect(state.mode).toEqual(before);
    expect(state.notices.map((notice) => notice.message)).toContainEqual({ kind: 'sessionLost', cause: 'crashed' });
    expect(transport.requestsOf('openPart')).toEqual([{ type: 'openPart', content: 'part with 1', quality: null }]);
  });
});

describe('restore', () => {
  /** What a page of an extrusion of region 7 with face 8 selected held in an earlier session. */
  const HELD: Held = {
    mode: {
      kind: 'editFeature',
      spec: {
        type: 'extrude',
        regions: [7],
        extent: { type: 'symmetric', length: 3 },
        flip: false,
        operation: { type: 'newBody' },
      },
      target: null,
      awaiting: [],
      preview: false,
    },
    selection: [8],
    nodes: [
      { id: 7, body: { type: 'numbered', owner: null, kind: 'Sketch', number: 1 } },
      { id: 8, body: { type: 'numbered', owner: null, kind: 'Extrude', number: 1 } },
    ],
  };

  it('opens the page again with the names numbered by this session and selects again', async () => {
    const kernel = new FakeKernel();
    const { app, transport } = await started(kernel);
    transport.setScript((request) =>
      request.body.type === 'resync'
        ? { kind: 'ok', body: { type: 'resynced', names: request.body.names.map((id) => id + 1000) } }
        : kernel.answer(request),
    );
    await app.actions.restore(HELD);
    expect(transport.requestsOf('resync')).toEqual([{ type: 'resync', nodes: HELD.nodes, names: [7, 8] }]);
    const { mode, selection } = app.store.getState();
    expect(mode.kind === 'editFeature' && mode.draft.spec).toMatchObject({ regions: [1007] });
    expect(selection).toEqual([1008]);
  });

  it('stays in the model when the kernel refuses the names', async () => {
    const kernel = new FakeKernel();
    const { app, transport } = await started(kernel);
    transport.setScript((request) =>
      request.body.type === 'resync'
        ? { kind: 'failed', error: { type: 'badRequest', detail: 'no names' } }
        : kernel.answer(request),
    );
    await app.actions.restore(HELD);
    expect(app.store.getState().mode.kind).toBe('model');
    expect(app.store.getState().selection).toEqual([]);
  });

  it('asks nothing when nothing is held by name', async () => {
    const { app, transport } = await started();
    await app.actions.restore({ mode: { kind: 'model' }, selection: [], nodes: [] });
    expect(transport.requestsOf('resync')).toEqual([]);
    expect(app.store.getState().mode.kind).toBe('model');
  });
});

/** A started store whose timers of refreshes the test runs. */
async function startedWithTimers(kernel = new FakeKernel()) {
  const running = await started(kernel);
  vi.useFakeTimers({ toFake: ['setTimeout', 'clearTimeout'] });
  return running;
}

/** Lets the size of a pixel rest until the refresh is due, and the requests it sends run. */
async function rest(): Promise<void> {
  await vi.advanceTimersByTimeAsync(REFRESH_DELAY_MS);
}

describe('the quality of the meshes', () => {
  afterEach(() => {
    vi.useRealTimers();
  });

  it('asks for the kernel default until the size of a pixel is known', async () => {
    const { app, transport } = await started();
    await app.actions.undo();
    await app.actions.newPart();
    expect(transport.requestsOf('undo')).toEqual([{ type: 'undo', quality: null }]);
    expect(transport.requestsOf('newPart').map((body) => body.quality)).toEqual([null, null]);
    expect(transport.requestsOf('refresh')).toEqual([]);
  });

  it('asks for the views at half a pixel on the ladder once the size of a pixel rests', async () => {
    const { app, transport } = await startedWithTimers();
    app.actions.setPixelSize(0.3);
    await vi.advanceTimersByTimeAsync(REFRESH_DELAY_MS - 1);
    // A zoom goes on: the delay starts over.
    app.actions.setPixelSize(0.31);
    await vi.advanceTimersByTimeAsync(REFRESH_DELAY_MS - 1);
    expect(transport.requestsOf('refresh')).toEqual([]);
    await vi.advanceTimersByTimeAsync(1);
    // Half of 0.31 mm is 0.155 mm, on the ladder 2⁻³ mm.
    const fine = fineQuality(0.31);
    expect(fine).toEqual({ chord: 0.125, angle: MESH_ANGLE });
    expect(transport.requestsOf('refresh')).toEqual([{ type: 'refresh', quality: fine }]);
    await app.actions.undo();
    expect(transport.requestsOf('undo')).toEqual([{ type: 'undo', quality: fine }]);
  });

  it('asks again only for a finer step, and keeps asking for the meshes shown after a zoom out', async () => {
    const { app, transport } = await startedWithTimers();
    app.actions.setPixelSize(0.3);
    await rest();
    // A zoom by less than the factor of the ladder keeps the step.
    app.actions.setPixelSize(0.26);
    await rest();
    // A zoom out: the meshes shown are fine enough.
    app.actions.setPixelSize(2);
    await rest();
    await app.actions.redo();
    // A zoom in across a step.
    app.actions.setPixelSize(0.1);
    await rest();
    expect(transport.requestsOf('refresh').map((body) => body.quality)).toEqual([fineQuality(0.3), fineQuality(0.1)]);
    expect(transport.requestsOf('redo')).toEqual([{ type: 'redo', quality: fineQuality(0.3) }]);
  });

  it('opens a new part at the quality of the view, also after a zoom out', async () => {
    const { app, transport } = await startedWithTimers();
    app.actions.setPixelSize(0.1);
    await rest();
    app.actions.setPixelSize(2);
    await app.actions.newPart();
    await app.actions.undo();
    expect(transport.requestsOf('newPart').at(-1)).toEqual({ type: 'newPart', quality: fineQuality(2) });
    expect(transport.requestsOf('undo')).toEqual([{ type: 'undo', quality: fineQuality(2) }]);
  });

  it('previews coarse while a value is dragged, and once more at the quality of the views after it', async () => {
    const { app, transport } = await startedWithTimers();
    app.actions.setPixelSize(0.25);
    await rest();
    app.actions.beginFeature(extrusion(1), null, true);
    await vi.advanceTimersByTimeAsync(0);
    app.actions.setDragging(true);
    app.actions.updateDraft(extrusion(2), true);
    await vi.advanceTimersByTimeAsync(0);
    app.actions.updateDraft(extrusion(3), true);
    await vi.advanceTimersByTimeAsync(0);
    app.actions.setDragging(false);
    await vi.advanceTimersByTimeAsync(0);
    const fine = fineQuality(0.25);
    const coarse = dragQuality(0.25);
    expect(coarse).toEqual({ chord: 1, angle: DRAG_MESH_ANGLE });
    const previews = transport.requestsOf('preview');
    expect(previews.map((body) => body.quality)).toEqual([fine, coarse, coarse, fine]);
    const last = previews.at(-1);
    expect(last?.edit.type === 'insert' ? last.edit.spec : null).toEqual(extrusion(3));
    const { mode } = app.store.getState();
    expect(mode.kind === 'editFeature' ? mode.draft.preview.status : null).toBe('shown');
  });

  it('previews nothing more after a drag that changed no value', async () => {
    const { app, transport } = await startedWithTimers();
    app.actions.setPixelSize(0.25);
    await rest();
    app.actions.beginFeature(extrusion(1), null, true);
    await vi.advanceTimersByTimeAsync(0);
    app.actions.setDragging(true);
    app.actions.setDragging(false);
    await vi.advanceTimersByTimeAsync(0);
    expect(transport.requestsOf('preview').map((body) => body.quality)).toEqual([fineQuality(0.25)]);
  });

  it('inspects again when the main view sends the mesh of the object anew, but not for a preview or other meshes', async () => {
    const kernel = new FakeKernel();
    const [face, edge] = [7, 8];
    kernel.meshes = [wireMesh(face, edge)];
    kernel.inspects = true;
    const { app, transport } = await startedWithTimers(kernel);
    await app.actions.inspect(edge);
    expect(app.store.getState().inspection?.object).toBe(edge);
    // A finer quality: the main view sends the meshes at the edge anew.
    app.actions.setPixelSize(0.3);
    await rest();
    expect(transport.requestsOf('refresh')).toHaveLength(1);
    expect(transport.requestsOf('inspect')).toEqual([
      { type: 'inspect', object: edge },
      { type: 'inspect', object: edge },
    ]);
    // A preview sends the same meshes, in its own view.
    app.actions.beginFeature(extrusion(1), null, true);
    await vi.advanceTimersByTimeAsync(0);
    expect(transport.requestsOf('preview')).toHaveLength(1);
    // A refresh of the main view that sends only other meshes.
    kernel.meshes = [wireMesh(9, 10)];
    app.actions.setPixelSize(0.1);
    await rest();
    expect(transport.requestsOf('refresh')).toHaveLength(2);
    expect(transport.requestsOf('inspect')).toHaveLength(2);
  });

  it('asks for the preview shown again with the views at a finer quality, but not while a value is dragged', async () => {
    const { app, transport } = await startedWithTimers();
    app.actions.beginFeature(extrusion(1), null, true);
    await vi.advanceTimersByTimeAsync(0);
    app.actions.setPixelSize(0.25);
    await rest();
    app.actions.setDragging(true);
    app.actions.setPixelSize(0.1);
    await rest();
    expect(transport.requestsOf('refresh').map((body) => body.quality)).toEqual([fineQuality(0.25), fineQuality(0.1)]);
    expect(transport.requestsOf('preview').map((body) => body.quality)).toEqual([null, fineQuality(0.25)]);
  });
});
