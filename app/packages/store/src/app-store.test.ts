import type { AutosaveStorage, ExchangeTimes, KeptPart } from '@purrametric/kernel-client';
import { type ScriptedAnswer, ScriptedTransport, settle } from '@purrametric/kernel-client/testing';
import {
  EMPTY_VIEWS,
  type CopyLossView,
  type CurveImageView,
  type FaceMesh,
  type FeatureView,
  type ModelView,
  type NameId,
  type NameNode,
  type ParameterView,
  type PartView,
  type PlaneDefinition,
  PROTOCOL_VERSION,
  type Request,
  type RequestBody,
  type SketchDisplay,
  type SketchEntityView,
  type SketchView,
  type SnapPointView,
  type SurroundingObjectView,
  type TranslationStopView,
  type TranslationView,
} from '@purrametric/protocol';
import { afterEach, describe, expect, it, vi } from 'vitest';

import { type App, createApp, PREVIEW_TAG, REFRESH_DELAY_MS } from './app-store';
import type { SpecNumbers } from './drivers';
import { documentLabel, type PartDocument, UNNAMED } from './document';
import { type Font, type FontLibrary, memoryFonts } from './fonts';
import { memoryLibrary, type PartLibrary } from './part-library';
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
/** The region of the closed sketch of the double that its profile as a whole has: a plate with a hole. */
const PLATE = 70;

/** The region in the hole of the plate, which the profile of the sketch as a whole leaves out. */
const DISC = 71;

function emptyView(kind: ModelView['kind']): ModelView {
  return {
    kind,
    reset: true,
    bodies: [],
    faces: [],
    removedFaces: [],
    sketches: [],
    planes: [],
    points: [],
    curves: [],
    edgePieces: [],
    threads: [],
    looks: [],
    faceLooks: [],
    bounds: null,
  };
}

/** A face mesh with one edge and no points, as the kernel sends it; the store looks only at its names. */
function wireMesh(face: number, edge: number): FaceMesh {
  const f32 = { $buffer: 'f32', offset: 0, len: 0 } as const;
  const u32 = { $buffer: 'u32', offset: 0, len: 0 } as const;
  return {
    face,
    body: 1,
    planar: true,
    feature: null,
    positions: f32,
    normals: f32,
    sideNormals: f32,
    triangles: u32,
    edges: [{ edge, curve: 'line', indices: u32, tangents: f32, curvatures: f32, middle: [0, 0, 0] }],
    vertices: [],
  };
}

/** The node of a name the open sketch gives to an object of a kind. */
function ofSketch(id: number, kind: 'Constraint' | 'Line'): NameNode {
  return { id, body: { type: 'numbered', owner: SKETCH_NAME, kind, number: id } };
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
  /** What the kernel answers for the Faces a Surface Sketch can take next. */
  smoothNeighbours: { adjacent: NameId[]; reachable: NameId[] } = { adjacent: [], reachable: [] };
  /** What a copy of a sketch would not keep, as `sketchCopyLosses` answers. */
  copyLosses: CopyLossView[] = [];
  /** The planes the kernel makes of any picked objects. */
  planeWays: PlaneDefinition[] = [];
  /** The points to snap to. */
  /** The names the open sketch knows the objects of every component by. */
  readonly surroundings: SurroundingObjectView[] = [];
  /** What the curves outside the sketch become in it: the first edge seen from its side. */
  readonly curveImages: CurveImageView[] = [{ curve: 10, image: { type: 'line', direction: [0, 1, 0] } }];
  readonly snapPoints: SnapPointView[] = [
    { position: [1, 2, 0], seen: [1, 2, 0], kind: { type: 'tangent', curve: 3 }, turn: 0 },
  ];
  /** Whether `openPart` opens the content; if not, the kernel refuses it as no part file. */
  opensParts = true;
  /** What `openPart` reports of the translation of its content; none as for a file of the kernel. */
  translated: TranslationView | null = null;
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

  /**
   * The display of a closed sketch: a plate (`PLATE`) whose hole holds a disc (`DISC`), which the profile of the sketch
   * as a whole leaves out.
   */
  closedSketch(feature: number): SketchDisplay {
    const f32 = { $buffer: 'f32', offset: 0, len: 0 } as const;
    const u32 = { $buffer: 'u32', offset: 0, len: 0 } as const;
    return {
      feature,
      regionGaps: [],
      pieces: [],
      frame: FRAME,
      curves: [],
      points: [],
      regions: [
        { name: PLATE, positions: f32, triangles: u32, inSketchProfile: true, startsReversed: false, laid: null },
        { name: DISC, positions: f32, triangles: u32, inSketchProfile: false, startsReversed: false, laid: null },
      ],
    };
  }

  part(): PartView {
    return {
      features: this.features,
      rollback: this.features.length,
      canUndo: true,
      canRedo: false,
      variables: [],
      appearance: { part: null, features: [], faces: [] },
    };
  }

  answer = (request: Request): ScriptedAnswer => {
    const body = request.body;
    switch (body.type) {
      case 'hello':
        return { kind: 'ok', body: { type: 'hello', version: PROTOCOL_VERSION, build: 'fake', basePlanes: [] } };
      case 'newPart':
        this.features = [];
        return {
          kind: 'ok',
          body: { type: 'part', part: this.part(), views: [this.view('Main')], around: null, translated: null },
        };
      case 'openPart':
        if (!this.opensParts) {
          return { kind: 'failed', error: { type: 'badRequest', detail: 'not a part file' } };
        }
        return {
          kind: 'ok',
          body: {
            type: 'part',
            part: this.part(),
            views: [emptyView('Main')],
            around: null,
            translated: this.translated,
          },
        };
      case 'savePart':
        return { kind: 'ok', body: { type: 'partFile', content: `part with ${this.features.length}` } };
      case 'exportStep':
        if (body.bodies.length === 0) {
          const error = { code: 'Export.NoSolid', objects: [], numbers: [], position: null };
          return { kind: 'failed', error: { type: 'refused', error } };
        }
        return {
          kind: 'ok',
          body: {
            type: 'stepFile',
            content: `${body.fileName} ${body.timeStamp} ${body.product}: ${body.bodies.length}`,
          },
        };
      case 'exportStl': {
        if (body.bodies.length === 0) {
          const error = { code: 'ExportStl.NoSolid', objects: [], numbers: [], position: null };
          return { kind: 'failed', error: { type: 'refused', error } };
        }
        const deviation =
          body.accuracy.deviation.type === 'absolute' ? body.accuracy.deviation.mm : body.accuracy.deviation.fraction;
        return {
          kind: 'ok',
          body: { type: 'stlFile', content: { $buffer: 'u8', offset: 0, len: 3 }, triangles: 12, deviation },
          buffers: new Uint8Array([1, 2, 3]),
        };
      }
      case 'addFont':
        return { kind: 'ok', body: { type: 'fontAdded' } };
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
            drivers: [],
            status: { type: 'ok' },
            warnings: [],
          },
        ];
        return {
          kind: 'ok',
          body: { type: 'part', part: this.part(), views: [], around: null, translated: null },
          names,
        };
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
          {
            name: 1,
            spec: body.edit.spec,
            suppressed: false,
            hidden: false,
            consumedBy: null,
            drivers: [],
            status,
            warnings: [],
          },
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
            instances: [],
            pieces: [],
            seedParameters: [],
            fillet: null,
            curve: null,
            freeform: null,
            freeformEdges: [],
            manipulator: null,
          },
        };
      }
      case 'featureInput':
        return { kind: 'ok', body: { type: 'views', views: [this.view('Base')] } };
      case 'endPreview':
        return { kind: 'ok', body: { type: 'part', part: this.part(), views: [], around: null, translated: null } };
      case 'refresh':
        return { kind: 'ok', body: { type: 'views', views: [this.view('Main')] } };
      case 'openSketch':
        this.sketch = {
          feature: body.feature,
          space: 'planar',
          frame: FRAME,
          points: [{ name: 50, position: [0, 0, 0], defined: true, derivation: null, copy: null, instance: null }],
          origin: 50,
          entities: [],
          constraints: [],
          regions: [],
          created: [],
          previewed: [],
          revision: 0,
          derivations: [],
          patterns: [],
          canUndo: false,
          canRedo: false,
          surface: null,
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
          copy: null,
          instance: null,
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
      case 'finishSketch': {
        const feature = this.sketch?.feature ?? null;
        this.sketch = null;
        const sketches = feature === null ? [] : [this.closedSketch(feature)];
        return {
          kind: 'ok',
          body: { type: 'sketchClosed', part: this.part(), views: [{ ...emptyView('Main'), sketches }], around: null },
        };
      }
      case 'cancelSketch':
        this.sketch = null;
        return { kind: 'ok', body: { type: 'sketchClosed', part: this.part(), views: [], around: null } };
      case 'undo':
      case 'redo':
      case 'undoSketch':
      case 'redoSketch':
        return { kind: 'failed', error: { type: 'wrongState', code: 'History' } };
      case 'openSubd':
      case 'editSubd':
      case 'previewSubd':
      case 'endSubdPreview':
      case 'selectSubd':
      case 'subdFrame':
      case 'subdInfluence':
      case 'replaceSubdEdit':
      case 'removeSubdMatch':
      case 'undoSubd':
      case 'redoSubd':
      case 'checkSubd':
      case 'exportSubdMesh':
      case 'finishSubd':
      case 'cancelSubd':
        return { kind: 'failed', error: { type: 'unsupported', code: 'Subd' } };
      case 'measure':
      case 'direction':
      case 'continuity':
      case 'comb':
      case 'optimizationMap':
      case 'optimizationGuides':
      case 'advanceOptimization':
      case 'curvatureMap':
      case 'normalMap':
      case 'curvatureAt':
      case 'interference':
      case 'interferenceRegion':
      case 'evaluate':
      case 'evaluateVariables':
      case 'lightestFreeform':
        return { kind: 'failed', error: { type: 'unsupported', code: 'Evaluate' } };
      case 'assembly':
        return { kind: 'failed', error: { type: 'wrongState', code: 'AssemblyOpen' } };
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
      case 'xray':
        return { kind: 'failed', error: { type: 'unsupported', code: 'Xray' } };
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
      case 'tangentChain':
        return { kind: 'ok', body: { type: 'tangentChain', objects: [body.object] } };
      case 'planeWays':
        return { kind: 'ok', body: { type: 'planeWays', ways: [...this.planeWays] } };
      case 'smoothNeighbours':
        return { kind: 'ok', body: { type: 'smoothNeighbours', ...this.smoothNeighbours } };
      case 'sketchCopyLosses':
        return { kind: 'ok', body: { type: 'sketchCopyLosses', losses: this.copyLosses } };
      case 'snapPoints':
        return this.failSnapPoints
          ? { kind: 'failed', error: { type: 'badRequest', detail: 'no snap points' } }
          : { kind: 'ok', body: { type: 'snapPoints', points: this.snapPoints, images: this.curveImages } };
      case 'sketchSurroundings':
        return { kind: 'ok', body: { type: 'sketchSurroundings', objects: this.surroundings } };
      case 'unwrapStage':
        // A sketch in a plane, or none: the Faces of a Surface Sketch are what moves.
        return { kind: 'failed', error: { type: 'wrongState', code: 'SurfaceSketchOpen' } };
    }
  };
}

/** The parameters of a plane 10 above Top. */
const PLANE_ABOVE_TOP = {
  type: 'plane',
  definition: { type: 'offset', base: { type: 'base', plane: 'Top' }, distance: 10, reverse: false },
  flip: false,
} as const;

/** The autosave in memory: the kept part, none before one is stored. */
class MemoryAutosave implements AutosaveStorage {
  constructor(public kept: KeptPart | null) {}
  load(): KeptPart | null {
    return this.kept;
  }
  save(kept: KeptPart): boolean {
    this.kept = kept;
    return true;
  }
}

/**
 * A started store on the fake kernel, with `autosave` kept (a bare content keeps no label), and its parts in `library`.
 */
async function started(
  kernel = new FakeKernel(),
  autosave: string | KeptPart | null = null,
  library: PartLibrary = memoryLibrary(() => 0),
  fonts: FontLibrary = memoryFonts(),
  specNumbers: SpecNumbers = () => [],
) {
  const transport = new ScriptedTransport(kernel.answer);
  let clock = 0;
  const storage = new MemoryAutosave(typeof autosave === 'string' ? { content: autosave, label: null } : autosave);
  const app = createApp({
    transport,
    storage,
    library,
    fonts,
    now: () => clock++,
    specNames: REGION_NAMES,
    specNumbers,
    earlier: null,
  });
  await app.actions.start();
  return { app, transport, kernel, storage, library };
}

/** A Freeform of `faces` into nets of degree 5 by 3 with `spans`. */
function freeform(faces: number[], spans: [number, number]) {
  const degree: [number, number] = [5, 3];
  return { type: 'freeform' as const, faces, degree, spans, direction: null, edges: [], edits: [], split: true };
}

/** An extrusion of region 5 by a length. */
function extrusion(length: number) {
  return {
    type: 'extrude' as const,
    profile: [5],
    extent: { type: 'oneSide' as const, end: { type: 'blind' as const, length } },
    flip: false,
    start: { type: 'sketch' as const },
    draft: null,
    secondDraft: null,
    direction: null,
    result: { type: 'solid' as const, operation: { type: 'newBody' as const } },
  };
}

/** A fillet of no edge, which the kernel refuses. */
const REFUSED_FILLET = {
  type: 'fillet' as const,
  sets: [],
  sizeKind: 'radius' as const,
  propagate: true,
  propagatesOver: 'bodyAsRounded' as const,
  overflow: 'byConvexity' as const,
  crossSection: { type: 'circular' as const },
  transition: 'straight' as const,
};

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
        drivers: [],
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
        drivers: [],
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

  it('evaluates the mass properties of bodies and keeps the answer with what was asked', async () => {
    const { app, transport } = await started();
    const query = { type: 'massProperties', bodies: [9], density: 0.001 } as const;
    const measured = app.actions.evaluate('massProperties', query);
    const asked = { query, pending: true, value: null, shown: null, error: null };
    expect(app.store.getState().evaluations.massProperties).toEqual(asked);
    await measured;
    expect(transport.requestsOf('massProperties')).toEqual([query]);
    const value = { type: 'massProperties', properties: { bodies: [9], density: 0.001, area: 600, solids: null } };
    // The answer is kept with the meshes it is of.
    const { views, viewsShape } = app.store.getState();
    const shown = { value, views, viewsShape };
    const answered = { query, pending: false, value, shown, error: null };
    expect(app.store.getState().evaluations.massProperties).toEqual(answered);
    // The next question shows the answer to the one before until its own is there.
    const again = app.actions.evaluate('massProperties', { ...query });
    expect(app.store.getState().evaluations.massProperties).toEqual({ ...asked, shown });
    await again;
    expect(app.store.getState().evaluations.massProperties).toEqual(answered);
    // None ends the evaluation without a request.
    await app.actions.evaluate('massProperties', null);
    expect(app.store.getState().evaluations.massProperties).toBeNull();
    expect(transport.requestsOf('massProperties')).toHaveLength(2);
  });

  it('keeps the refusal of an evaluation for whoever shows it, without a notice', async () => {
    const kernel = new FakeKernel();
    kernel.measures = false;
    const { app } = await started(kernel);
    await app.actions.evaluate('massProperties', { type: 'massProperties', bodies: [], density: 0.001 });
    const measurement = app.store.getState().evaluations.massProperties;
    expect(measurement?.pending).toBe(false);
    expect(measurement?.value).toBeNull();
    expect(measurement?.error).toEqual({
      type: 'refused',
      error: { code: 'Measure.MassProperties', objects: [9], numbers: [], position: null },
    });
    expect(app.store.getState().notices).toEqual([]);
  });

  it('lets the answer to an earlier evaluation not replace a later one of the same kind', async () => {
    const { app } = await started();
    const first = app.actions.evaluate('massProperties', { type: 'massProperties', bodies: [1], density: 1 });
    const second = app.actions.evaluate('massProperties', { type: 'massProperties', bodies: [2], density: 2 });
    await Promise.all([first, second]);
    const kept = app.store.getState().evaluations.massProperties;
    expect(kept?.query).toEqual({ type: 'massProperties', bodies: [2], density: 2 });
    expect(kept?.value?.properties.bodies).toEqual([2]);
  });

  it('keeps evaluations of different kinds apart', async () => {
    const { app, transport } = await started();
    const mass = app.actions.evaluate('massProperties', { type: 'massProperties', bodies: [1], density: 1 });
    const measure = app.actions.evaluate('measure', { type: 'measure', view: 'Main', objects: [5] });
    await Promise.all([mass, measure]);
    expect(transport.requestsOf('massProperties')).toHaveLength(1);
    expect(transport.requestsOf('measure')).toHaveLength(1);
    expect(app.store.getState().evaluations.massProperties?.pending).toBe(false);
    expect(app.store.getState().evaluations.measure?.pending).toBe(false);
    await app.actions.evaluate('measure', null);
    expect(app.store.getState().evaluations.measure).toBeNull();
    expect(app.store.getState().evaluations.massProperties).not.toBeNull();
  });

  it('integrates only the newest queued evaluation and ignores the running answer after closing', async () => {
    const { app, transport, kernel } = await started();
    transport.setScript((request) =>
      request.body.type === 'massProperties'
        ? { kind: 'hold', answer: kernel.answer(request) }
        : kernel.answer(request),
    );
    const ask = (n: number) =>
      app.actions.evaluate('massProperties', { type: 'massProperties', bodies: [n], density: n });
    const first = ask(1);
    await settle();
    const second = ask(2);
    const third = ask(3);
    await second;
    await app.actions.evaluate('massProperties', null);
    transport.release();
    await Promise.all([first, third]);
    expect(transport.requestsOf('massProperties')).toEqual([{ type: 'massProperties', bodies: [1], density: 1 }]);
    expect(app.store.getState().evaluations.massProperties).toBeNull();
  });

  it('composes the views of every reply', async () => {
    const transport = new ScriptedTransport(new FakeKernel().answer);
    const app = createApp({
      transport,
      storage: null,
      library: memoryLibrary(() => 0),
      fonts: memoryFonts(),
      now: () => 0,
      specNames: REGION_NAMES,
      specNumbers: () => [],
      earlier: null,
    });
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

  it('tells the constraints a refused batch would have made from those the sketch holds', async () => {
    const { app, kernel, transport } = await started();
    await openNewSketch(app);
    const { sketch } = kernel;
    if (sketch === null) {
      throw new Error('the kernel opened the sketch');
    }
    const [HELD, NEW, LINE] = [70, 71, 72];
    transport.setScript(() => ({
      kind: 'ok',
      body: {
        type: 'sketch',
        sketch: { ...sketch, constraints: [{ name: HELD, constraint: { type: 'fix', point: 50 }, dimension: null }] },
        views: [],
      },
    }));
    await app.actions.editSketch([]);
    const error = {
      type: 'sketch',
      error: { code: 'Sketch.Overconstrained', objects: [HELD, NEW, LINE], numbers: [], position: null },
    } as const;
    transport.setScript(() => ({
      kind: 'failed',
      error: { ...error, error: { ...error.error, objects: [HELD, NEW, LINE], numbers: [] } },
      names: [ofSketch(HELD, 'Constraint'), ofSketch(NEW, 'Constraint'), ofSketch(LINE, 'Line')],
    }));
    await app.actions.editSketch([]);
    expect(app.store.getState().notices.at(-1)?.message).toEqual({ kind: 'requestFailed', error, unmade: [NEW] });
  });

  it('names the edge whose image a refused batch would have made, and an image the sketch holds as it is', async () => {
    const { app, kernel, transport } = await started();
    await openNewSketch(app);
    const { sketch } = kernel;
    if (sketch === null) {
      throw new Error('the kernel opened the sketch');
    }
    const [EDGE, TAKEN, NEW, CENTRE, DERIVATION] = [80, 81, 82, 83, 84];
    const image: SketchEntityView = {
      name: TAKEN,
      geometry: { type: 'line', start: 50, end: 50 },
      construction: true,
      defined: true,
      polylines: [],
      derivation: DERIVATION,
      copy: null,
      instance: null,
    };
    transport.setScript(() => ({
      kind: 'ok',
      body: { type: 'sketch', sketch: { ...sketch, entities: [image] }, views: [] },
    }));
    await app.actions.editSketch([]);
    const created = (id: number, role: string): NameNode => ({
      id,
      body: { type: 'created', creator: DERIVATION, role, sources: [EDGE] },
    });
    transport.setScript(() => ({
      kind: 'failed',
      error: {
        type: 'sketch',
        error: { code: 'Sketch.NoSharedEnd', objects: [NEW, TAKEN, CENTRE], numbers: [], position: null },
      },
      names: [created(NEW, 'Projected'), created(TAKEN, 'Projected'), created(CENTRE, 'Center')],
    }));
    await app.actions.editSketch([]);
    expect(app.store.getState().notices.at(-1)?.message).toMatchObject({
      error: { error: { objects: [EDGE, TAKEN, CENTRE] } },
      unmade: [],
    });
  });

  it('keeps selected and hovered what the sketch and the model before it hold after a change of its history', async () => {
    const { app, kernel, transport } = await started();
    await openNewSketch(app);
    const { sketch } = kernel;
    if (sketch === null) {
      throw new Error('the kernel opened the sketch');
    }
    const [POINT, RELATION, PLANE] = [60, 70, 80];
    const full: SketchView = {
      ...sketch,
      revision: 1,
      points: [
        ...sketch.points,
        { name: POINT, position: [1, 2, 0], defined: true, derivation: null, copy: null, instance: null },
      ],
      constraints: [{ name: RELATION, constraint: { type: 'fix', point: POINT }, dimension: null }],
    };
    const answerWith = (answered: SketchView) =>
      transport.setScript(() => ({
        kind: 'ok',
        body: {
          type: 'sketch',
          sketch: answered,
          views: [{ ...emptyView('Base'), planes: [{ name: PLANE, frame: FRAME }] }],
        },
      }));
    answerWith(full);
    await app.actions.editSketch([]);
    app.actions.select([POINT, RELATION, PLANE]);
    app.actions.setHover(RELATION);
    // A preview without the relation takes nothing from the selection: the history still has it.
    answerWith({ ...full, constraints: [] });
    await app.actions.previewSketch([]);
    expect(app.store.getState()).toMatchObject({ selection: [POINT, RELATION, PLANE], hover: RELATION });
    answerWith({ ...full, revision: 2, constraints: [] });
    await app.actions.editSketch([]);
    expect(app.store.getState()).toMatchObject({ selection: [POINT, PLANE], hover: null });
    answerWith({ ...full, revision: 3, points: sketch.points, constraints: [] });
    await app.actions.undoSketch();
    expect(app.store.getState().selection).toEqual([PLANE]);
  });

  it('counts the changes of the sketch that wait for their answer, answered or refused, and no preview', async () => {
    const { app, kernel } = await started();
    await openNewSketch(app);
    const waiting = () => app.store.getState().sketchChanges;
    const point = { type: 'addPoint', position: [0, 0, 0] } as const;
    const edits = [app.actions.editSketch([point]), app.actions.undoSketch(), app.actions.endDrag([])];
    expect(waiting()).toBe(3);
    await Promise.all(edits);
    expect(waiting()).toBe(0);
    const preview = app.actions.previewSketch([point]);
    expect(waiting()).toBe(0);
    await preview;
    kernel.failSketchOps = true;
    const refused = app.actions.editSketch([point]);
    expect(waiting()).toBe(1);
    await refused;
    expect(waiting()).toBe(0);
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
    await app.actions.dragPoint(50, [3, 3, 0], null);
    expect(app.store.getState().notices).toHaveLength(1);
  });

  it('drags without history and ends the drag as one step', async () => {
    const { app, transport } = await started();
    await openNewSketch(app);
    await app.actions.dragPoint(100, [1, 2, 0], null);
    await app.actions.endDrag([]);
    expect(transport.requestsOf('dragSketch')).toEqual([
      { type: 'dragSketch', point: 100, target: [1, 2, 0], sight: null },
    ]);
    expect(transport.requestsOf('endDrag')).toHaveLength(1);
  });

  it('ends a drag with what letting go means as one change, and with the drag alone where the kernel refuses that', async () => {
    const { app, kernel, transport } = await started();
    await openNewSketch(app);
    const fix = { type: 'addConstraint', constraint: { type: 'fix', point: named(50) } } as const;
    await app.actions.endDrag([fix]);
    expect(transport.requestsOf('endDrag')).toEqual([{ type: 'endDrag', ops: [fix] }]);
    transport.setScript((request) =>
      request.body.type === 'endDrag' && request.body.ops.length > 0
        ? {
            kind: 'failed',
            error: {
              type: 'sketch',
              error: { code: 'Sketch.Overconstrained', objects: [], numbers: [], position: null },
            },
          }
        : kernel.answer(request),
    );
    // Between both requests the change is still on its way: nothing that waits for the sketch may come between them.
    const waiting: number[] = [];
    const stop = app.store.subscribe(({ sketchChanges }) => waiting.push(sketchChanges));
    const ended = await app.actions.endDrag([fix]);
    stop();
    expect(ended.kind).toBe('ok');
    expect(transport.requestsOf('endDrag').slice(1)).toEqual([
      { type: 'endDrag', ops: [fix] },
      { type: 'endDrag', ops: [] },
    ]);
    expect(waiting.lastIndexOf(1)).toBe(waiting.indexOf(0) - 1);
    expect(app.store.getState().notices.map(({ message }) => message.kind)).toEqual(['requestFailed']);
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
      profile: [5],
      extent: { type: 'oneSide' as const, end: { type: 'blind' as const, length: 0 } },
      flip: false,
      start: { type: 'sketch' as const },
      draft: null,
      secondDraft: null,
      direction: null,
      result: { type: 'solid' as const, operation: { type: 'newBody' as const } },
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

  it('cancels the opening of a feature page whole: its input is stopped and its preview never sent', async () => {
    const { app, transport, kernel } = await started();
    transport.stopsInPlace = true;
    transport.setScript((request) =>
      request.body.type === 'featureInput' ? { kind: 'hold', answer: kernel.answer(request) } : kernel.answer(request),
    );
    app.actions.beginFeature(extrusion(1), 4, true);
    await settle();
    expect(app.store.getState().busy).toMatchObject({ type: 'featureInput', cancellable: true });
    app.actions.cancel();
    await settle();
    const { mode, busy, notices } = app.store.getState();
    expect(busy).toBeNull();
    expect(transport.requestsOf('preview')).toHaveLength(0);
    expect(mode.kind === 'editFeature' && mode.draft).toMatchObject({
      spec: extrusion(1),
      preview: { status: 'none' },
    });
    expect(notices.map((notice) => notice.message)).toEqual([{ kind: 'stopped' }]);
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

  it('exports solids as an STL file with its bytes and tells the user why the kernel refused one', async () => {
    const { app, transport } = await started();
    const request = {
      bodies: [{ body: 4, name: 'Body of Extrude 1' }],
      accuracy: { deviation: { type: 'absolute' as const, mm: 0.05 }, angle: 0.3 },
      format: 'binary' as const,
    };
    const written = await app.actions.exportStl(request);
    expect(written).toEqual({ bytes: new Uint8Array([1, 2, 3]), triangles: 12, deviation: 0.05 });
    expect(transport.requestsOf('exportStl')).toEqual([{ type: 'exportStl', ...request }]);
    expect(app.store.getState().notices).toEqual([]);
    await expect(app.actions.exportStl({ ...request, bodies: [] })).resolves.toBeNull();
    expect(app.store.getState().notices.map((n) => n.message)).toEqual([
      {
        kind: 'requestFailed',
        error: { type: 'refused', error: { code: 'ExportStl.NoSolid', objects: [], numbers: [], position: null } },
        unmade: [],
      },
    ]);
  });

  it('exports solids as a STEP file and tells the user why the kernel refused one', async () => {
    const { app, transport } = await started();
    const request = {
      fileName: 'bracket.step',
      timeStamp: '2026-11-14T12:00:00.000Z',
      product: 'bracket',
      bodies: [{ body: 4, name: 'Body of Extrude 1' }],
    };
    await expect(app.actions.exportStep(request)).resolves.toBe('bracket.step 2026-11-14T12:00:00.000Z bracket: 1');
    expect(transport.requestsOf('exportStep')).toEqual([{ type: 'exportStep', ...request }]);
    expect(app.store.getState().notices).toEqual([]);
    await expect(app.actions.exportStep({ ...request, bodies: [] })).resolves.toBeNull();
    expect(app.store.getState().notices.map((n) => n.message)).toEqual([
      {
        kind: 'requestFailed',
        error: { type: 'refused', error: { code: 'Export.NoSolid', objects: [], numbers: [], position: null } },
        unmade: [],
      },
    ]);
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

  it('takes the times the browser records of an exchange into the log of the requests', async () => {
    const reports: ((times: ExchangeTimes) => void)[] = [];
    let clock = 0;
    const app = createApp({
      transport: new ScriptedTransport(new FakeKernel().answer),
      observeExchanges: (report) => reports.push(report),
      storage: null,
      library: memoryLibrary(() => 0),
      fonts: memoryFonts(),
      now: () => clock++,
      specNames: REGION_NAMES,
      specNumbers: () => [],
      earlier: null,
    });
    await app.actions.start();
    const last = app.store.getState().requestLog.at(-1);
    expect(last?.network).toBeNull();
    const times = { startedAt: last?.sentAt ?? 0, requestedAt: 100, answeredAt: 200, receivedAt: 300 };
    reports[0]?.(times);
    expect(app.store.getState().requestLog.at(-1)).toEqual({ ...last, network: times });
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

  it('returns to the previous preview and its decided parameters when the kernel stops the next one', async () => {
    const { app, transport } = await started();
    transport.stopsInPlace = true;
    app.actions.beginFeature(extrusion(1), null, true);
    await settle();
    transport.setScript((request) => {
      const answer = new FakeKernel().answer(request);
      return request.body.type === 'preview' ? { kind: 'hold', answer } : answer;
    });
    app.actions.tryDraft(extrusion(2), true);
    await settle();
    expect(app.store.getState().busy).toMatchObject({ type: 'preview', cancellable: true });
    app.actions.cancel();
    await settle();
    const { mode, notices } = app.store.getState();
    expect(mode.kind === 'editFeature' && mode.draft).toMatchObject({
      spec: extrusion(1),
      preview: { status: 'shown', feature: { status: { type: 'failed' } } },
    });
    expect(notices.map((notice) => notice.message)).toEqual([{ kind: 'stopped' }]);
    expect(transport.renewals).toBe(0);
  });

  it('returns to the previous preview at once when the reply of the cancelled one is slow to arrive', async () => {
    const { app, transport } = await started();
    transport.stopsInPlace = true;
    transport.stopArrives = false;
    app.actions.beginFeature(extrusion(1), null, true);
    await settle();
    transport.setScript((request) => {
      const answer = new FakeKernel().answer(request);
      return request.body.type === 'preview' ? { kind: 'hold', answer } : answer;
    });
    app.actions.tryDraft(extrusion(2), true);
    await settle();
    app.actions.cancel();
    await settle();
    expect(transport.holding).toBe(true);
    const { mode, notices, busy } = app.store.getState();
    expect(busy).toBeNull();
    expect(mode.kind === 'editFeature' && mode.draft).toMatchObject({
      spec: extrusion(1),
      preview: { status: 'shown', feature: { status: { type: 'failed' } } },
    });
    expect(notices.map((notice) => notice.message)).toEqual([{ kind: 'stopped' }]);
    // What arrives later is not shown any more.
    transport.release();
    await settle();
    const later = app.store.getState().mode;
    expect(later.kind === 'editFeature' && later.draft.spec).toEqual(extrusion(1));
  });

  it('stops the preview the kernel still works on when its page is cancelled, without a notice', async () => {
    const { app, transport } = await started();
    transport.stopsInPlace = true;
    transport.setScript((request) => {
      const answer = new FakeKernel().answer(request);
      return request.body.type === 'preview' ? { kind: 'hold', answer } : answer;
    });
    app.actions.beginFeature(extrusion(1), null, true);
    await settle();
    expect(transport.holding).toBe(true);
    await app.actions.cancelFeature();
    expect(transport.holding).toBe(false);
    const { mode, notices, busy } = app.store.getState();
    expect(mode.kind).toBe('model');
    expect(busy).toBeNull();
    expect(notices).toEqual([]);
    expect(transport.requestsOf('endPreview')).toHaveLength(1);
  });

  it('keeps the typed parameters of an undecided preview the kernel stopped', async () => {
    const { app, transport } = await started();
    transport.stopsInPlace = true;
    app.actions.beginFeature(extrusion(1), null, false);
    await settle();
    transport.setScript((request) => {
      const answer = new FakeKernel().answer(request);
      return request.body.type === 'preview' ? { kind: 'hold', answer } : answer;
    });
    app.actions.updateDraft(extrusion(2), true);
    await settle();
    app.actions.cancel();
    await settle();
    const { mode } = app.store.getState();
    expect(mode.kind === 'editFeature' && mode.draft).toMatchObject({
      spec: extrusion(2),
      preview: { status: 'none' },
    });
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
      sets: [{ targets: [3], size: 1, controls: [] }],
      sizeKind: 'radius' as const,
      propagate: true,
      propagatesOver: 'bodyAsRounded' as const,
      overflow: 'byConvexity' as const,
      crossSection: { type: 'circular' as const },
      transition: 'straight' as const,
    };
    app.actions.beginFeature(spec, null, true);
    await settle();
    await app.actions.cancelFeature();
    expect(transport.requestsOf('endPreview')).toHaveLength(1);
    expect(app.store.getState().mode.kind).toBe('model');
  });

  it('keeps the edges of a Freeform when its preview is refused, while its faces are the same', async () => {
    const { app, transport, kernel } = await started();
    const edges = [{ edge: 5, default: 'G1' as const, used: 'G1' as const, side: 0 }];
    // The kernel knows the edges of the first request and refuses every one after it.
    let asked = 0;
    transport.setScript((request) => {
      const answer = kernel.answer(request);
      if (request.body.type !== 'preview') {
        return answer;
      }
      asked += 1;
      return asked === 1 && answer.kind === 'ok' && answer.body.type === 'previewed'
        ? { ...answer, body: { ...answer.body, freeformEdges: edges } }
        : { kind: 'failed', error: { type: 'unsupported', code: 'Edit' } };
    });
    const preview = () => {
      const { mode } = app.store.getState();
      return mode.kind === 'editFeature' ? mode.draft.preview : null;
    };
    app.actions.beginFeature(freeform([4], [1, 1]), null, true);
    await settle();
    expect(preview()).toMatchObject({ status: 'shown', freeformEdges: edges });
    app.actions.updateDraft(freeform([4], [2, 1]), true);
    await settle();
    expect(preview()).toMatchObject({ status: 'refused', freeformEdges: edges });
    app.actions.updateDraft(freeform([4], [3, 1]), true);
    await settle();
    expect(preview()).toMatchObject({ status: 'refused', freeformEdges: edges });
    app.actions.updateDraft(freeform([6], [1, 1]), true);
    await settle();
    expect(preview()).toMatchObject({ status: 'refused' });
    expect(preview()).not.toHaveProperty('freeformEdges');
  });

  it('keeps a change the kernel decides only if it previews it, and returns to what it last showed', async () => {
    const { app, transport, kernel } = await started();
    const refusal = { code: 'Parameter.NotTangent', objects: [7], numbers: [], position: null };
    // The kernel refuses to preview an extrusion of length 3.
    transport.setScript((request) =>
      request.body.type === 'preview' &&
      request.body.edit.type === 'insert' &&
      request.body.edit.spec.type === 'extrude'
        ? JSON.stringify(request.body.edit.spec).includes('"length":3')
          ? { kind: 'failed', error: { type: 'refused', error: refusal } }
          : kernel.answer(request)
        : kernel.answer(request),
    );
    const draft = () => {
      const { mode } = app.store.getState();
      if (mode.kind !== 'editFeature') {
        throw new Error('a page is open');
      }
      return mode.draft;
    };
    // A refused change without a preview shown before stands: there is nothing to return to.
    app.actions.beginFeature(extrusion(3), null, true);
    await settle();
    expect(draft()).toMatchObject({ spec: extrusion(3), accepted: null, preview: { status: 'refused' } });
    app.actions.tryDraft(extrusion(1), true);
    await settle();
    expect(draft()).toMatchObject({ spec: extrusion(1), accepted: extrusion(1), preview: { status: 'shown' } });
    // A refused change returns to the parameters shown last; the refusal stays as the error of the page.
    app.actions.tryDraft(extrusion(3), true);
    await settle();
    expect(draft()).toMatchObject({
      spec: extrusion(1),
      accepted: extrusion(1),
      preview: { status: 'refused', error: { type: 'refused', error: refusal } },
    });
    // A change the kernel does not decide keeps the refused parameters, as before.
    app.actions.updateDraft(extrusion(3), true);
    await settle();
    expect(draft()).toMatchObject({ spec: extrusion(3), accepted: extrusion(1), preview: { status: 'refused' } });
    // Of two quick changes the answer to the last decides, and a refusal returns past both to what was shown.
    app.actions.tryDraft(extrusion(2), true);
    app.actions.tryDraft(extrusion(3), true);
    await settle();
    expect(draft()).toMatchObject({ spec: extrusion(1), accepted: extrusion(1) });
    expect(await app.actions.commitFeature()).toBe(true);
    expect(transport.requestsOf('edit').at(-1)?.edit).toMatchObject({ spec: extrusion(1) });
  });

  it('asks which Faces a Surface Sketch can take next, of a new one or in the input of an existing one', async () => {
    const { app, transport, kernel } = await started();
    kernel.smoothNeighbours = { adjacent: [8], reachable: [8, 9] };
    expect(await app.actions.smoothNeighbours(null, [7])).toEqual({ adjacent: [8], reachable: [8, 9] });
    expect(await app.actions.smoothNeighbours(4, [7, 8])).toEqual({ adjacent: [8], reachable: [8, 9] });
    expect(transport.requestsOf('smoothNeighbours')).toEqual([
      { type: 'smoothNeighbours', feature: null, faces: [7] },
      { type: 'smoothNeighbours', feature: 4, faces: [7, 8] },
    ]);
    transport.setScript(() => ({ kind: 'failed', error: { type: 'badRequest', detail: 'no Face' } }));
    expect(await app.actions.smoothNeighbours(null, [3])).toBeNull();
  });

  it('asks what a copy of a sketch would not keep, linked or not, and has none where it is refused', async () => {
    const { app, transport, kernel } = await started();
    const held: CopyLossView = { type: 'held', derivation: 31, kind: { type: 'convert' }, sources: [7] };
    kernel.copyLosses = [held];
    expect(await app.actions.copyLosses(4, false)).toEqual([held]);
    expect(transport.requestsOf('sketchCopyLosses')).toEqual([{ type: 'sketchCopyLosses', source: 4, link: false }]);
    const notThere = { code: 'Reference.NotInInput', objects: [4], numbers: [], position: null };
    transport.setScript(() => ({ kind: 'failed', error: { type: 'refused', error: notThere } }));
    expect(await app.actions.copyLosses(4, true)).toBeNull();
  });

  it('counts another part as another, and the same part changed as the same', async () => {
    const { app } = await started();
    const first = app.store.getState().partNumber;
    await openNewSketch(app);
    expect(app.store.getState().part?.features).toHaveLength(1);
    expect(app.store.getState().partNumber).toBe(first);
    await app.actions.newPart();
    expect(app.store.getState().partNumber).toBe(first + 1);
  });

  it('counts a document when it takes the place of the one held, and not when its session is replaced', async () => {
    const { app, transport, kernel } = await started();
    const first = app.store.getState().documentNumber;
    transport.setScript((request) =>
      request.body.type === 'undo' ? { kind: 'transport', failure: 'sessionLost' } : kernel.answer(request),
    );
    await app.actions.undo();
    await settle();
    expect(app.store.getState().notices.map(({ message }) => message.kind)).toContain('sessionLost');
    expect(app.store.getState().part).not.toBeNull();
    expect(app.store.getState().documentNumber).toBe(first);
    await app.actions.newPart();
    expect(app.store.getState().documentNumber).toBe(first + 1);
    await app.actions.openPart('bracket', 'Bracket');
    expect(app.store.getState().documentNumber).toBe(first + 2);
  });

  it('asks where the Faces of the open Surface Sketch lie at a stage, quietly, and has none where it is refused', async () => {
    const { app, transport } = await started();
    const before = app.store.getState().notices.length;
    expect(await app.actions.unwrapStage(0.25)).toBeNull();
    expect(transport.requestsOf('unwrapStage')).toEqual([{ type: 'unwrapStage', stage: 0.25 }]);
    // Asked at every frame of Unwrap and Wrap, a refusal is no message for the user.
    expect(app.store.getState().notices).toHaveLength(before);
    const stage = { stage: 0.5, turns: [], faces: [] };
    transport.setScript(() => ({ kind: 'ok', body: { type: 'unwrapStage', stage } }));
    expect(await app.actions.unwrapStage(0.5)).toEqual(stage);
  });

  it('asks which planes picked objects make, none if they are refused, and does not tell the user', async () => {
    const { app, transport, kernel } = await started();
    const before = app.store.getState().notices.length;
    kernel.planeWays = [PLANE_ABOVE_TOP.definition];
    const picks = [{ type: 'base', plane: 'Top' }, { type: 'origin' }] as const;
    expect(await app.actions.planeWays(4, picks, 10, 1.5)).toEqual([PLANE_ABOVE_TOP.definition]);
    expect(transport.requestsOf('planeWays')).toEqual([
      { type: 'planeWays', feature: 4, picks: [...picks], distance: 10, angle: 1.5 },
    ]);
    transport.setScript(() => ({ kind: 'failed', error: { type: 'badRequest', detail: 'no object' } }));
    expect(await app.actions.planeWays(null, picks, 10, 1.5)).toEqual([]);
    expect(app.store.getState().notices).toHaveLength(before);
  });

  it('neither previews nor applies a draft until the kernel made parameters of its picks, and not where it makes none', async () => {
    const { app, transport } = await started();
    const objects = [{ type: 'on', reference: 7 }] as const;
    app.actions.beginFeature(PLANE_ABOVE_TOP, null, true, [], 'ghost', undefined, objects);
    await settle();
    const draft = () => {
      const { mode } = app.store.getState();
      return mode.kind === 'editFeature' ? mode.draft : null;
    };
    expect(draft()?.picks).toEqual({ objects, offered: null });
    expect(transport.requestsOf('preview')).toEqual([]);
    expect(await app.actions.commitFeature()).toBe(false);
    app.actions.updateDraft(PLANE_ABOVE_TOP, true, undefined, { objects, offered: [] });
    await settle();
    expect(draft()?.preview).toEqual({ status: 'none' });
    expect(await app.actions.commitFeature()).toBe(false);
    app.actions.updateDraft(PLANE_ABOVE_TOP, true, undefined, { objects, offered: [PLANE_ABOVE_TOP] });
    await settle();
    expect(transport.requestsOf('preview')).toHaveLength(1);
    // Another pick leaves the preview where it is until the answer.
    const more = [...objects, { type: 'origin' }] as const;
    app.actions.updateDraft(PLANE_ABOVE_TOP, true, undefined, { objects: more, offered: null });
    await settle();
    expect(draft()?.preview.status).toBe('shown');
    expect(transport.requestsOf('endPreview')).toEqual([]);
    expect(await app.actions.commitFeature()).toBe(false);
    app.actions.updateDraft(PLANE_ABOVE_TOP, true, undefined, null);
    await settle();
    expect(await app.actions.commitFeature()).toBe(true);
  });

  it('takes a draft without any picked object as it is, and holds the picked objects for a new session', async () => {
    const { app, transport } = await started();
    app.actions.beginFeature(PLANE_ABOVE_TOP, null, true, [], 'ghost', undefined, []);
    await settle();
    expect(transport.requestsOf('preview')).toHaveLength(1);
    const objects = [{ type: 'origin' }, { type: 'base', plane: 'Front' }] as const;
    app.actions.updateDraft(PLANE_ABOVE_TOP, true, undefined, { objects, offered: [PLANE_ABOVE_TOP] });
    const held = app.actions.held();
    expect(held.mode).toMatchObject({ kind: 'editFeature', picks: objects });
    await app.actions.cancelFeature();
    await app.actions.restore(held);
    const { mode } = app.store.getState();
    // The new session is asked again.
    expect(mode.kind === 'editFeature' && mode.draft.picks).toEqual({ objects, offered: null });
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

  it('makes one feature of two calls on one page, and applies the page after it', async () => {
    const { app, transport } = await started();
    app.actions.beginFeature(extrusion(1), null, false);
    const both = [app.actions.commitFeature(), app.actions.commitFeature()];
    expect(await Promise.all(both)).toEqual([true, true]);
    expect(transport.requestsOf('edit')).toHaveLength(1);
    app.actions.beginFeature(extrusion(2), null, false);
    expect(await app.actions.commitFeature()).toBe(true);
    expect(transport.requestsOf('edit')).toHaveLength(2);
  });

  it('applies a page opened while the one before is still on its way', async () => {
    const { app, transport } = await started();
    app.actions.beginFeature(extrusion(1), null, false);
    const first = app.actions.commitFeature();
    app.actions.beginFeature(extrusion(2), null, false);
    const second = app.actions.commitFeature();
    expect(await Promise.all([first, second])).toEqual([true, true]);
    expect(transport.requestsOf('edit')).toHaveLength(2);
  });

  it('takes the page again after the kernel refused it', async () => {
    const { app, transport } = await started();
    app.actions.beginFeature(REFUSED_FILLET, 4, false);
    expect(await app.actions.commitFeature()).toBe(false);
    // Not the answer of before once more: the kernel is asked again.
    expect(await app.actions.commitFeature()).toBe(false);
    expect(transport.requestsOf('edit')).toHaveLength(2);
  });

  it('keeps the page open when the kernel refuses the edit', async () => {
    const { app } = await started();
    app.actions.beginFeature(REFUSED_FILLET, 4, false);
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

  it('keeps what the curves outside the sketch become in it with the points to snap to, until the sketch closes', async () => {
    const kernel = new FakeKernel();
    const { app } = await started(kernel);
    await openNewSketch(app);
    expect(app.store.getState().curveImages.size).toBe(0);
    await app.actions.snapPoints(null);
    const images = new Map([[10, { type: 'line', direction: [0, 1, 0] }]]);
    expect(app.store.getState().curveImages).toEqual(images);
    // A question the kernel refuses leaves what it said before.
    kernel.failSnapPoints = true;
    await app.actions.snapPoints(null);
    expect(app.store.getState().curveImages).toEqual(images);
    kernel.failSnapPoints = false;
    const late = app.actions.snapPoints(null);
    await app.actions.finishSketch();
    await late;
    expect(app.store.getState().curveImages.size).toBe(0);
  });

  it('closes the sketch and takes the part', async () => {
    const { app } = await started();
    await openNewSketch(app);
    await app.actions.finishSketch();
    expect(app.store.getState().mode.kind).toBe('model');
    expect(app.store.getState().sketch).toBeNull();
    expect(app.store.getState().part?.features).toHaveLength(1);
  });

  it('selects the profile of the sketch as a whole when it is closed, so that the next feature takes it', async () => {
    const { app } = await started();
    await openNewSketch(app);
    await app.actions.finishSketch();
    expect(app.store.getState().selection).toEqual([PLATE]);
  });

  it('selects nothing when a 3D sketch is closed, whose curves may be a path, though it encloses a region', async () => {
    const { app } = await started();
    app.actions.beginFeature({ type: 'spatialSketch' }, null, false);
    await app.actions.commitFeature();
    expect(app.store.getState().mode.kind).toBe('sketch');
    await app.actions.finishSketch();
    const { mode, selection, views } = app.store.getState();
    expect(mode.kind).toBe('model');
    expect(views.Main.sketches.flatMap(({ regions }) => regions.map(({ name }) => name))).toContain(PLATE);
    expect(selection).toEqual([]);
  });

  it('selects nothing when the sketch is cancelled', async () => {
    const { app } = await started();
    await openNewSketch(app);
    await app.actions.cancelSketch();
    expect(app.store.getState().selection).toEqual([]);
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

  it('tries again after the kernel could not be reached, and opens the part and its sketch again', async () => {
    const kernel = new FakeKernel();
    const { app, transport } = await started(kernel);
    await openNewSketch(app);
    const before = app.store.getState().mode;
    transport.setScript(() => ({ kind: 'transport', failure: 'unreachable' }));
    await app.actions.editSketch([{ type: 'addPoint', position: [0, 0, 0] }]);
    expect(app.store.getState().connection).toEqual({ status: 'unreachable' });
    await app.actions.start();
    expect(app.store.getState().connection).toEqual({ status: 'unreachable' });
    expect(app.store.getState().part?.features).toHaveLength(1);
    transport.setScript(kernel.answer);
    await app.actions.start();
    await settle();
    const state = app.store.getState();
    expect(state.connection.status).toBe('ready');
    expect(state.part?.features).toHaveLength(1);
    expect(state.mode).toEqual(before);
    expect(state.notices.map((notice) => notice.message)).toContainEqual({
      kind: 'sessionLost',
      cause: 'disconnected',
    });
    // A start that holds connects no second time.
    const sent = transport.requestsOf('hello').length;
    await app.actions.start();
    expect(transport.requestsOf('hello')).toHaveLength(sent);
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

/** Lets restarts run, many more than are allowed. */
async function restarts(): Promise<void> {
  for (let i = 0; i < 20; i++) {
    // oxlint-disable-next-line no-await-in-loop -- each restart follows on the one before.
    await settle();
  }
}

/** The draft of the open page, or none. */
const draftOf = (app: App) => {
  const { mode } = app.store.getState();
  return mode.kind === 'editFeature' ? mode.draft : null;
};

describe('a request that ends the kernel', () => {
  /** The names the drafts of these tests hold, as a session sends them before anything refers to them. */
  const NODES: readonly NameNode[] = [
    { id: 4, body: { type: 'numbered', owner: null, kind: 'Fillet', number: 1 } },
    { id: 5, body: { type: 'numbered', owner: null, kind: 'Sketch', number: 1 } },
  ];

  /** A started store whose kernel dies on every request of one of `kinds`. */
  async function mortal(...kinds: readonly RequestBody['type'][]) {
    const kernel = new FakeKernel();
    const running = await started(kernel);
    const deadly = new Set(kinds);
    running.transport.setScript((request) => {
      if (deadly.has(request.body.type)) {
        return { kind: 'transport', failure: 'sessionLost' };
      }
      const answer = kernel.answer(request);
      const names = request.body.type === 'resync' || request.body.type === 'savePart' ? NODES : [];
      return answer.kind === 'ok' ? { ...answer, names } : answer;
    });
    // Its reply brings the names.
    await running.app.actions.saveDocument();
    return running;
  }

  it('is one preview: the page comes back with its values and without it, until the user changes them', async () => {
    const { app, transport } = await mortal('preview');
    app.actions.beginFeature(extrusion(3), null, true);
    await restarts();
    expect(transport.requestsOf('preview')).toHaveLength(1);
    expect(transport.requestsOf('hello')).toHaveLength(2);
    expect(draftOf(app)).toMatchObject({ spec: extrusion(3), previewable: true, preview: { status: 'lost' } });
    const { connection, part, notices } = app.store.getState();
    expect(connection.status).toBe('ready');
    expect(part).not.toBeNull();
    expect(notices.map(({ message }) => message)).toEqual([{ kind: 'sessionLost', cause: 'crashed' }]);
    // A change the user did not make asks nothing.
    app.actions.updateDraft(extrusion(4), true);
    await restarts();
    expect(transport.requestsOf('preview')).toHaveLength(1);
    app.actions.userActed();
    app.actions.updateDraft(extrusion(5), true);
    await restarts();
    expect(transport.requestsOf('preview')).toHaveLength(2);
    expect(draftOf(app)).toMatchObject({ spec: extrusion(5), preview: { status: 'lost' } });
  });

  it('is one edit: the page comes back with the names of the new session, and OK can ask again', async () => {
    const { app, transport } = await mortal('edit', 'preview');
    app.actions.beginFeature(extrusion(3), null, false);
    app.actions.userActed();
    expect(await app.actions.commitFeature()).toBe(false);
    await restarts();
    expect(transport.requestsOf('edit')).toHaveLength(1);
    expect(transport.requestsOf('preview')).toHaveLength(0);
    expect(draftOf(app)).toMatchObject({ spec: extrusion(3) });
    app.actions.userActed();
    expect(await app.actions.commitFeature()).toBe(false);
    await restarts();
    expect(transport.requestsOf('edit')).toHaveLength(2);
  });

  it('is bounded where everything a page asks for ends the kernel', async () => {
    const { app, transport } = await mortal('preview', 'featureInput', 'endPreview', 'refresh', 'planeWays');
    app.actions.beginFeature(REFUSED_FILLET, 4, true);
    await restarts();
    expect(transport.requestsOf('featureInput')).toHaveLength(1);
    expect(transport.requestsOf('preview').length).toBeLessThanOrEqual(1);
    expect(draftOf(app)).toMatchObject({ spec: REFUSED_FILLET, target: 4 });
    expect(app.store.getState().connection.status).toBe('ready');
  });

  it('is one resync: the application stays in the model', async () => {
    const { app, transport } = await mortal('undo', 'resync');
    app.actions.beginFeature(REFUSED_FILLET, 4, false);
    await app.actions.undo();
    await restarts();
    expect(transport.requestsOf('resync')).toHaveLength(1);
    expect(app.store.getState().mode.kind).toBe('model');
    expect(app.store.getState().connection.status).toBe('ready');
  });

  it('is one evaluation, which ends without a value', async () => {
    const { app, transport } = await mortal('massProperties');
    const query = { type: 'massProperties', bodies: [9], density: 1 } as const;
    await app.actions.evaluate('massProperties', query);
    await restarts();
    await app.actions.evaluate('massProperties', query);
    expect(transport.requestsOf('massProperties')).toHaveLength(1);
    expect(app.store.getState().evaluations.massProperties).toMatchObject({ pending: false, value: null });
  });

  it('is not sent by the page after a reload either, whenever the reload comes', async () => {
    const { app, transport, kernel } = await mortal('preview');
    app.actions.beginFeature(extrusion(3), null, true);
    const seen: Held[] = [];
    app.store.subscribe(() => {
      if (app.store.getState().connection.status === 'connecting') {
        seen.push(app.actions.held());
      }
    });
    await restarts();
    expect(transport.requestsOf('preview')).toHaveLength(1);
    expect(seen.length).toBeGreaterThan(0);
    for (const held of [...seen, app.actions.held()]) {
      expect(held.mode).toMatchObject({ kind: 'editFeature', previewLost: true });
    }
    const reloaded = await started(kernel);
    await reloaded.app.actions.restore(app.actions.held());
    await restarts();
    expect(reloaded.transport.requestsOf('preview')).toEqual([]);
    expect(draftOf(reloaded.app)).toMatchObject({ spec: extrusion(3), preview: { status: 'lost' } });
  });

  it('leaves the store connecting, not ready without a part, until the part is back', async () => {
    const { app } = await mortal('undo');
    const states: string[] = [];
    app.store.subscribe(({ connection, part }) => {
      states.push(`${connection.status} ${part === null ? 'without' : 'with'}`);
    });
    await app.actions.undo();
    await restarts();
    expect(states).toContain('connecting without');
    expect(states.at(-1)).toBe('ready with');
    expect(states).not.toContain('ready without');
  });
});

/** The numbers of an extrusion as its page has them: the length of a blind end, none through all. */
const EXTRUSION_NUMBERS: SpecNumbers = (spec) =>
  spec.type === 'extrude' && spec.extent.type === 'oneSide' && spec.extent.end.type === 'blind'
    ? [{ type: 'extent' }]
    : [];

/** The numbers of an extrusion as `EXTRUSION_NUMBERS`, and the radii of fillets with up to three sets. */
const WITH_RADII: SpecNumbers = (spec) => [
  ...EXTRUSION_NUMBERS(spec),
  { type: 'size', set: 0 },
  { type: 'size', set: 1 },
  { type: 'size', set: 2 },
];

describe('the expressions of a draft', () => {
  it('go with the preview and the edit, and an expression set anew replaces the old one', async () => {
    const { app, transport } = await started(undefined, null, undefined, undefined, EXTRUSION_NUMBERS);
    app.actions.beginFeature(extrusion(1), null, true);
    app.actions.setExpression({ type: 'extent' }, 'w');
    app.actions.setExpression({ type: 'extent' }, 'w*2');
    await settle();
    expect(transport.requestsOf('preview').at(-1)?.edit).toMatchObject({
      expressions: [{ number: { type: 'extent' }, expression: 'w*2' }],
    });
    expect(await app.actions.commitFeature()).toBe(true);
    expect(transport.requestsOf('edit').at(-1)?.edit).toMatchObject({
      type: 'insert',
      expressions: [{ number: { type: 'extent' }, expression: 'w*2' }],
    });
  });

  it('lose the expression of a number the parameters no longer have', async () => {
    const { app } = await started(undefined, null, undefined, undefined, EXTRUSION_NUMBERS);
    app.actions.beginFeature(extrusion(1), null, true);
    app.actions.setExpression({ type: 'extent' }, 'w');
    app.actions.updateDraft({ ...extrusion(1), extent: { type: 'oneSide', end: { type: 'throughAll' } } }, true);
    expect(app.store.getState().mode).toMatchObject({ kind: 'editFeature', draft: { expressions: [] } });
  });

  it('move down with the sets after a set removed, without a preview of their own', async () => {
    const { app, transport } = await started(undefined, null, undefined, undefined, WITH_RADII);
    app.actions.beginFeature(extrusion(1), null, true);
    app.actions.setExpression({ type: 'size', set: 0 }, 'a');
    app.actions.setExpression({ type: 'size', set: 2 }, 'c');
    await settle();
    const previews = transport.requestsOf('preview').length;
    app.actions.removeNumbers('set', 1);
    await settle();
    expect(transport.requestsOf('preview')).toHaveLength(previews);
    expect(app.store.getState().mode).toMatchObject({
      kind: 'editFeature',
      draft: {
        expressions: [
          { number: { type: 'size', set: 0 }, expression: 'a' },
          { number: { type: 'size', set: 1 }, expression: 'c' },
        ],
      },
    });
  });
});

describe('restore', () => {
  /** What a page of an extrusion of region 7 with face 8 selected held in an earlier session. */
  const HELD: Held = {
    mode: {
      kind: 'editFeature',
      spec: {
        type: 'extrude',
        profile: [7],
        extent: { type: 'symmetric', length: 3 },
        flip: false,
        start: { type: 'sketch' },
        draft: null,
        secondDraft: null,
        direction: null,
        result: { type: 'solid', operation: { type: 'newBody' } },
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
    expect(mode.kind === 'editFeature' && mode.draft.spec).toMatchObject({ profile: [1007] });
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

  it('asks for finer meshes while the surfaces are judged, and keeps those shown after it', async () => {
    const { app, transport } = await startedWithTimers();
    app.actions.setPixelSize(0.3);
    await rest();
    app.actions.setJudging(true);
    app.actions.setJudging(true);
    await rest();
    app.actions.setJudging(false);
    await rest();
    expect(transport.requestsOf('refresh').map((body) => body.quality)).toEqual([
      fineQuality(0.3),
      fineQuality(0.3, true),
    ]);
    await app.actions.undo();
    expect(transport.requestsOf('undo')).toEqual([{ type: 'undo', quality: fineQuality(0.3, true) }]);
  });

  it('previews finer while a value is dragged and the surfaces are judged', async () => {
    const { app, transport } = await startedWithTimers();
    app.actions.setPixelSize(0.3);
    app.actions.setJudging(true);
    await rest();
    app.actions.beginFeature(extrusion(1), null, true);
    await vi.advanceTimersByTimeAsync(0);
    app.actions.setDragging(true);
    app.actions.updateDraft(extrusion(2), true);
    await vi.advanceTimersByTimeAsync(0);
    expect(transport.requestsOf('preview').at(-1)?.quality).toEqual(dragQuality(0.3, true));
  });

  it('asks again for the quality of a refresh the kernel stopped', async () => {
    const { app, transport, kernel } = await startedWithTimers();
    transport.stopsInPlace = true;
    transport.setScript((request) =>
      request.body.type === 'refresh' && transport.requestsOf('refresh').length === 1
        ? { kind: 'hold', answer: kernel.answer(request) }
        : kernel.answer(request),
    );
    app.actions.setPixelSize(0.3);
    await rest();
    app.actions.cancel();
    await vi.advanceTimersByTimeAsync(0);
    // The same step of the ladder: asked again, as the stopped refresh left the views as they were.
    app.actions.setPixelSize(0.29);
    await rest();
    expect(transport.requestsOf('refresh').map((body) => body.quality)).toEqual([fineQuality(0.3), fineQuality(0.29)]);
    expect(fineQuality(0.29)).toEqual(fineQuality(0.3));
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

/** The part the autosave keeps with the label of `document`. */
function keptWith(content: string, document: PartDocument): KeptPart {
  return { content, label: documentLabel(document) };
}

/** What the user was told. */
function messages(app: App) {
  return app.store.getState().notices.map((notice) => notice.message);
}

/**
 * Where the translation of the part `part` of a file of the earlier application stopped (none: the part of the file
 * itself): at its third feature, "Groove", which this kernel has no counterpart for, with one feature behind it.
 */
function stoppedIn(part: string | null): TranslationStopView {
  return {
    part,
    label: 'Groove',
    cause: { code: 'Translation.Unsupported', objects: [], numbers: [3, 1], position: null },
    detail: 'F3 of 4: the feature type pipeCut',
  };
}

describe('documents', () => {
  const BRACKET: PartDocument = { name: 'Bracket', stored: true };

  /** A library that can neither be read nor written. */
  const BROKEN: PartLibrary = {
    list: () => Promise.resolve(null),
    load: () => Promise.resolve(null),
    store: () => Promise.resolve('failed'),
    rename: () => Promise.resolve('failed'),
    remove: () => Promise.resolve(false),
  };

  it('starts unnamed when nothing is kept', async () => {
    const { app } = await started();
    expect(app.store.getState().document).toEqual(UNNAMED);
  });

  it('starts with the document kept with the autosaved part, before the kernel answered', async () => {
    const app = createApp({
      transport: new ScriptedTransport(new FakeKernel().answer),
      storage: new MemoryAutosave(keptWith('kept', BRACKET)),
      library: memoryLibrary(() => 0),
      fonts: memoryFonts(),
      now: () => 0,
      specNames: REGION_NAMES,
      specNumbers: () => [],
      earlier: null,
    });
    expect(app.store.getState().document).toEqual(BRACKET);
    await app.actions.start();
    expect(app.store.getState().document).toEqual(BRACKET);
  });

  it('starts unnamed when the kept part does not open', async () => {
    const kernel = new FakeKernel();
    kernel.opensParts = false;
    const { app } = await started(kernel, keptWith('broken', BRACKET));
    expect(app.store.getState().document).toEqual(UNNAMED);
  });

  it('stores the part under a name, which becomes its name, and keeps the document with the autosave', async () => {
    const { app, library, storage } = await started();
    expect(await app.actions.storePart('Bracket', false)).toBe('stored');
    await settle();
    expect(app.store.getState().document).toEqual(BRACKET);
    expect(await library.load('Bracket')).toBe('part with 0');
    expect(storage.kept).toEqual(keptWith('part with 0', BRACKET));
    expect(messages(app)).toEqual([{ kind: 'stored', name: 'Bracket' }]);
  });

  it('asks before it replaces another part of the name, and replaces its own without asking', async () => {
    let time = 0;
    const { app, library } = await started(
      new FakeKernel(),
      null,
      memoryLibrary(() => time),
    );
    await library.store('Gear', 'other', false);
    expect(await app.actions.storePart('Gear', false)).toBe('taken');
    expect(app.store.getState().document).toEqual(UNNAMED);
    expect(await library.load('Gear')).toBe('other');
    expect(await app.actions.storePart('Gear', true)).toBe('stored');
    expect(await library.load('Gear')).toBe('part with 0');
    time = 5;
    expect(await app.actions.storePart('Gear', false)).toBe('stored');
    expect(await library.list()).toEqual([{ name: 'Gear', saved: 5 }]);
  });

  it('keeps the entry of the name a part was stored under when it is stored under another', async () => {
    const { app, library } = await started();
    await app.actions.storePart('Bracket', false);
    expect(await app.actions.storePart('Bracket 2', false)).toBe('stored');
    expect((await library.list())?.map((entry) => entry.name)).toEqual(['Bracket', 'Bracket 2']);
    expect(app.store.getState().document).toEqual({ name: 'Bracket 2', stored: true });
  });

  it('renames a part the library does not hold without the library, also to the name of a stored part', async () => {
    const { app, library, storage } = await started();
    await library.store('Gear', 'other', false);
    expect(await app.actions.rename('Gear', false)).toBe('renamed');
    expect(app.store.getState().document).toEqual({ name: 'Gear', stored: false });
    expect(await library.load('Gear')).toBe('other');
    await settle();
    expect(storage.kept).toEqual(keptWith('part with 0', { name: 'Gear', stored: false }));
  });

  it('renames a stored part with its entry, and asks before it replaces another entry', async () => {
    const { app, library, storage } = await started();
    await app.actions.storePart('Bracket', false);
    await library.store('Gear', 'other', false);
    expect(await app.actions.rename('Gear', false)).toBe('taken');
    expect(app.store.getState().document).toEqual(BRACKET);
    expect(await app.actions.rename('Gear', true)).toBe('renamed');
    expect(app.store.getState().document).toEqual({ name: 'Gear', stored: true });
    expect((await library.list())?.map((entry) => entry.name)).toEqual(['Gear']);
    expect(await library.load('Gear')).toBe('part with 0');
    await settle();
    expect(storage.kept).toEqual(keptWith('part with 0', { name: 'Gear', stored: true }));
  });

  it('renames a part whose entry is gone, which is then no longer stored', async () => {
    const { app, library } = await started();
    await app.actions.storePart('Bracket', false);
    await library.remove('Bracket');
    expect(await app.actions.rename('Gear', false)).toBe('renamed');
    expect(app.store.getState().document).toEqual({ name: 'Gear', stored: false });
    expect(await library.list()).toEqual([]);
  });

  it('tells where the translation of a file of the earlier application ended, once per part that stopped', async () => {
    const { app, kernel } = await started();
    kernel.translated = { stops: [stoppedIn(null), stoppedIn('Bracket')], notes: ['a variable left out'] };
    await app.actions.openPart('a part of the earlier application', 'Gear');
    expect(messages(app)).toEqual([
      { kind: 'translationStopped', stop: stoppedIn(null) },
      { kind: 'translationStopped', stop: stoppedIn('Bracket') },
      { kind: 'opened' },
    ]);
    // A translation that took every feature is told by the opening alone; its notes are for developers.
    for (const notice of app.store.getState().notices) {
      app.actions.dismissNotice(notice.id);
    }
    kernel.translated = { stops: [], notes: ['a variable left out'] };
    await app.actions.openPart('another part of the earlier application', 'Gear');
    expect(messages(app)).toEqual([{ kind: 'opened' }]);
  });

  it('opens a stored part with its name, and keeps the document with it in the autosave', async () => {
    const { app, library, storage, transport } = await started();
    await library.store('Gear', 'gear', false);
    await app.actions.openStored('Gear');
    expect(transport.requestsOf('openPart')).toEqual([{ type: 'openPart', content: 'gear', quality: null }]);
    expect(app.store.getState().document).toEqual({ name: 'Gear', stored: true });
    expect(messages(app)).toEqual([{ kind: 'opened' }]);
    await settle();
    expect(storage.kept).toEqual(keptWith('part with 0', { name: 'Gear', stored: true }));
  });

  it('tells the user when the library cannot give the part, and keeps the part', async () => {
    const { app, transport } = await started();
    await app.actions.storePart('Bracket', false);
    await app.actions.openStored('Gear');
    expect(transport.requestsOf('openPart')).toEqual([]);
    expect(app.store.getState().document).toEqual(BRACKET);
    expect(messages(app)).toContainEqual({ kind: 'libraryFailed', operation: 'read' });
  });

  it('keeps the document when the kernel does not open the stored part', async () => {
    const kernel = new FakeKernel();
    const { app, library } = await started(kernel);
    await app.actions.storePart('Bracket', false);
    await library.store('Gear', 'broken', false);
    kernel.opensParts = false;
    await app.actions.openStored('Gear');
    expect(app.store.getState().document).toEqual(BRACKET);
    // What is wrong is the content, not what the application asked.
    expect(messages(app).at(-1)).toEqual({ kind: 'notOpened' });
  });

  it('opens a file with its name, not stored, and starts a new part unnamed', async () => {
    const { app } = await started();
    await app.actions.storePart('Bracket', false);
    await app.actions.openPart('gear', 'gear');
    expect(app.store.getState().document).toEqual({ name: 'gear', stored: false });
    await app.actions.newPart();
    expect(app.store.getState().document).toEqual(UNNAMED);
    await app.actions.rename('Bracket', false);
    await app.actions.openPart('gear', null);
    expect(app.store.getState().document).toEqual(UNNAMED);
  });

  it('removes an entry, and the part stored under it is no longer stored', async () => {
    const { app, library } = await started();
    await app.actions.storePart('Bracket', false);
    await library.store('Gear', 'other', false);
    expect(await app.actions.removeStored('Gear')).toBe(true);
    expect(app.store.getState().document).toEqual(BRACKET);
    expect(await app.actions.removeStored('Bracket')).toBe(true);
    expect(app.store.getState().document).toEqual({ name: 'Bracket', stored: false });
    expect(await app.actions.listStored()).toEqual([]);
  });

  it('lists the stored parts, the newest first', async () => {
    let time = 0;
    const library = memoryLibrary(() => time);
    const { app } = await started(new FakeKernel(), null, library);
    await library.store('A', 'a', false);
    time = 2;
    await library.store('B', 'b', false);
    expect(await app.actions.listStored()).toEqual([
      { name: 'B', saved: 2 },
      { name: 'A', saved: 0 },
    ]);
  });

  it('tells the user when the library cannot be read or written, and keeps the document', async () => {
    const { app } = await started(new FakeKernel(), keptWith('kept', BRACKET), BROKEN);
    expect(await app.actions.listStored()).toBeNull();
    expect(await app.actions.storePart('Bracket', false)).toBe('failed');
    expect(await app.actions.rename('Gear', false)).toBe('failed');
    expect(await app.actions.removeStored('Bracket')).toBe(false);
    expect(app.store.getState().document).toEqual(BRACKET);
    expect(messages(app)).toEqual([
      { kind: 'libraryFailed', operation: 'read' },
      { kind: 'libraryFailed', operation: 'write' },
    ]);
  });

  it('does not give the document to a part that replaced the one it stored', async () => {
    const memory = memoryLibrary(() => 0);
    const gate = { open: (): void => undefined };
    const opened = new Promise<void>((resolve) => {
      gate.open = resolve;
    });
    const held: PartLibrary = {
      ...memory,
      async store(name, content, replace) {
        await opened;
        return memory.store(name, content, replace);
      },
    };
    const { app } = await started(new FakeKernel(), null, held);
    const storing = app.actions.storePart('Bracket', false);
    await settle();
    await app.actions.newPart();
    gate.open();
    expect(await storing).toBe('stored');
    expect(app.store.getState().document).toEqual(UNNAMED);
    expect(await memory.load('Bracket')).toBe('part with 0');
  });

  it('runs the flows of the library one after the other, each on the document the last left', async () => {
    const { app, library } = await started();
    const storing = app.actions.storePart('Bracket', false);
    const renaming = app.actions.rename('Gear', false);
    expect(await storing).toBe('stored');
    expect(await renaming).toBe('renamed');
    expect(app.store.getState().document).toEqual({ name: 'Gear', stored: true });
    expect((await library.list())?.map((entry) => entry.name)).toEqual(['Gear']);
  });

  it('refuses a name with white space around it, and none', async () => {
    const { app } = await started();
    expect(() => app.actions.storePart(' Bracket', false)).toThrow(/no part name/);
    expect(() => app.actions.rename('', false)).toThrow(/no part name/);
    expect(() => app.actions.openPart('gear', 'gear ')).toThrow(/no part name/);
  });
});

/** A font as the application has it. */
function font(name: string): Font {
  return { name, label: name, data: 'Zm9v' };
}

describe('fonts', () => {
  it('gives the session the fonts before it opens the kept part', async () => {
    const { app, transport } = await started(new FakeKernel(), 'kept', undefined, memoryFonts([font('A'), font('B')]));
    expect(transport.requests.slice(0, 4).map(({ body }) => body.type)).toEqual([
      'hello',
      'addFont',
      'addFont',
      'openPart',
    ]);
    expect(app.store.getState().fonts).toEqual([font('A'), font('B')]);
  });

  it('opens a part the user opens as soon as the connection is ready after the kept one, however long the fonts take', async () => {
    const slow: FontLibrary = {
      list: async () => {
        await new Promise((resolve) => setTimeout(resolve));
        return [font('A')];
      },
      keep: () => Promise.resolve(true),
    };
    const transport = new ScriptedTransport(new FakeKernel().answer);
    const app = createApp({
      transport,
      storage: null,
      library: memoryLibrary(() => 0),
      fonts: slow,
      now: () => 0,
      specNames: REGION_NAMES,
      specNumbers: () => [],
      earlier: null,
    });
    const opened = new Promise<unknown>((resolve) => {
      const unsubscribe = app.store.subscribe(({ connection }) => {
        if (connection.status === 'ready') {
          unsubscribe();
          // After whatever runs at once when the connection is ready.
          setTimeout(() => resolve(app.actions.openPart('mine', null)));
        }
      });
    });
    await app.actions.start();
    await opened;
    expect(transport.requests.slice(0, 4).map(({ body }) => body.type)).toEqual([
      'hello',
      'addFont',
      'newPart',
      'openPart',
    ]);
  });

  it('takes a font the user loads, keeps it, and lists it once', async () => {
    const fonts = memoryFonts([font('A')]);
    const { app, transport } = await started(new FakeKernel(), null, undefined, fonts);
    expect(await app.actions.addFont(font('B'))).toBe(true);
    expect(await app.actions.addFont(font('B'))).toBe(true);
    expect(transport.requestsOf('addFont').at(-1)).toEqual({ type: 'addFont', name: 'B', data: 'Zm9v' });
    expect(app.store.getState().fonts).toEqual([font('A'), font('B')]);
    expect(await fonts.list()).toEqual([font('A'), font('B')]);
  });

  it('drops a font the kernel refuses, and tells the user why', async () => {
    const kernel = new FakeKernel();
    const error = { code: 'Font.Malformed', objects: [], numbers: [], position: null };
    const take = kernel.answer;
    kernel.answer = (request) =>
      request.body.type === 'addFont' ? { kind: 'failed', error: { type: 'refused', error } } : take(request);
    const { app } = await started(kernel);
    expect(await app.actions.addFont(font('B'))).toBe(false);
    expect(app.store.getState().fonts).toEqual([]);
    expect(app.store.getState().notices.map(({ message }) => message.kind)).toEqual(['requestFailed']);
  });

  it('tells the user that a font is available for this session only', async () => {
    const full: FontLibrary = { list: () => Promise.resolve([]), keep: () => Promise.resolve(false) };
    const { app } = await started(new FakeKernel(), null, undefined, full);
    expect(await app.actions.addFont(font('B'))).toBe(true);
    expect(app.store.getState().fonts).toEqual([font('B')]);
    expect(app.store.getState().notices.map(({ message }) => message.kind)).toEqual(['fontNotKept']);
  });
});
