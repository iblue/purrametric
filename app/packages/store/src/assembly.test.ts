import { type ScriptedAnswer, ScriptedTransport, settle } from '@purrametric/kernel-client/testing';
import {
  type AssemblyRequest,
  type AssemblyView,
  EMPTY_VIEW,
  EMPTY_VIEWS,
  type FaceMesh,
  type InterferenceRegionView,
  type ModelView,
  type OccurrenceView,
  type PartView,
  PROTOCOL_VERSION,
  type Request,
  type Revived,
  type SketchView,
} from '@purrametric/protocol';
import { describe, expect, it } from 'vitest';

import { createApp } from './app-store';
import {
  assemblyChange,
  composeAssembly,
  contentHash,
  definitionOf,
  modelAssembly,
  occurrenceAt,
  placedOf,
  rootComponent,
  sameMateReference,
  samePath,
  shownOccurrences,
  topOccurrences,
  withPlaced,
} from './assembly';
import { memoryFonts } from './fonts';
import { REGION_NAMES } from './held.fixture';
import { outsideObjects } from './outside';
import { memoryLibrary } from './part-library';
import { canRedoDocument, canUndoDocument, documentReady, openDocumentKind } from './selectors';

/** A face mesh without triangles; the store looks only at its name. */
function mesh(face: number): FaceMesh {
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
    edges: [],
    vertices: [],
  };
}

/** The mesh of `mesh` as the store holds it, its buffers revived. */
function revivedMesh(face: number): Revived<FaceMesh> {
  return {
    face,
    body: 1,
    planar: true,
    feature: null,
    positions: new Float32Array(),
    normals: new Float32Array(),
    sideNormals: new Float32Array(),
    triangles: new Uint32Array(),
    edges: [],
    vertices: [],
  };
}

/** The change `view` as the store holds it, its buffers revived. */
function revived(faces: readonly number[], reset: boolean): Revived<ModelView> {
  return {
    kind: 'Main',
    reset,
    bodies: [],
    faces: faces.map(revivedMesh),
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

/** A change of the main view of a definition that sends `faces`, resetting it if `reset`. */
function view(faces: readonly number[], reset: boolean): ModelView {
  return {
    kind: 'Main',
    reset,
    bodies: [],
    faces: faces.map(mesh),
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

/** An occurrence of definition 1 at the path `path`. */
function occurrence(path: number[]): OccurrenceView {
  return {
    path,
    definition: 1,
    pose: { origin: [0, 0, 0], x: [1, 0, 0], y: [0, 1, 0], z: [0, 0, 1] },
    origin: { type: 'component', instance: 1 },
    fixed: false,
    state: null,
    suppressed: false,
    hidden: false,
    look: null,
    bodies: [],
  };
}

/** An assembly of the definitions `definitions` (ids) with `occurrences`, edited in context at `editing` if given. */
function assembly(definitions: number[], occurrences: OccurrenceView[] = [], editing: number[] | null = null) {
  const shown: AssemblyView = {
    root: 0,
    definitions: definitions.map((id) => ({
      id,
      label: `D${id}`,
      kind: { type: 'part' },
      source: null,
      failure: null,
    })),
    occurrences,
    patterns: [],
    mirrors: [],
    mates: [],
    explodes: [],
    exploded: null,
    problems: [],
    editing: editing === null ? null : { path: editing, definition: 1 },
    canUndo: false,
    canRedo: false,
  };
  return shown;
}

/** The occurrences of the assembly of the tests as a drag or a preview places them: component 5 moved along z. */
const MOVED: readonly OccurrenceView[] = [
  { ...occurrence([5]), pose: { origin: [0, 0, 7], x: [1, 0, 0], y: [0, 1, 0], z: [0, 0, 1] } },
  occurrence([6]),
];

const PART: PartView = {
  features: [],
  rollback: 0,
  canUndo: false,
  canRedo: false,
  variables: [],
  appearance: { part: null, features: [], faces: [] },
};

describe('the assembly of a reply', () => {
  it('is that of an assembly reply, or the assembly around a part edited in context', () => {
    const shown = assembly([1]);
    expect(assemblyChange({ type: 'assembly', assembly: shown, meshes: [], translated: null })).toEqual({
      view: shown,
      meshes: [],
    });
    const around = { assembly: shown, meshes: [] };
    expect(assemblyChange({ type: 'part', part: PART, views: [], around, translated: null })).toEqual({
      view: shown,
      meshes: [],
    });
    expect(assemblyChange({ type: 'part', part: PART, views: [], around: null, translated: null })).toBeNull();
    expect(assemblyChange({ type: 'sketchClosed', part: null, views: [], around: null })).toBeNull();
    expect(assemblyChange({ type: 'partFile', content: '' })).toBeNull();
  });

  it('composes the meshes of each definition with their changes and drops those of definitions gone', () => {
    const first = composeAssembly(null, {
      view: assembly([1, 2]),
      meshes: [
        { definition: 1, view: revived([10, 11], true) },
        { definition: 2, view: revived([20], true) },
      ],
    });
    expect([...(first.meshes.get(1)?.faces.keys() ?? [])]).toEqual([10, 11]);
    const second = composeAssembly(first, {
      view: assembly([1]),
      meshes: [{ definition: 1, view: { ...revived([12], false), removedFaces: [10] } }],
    });
    expect([...(second.meshes.get(1)?.faces.keys() ?? [])]).toEqual([11, 12]);
    expect(second.meshes.has(2)).toBe(false);
    // A definition without a change keeps its meshes.
    const third = composeAssembly(second, { view: assembly([1]), meshes: [] });
    expect(third.meshes.get(1)).toBe(second.meshes.get(1));
    expect(composeAssembly(null, { view: assembly([3]), meshes: [] }).meshes.get(3) ?? EMPTY_VIEW).toBe(EMPTY_VIEW);
  });
});

describe('the occurrences of an assembly', () => {
  it('are the components of the root at their first name, and paths are equal name by name', () => {
    const shown = assembly([1], [occurrence([5]), occurrence([5, 7]), occurrence([6])]);
    expect(topOccurrences(shown).map(rootComponent)).toEqual([5, 6]);
    expect(rootComponent(occurrence([5, 7]))).toBe(5);
    expect(samePath([5, 7], [5, 7])).toBe(true);
    expect(samePath([5, 7], [5])).toBe(false);
    expect(samePath([5, 7], [5, 8])).toBe(false);
  });

  it('are referred to by mates, the same reference by the same object, occurrence or base object', () => {
    const face = { type: 'on', source: { path: [5, 7], reference: 3 } } as const;
    const whole = { type: 'on', source: { path: [5, 7], reference: null } } as const;
    const axis = { type: 'base', path: [5], base: { type: 'axis', axis: 'X' } } as const;
    const top = { type: 'assembly', base: { type: 'plane', plane: 'Top' } } as const;
    const origin = { type: 'assembly', base: { type: 'origin' } } as const;
    for (const reference of [face, whole, axis, top, origin]) {
      expect(sameMateReference(reference, structuredClone(reference))).toBe(true);
    }
    expect(sameMateReference(face, whole)).toBe(false);
    expect(sameMateReference(face, { type: 'on', source: { path: [5], reference: 3 } })).toBe(false);
    expect(sameMateReference(axis, { ...axis, base: { type: 'axis', axis: 'Y' } })).toBe(false);
    expect(sameMateReference(axis, { ...axis, path: [6] })).toBe(false);
    expect(sameMateReference(top, { type: 'assembly', base: { type: 'plane', plane: 'Front' } })).toBe(false);
    expect(sameMateReference(top, origin)).toBe(false);
    expect(sameMateReference(origin, { type: 'base', path: [5], base: { type: 'origin' } })).toBe(false);
  });

  it('are found by their path, and their definitions by their id, none where the view has none', () => {
    const shown = assembly([1], [occurrence([5]), occurrence([5, 7])]);
    expect(occurrenceAt(shown, [5, 7])?.path).toEqual([5, 7]);
    expect(occurrenceAt(shown, [7])).toBeNull();
    expect(definitionOf(shown, 1)?.id).toBe(1);
    expect(definitionOf(shown, 9)).toBeNull();
  });

  it('are the model while no part of the assembly is edited in context', () => {
    const held = { view: assembly([1], [occurrence([5])]), meshes: new Map(), placed: null };
    expect(modelAssembly(held)).toBe(held);
    expect(modelAssembly({ ...held, view: assembly([1], [occurrence([5])], [5]) })).toBeNull();
    expect(modelAssembly(null)).toBeNull();
  });
});

describe('contentHash', () => {
  it('is FNV-1a of 64 bits over the UTF-8 bytes, in 16 hexadecimal digits', () => {
    expect(contentHash('')).toBe('cbf29ce484222325');
    expect(contentHash('a')).toBe('af63dc4c8601ec8c');
    expect(contentHash('ä')).not.toBe(contentHash('a'));
  });
});

/** The answer of the assembly kernel to an assembly request: `shown`, with a part edited in context as `PART`. */
function assemblyAnswer(request: AssemblyRequest, shown: { assembly: AssemblyView }): ScriptedAnswer {
  if (request.type === 'saveAssembly') {
    return { kind: 'ok', body: { type: 'assemblyFile', content: 'assembly' } };
  }
  if (request.type === 'bom') {
    return { kind: 'ok', body: { type: 'bom', rows: [{ level: 0, definition: 1, quantity: 2, volume: 8 }] } };
  }
  if (request.type === 'interference') {
    return { kind: 'ok', body: { type: 'assemblyInterference', interference: { solids: [SOLID], pairs: [] } } };
  }
  if (request.type === 'interferenceRegion') {
    return JSON.stringify(request.a) === JSON.stringify(request.b)
      ? { kind: 'failed', error: { type: 'badRequest', detail: 'one solid twice' } }
      : { kind: 'ok', body: { type: 'interferenceRegion', region: NO_REGION }, buffers: new Uint8Array() };
  }
  if (request.type === 'editInContext') {
    shown.assembly = { ...shown.assembly, editing: { path: request.path, definition: 1 } };
    const around = { assembly: shown.assembly, meshes: [{ definition: 1, view: view([40], true) }] };
    return { kind: 'ok', body: { type: 'part', part: PART, views: [view([30], true)], around, translated: null } };
  }
  if (request.type === 'exitInContext') {
    shown.assembly = { ...shown.assembly, editing: null };
    return { kind: 'ok', body: { type: 'assembly', assembly: shown.assembly, meshes: [], translated: null } };
  }
  if (request.type === 'drag' || request.type === 'previewMate') {
    return { kind: 'ok', body: { type: 'placed', occurrences: [...MOVED], mates: [] } };
  }
  if (request.type === 'mateKinds') {
    return JSON.stringify(request.a) === JSON.stringify(request.b)
      ? { kind: 'failed', error: { type: 'refused', error: SAME_OCCURRENCE } }
      : { kind: 'ok', body: { type: 'mateKinds', kinds: ['coincident', 'lock'], first: 'coincident' } };
  }
  const meshes = [{ definition: 1, view: view([40], true) }];
  return { kind: 'ok', body: { type: 'assembly', assembly: shown.assembly, meshes, translated: null } };
}

/** A solid of an occurrence: the body 6 of the component 5. */
const SOLID = { path: [5], body: 6 };

/** A region without faces, curves or points, as the kernel sends it: its points an empty buffer. */
const NO_REGION: InterferenceRegionView = {
  shared: [],
  areas: [],
  curves: [],
  points: { $buffer: 'f32', offset: 0, len: 0 },
};

/** The refusal of a mate between two references on one component. */
const SAME_OCCURRENCE = { code: 'Mate.SameOccurrence', objects: [], numbers: [], position: null };

/** A reference on the face 1 of the occurrence at `path`. */
const faceOn = (path: number[]) => ({ type: 'on', source: { path, reference: 1 } }) as const;

/** An empty sketch, the feature 3 of the part. */
const SKETCH: SketchView = {
  feature: 3,
  space: 'planar',
  frame: { origin: [0, 0, 0], x: [1, 0, 0], y: [0, 1, 0], z: [0, 0, 1] },
  points: [],
  origin: 50,
  entities: [],
  constraints: [],
  regions: [],
  created: [],
  previewed: [],
  derivations: [],
  patterns: [],
  surface: null,
  revision: 0,
  canUndo: false,
  canRedo: false,
};

/** A kernel that answers a part's requests with an empty part and an assembly's with `shown`. */
function kernel(shown: { assembly: AssemblyView }) {
  return (request: Request): ScriptedAnswer => {
    const { body } = request;
    if (body.type === 'hello') {
      return { kind: 'ok', body: { type: 'hello', version: PROTOCOL_VERSION, build: 'fake', basePlanes: [] } };
    }
    if (body.type === 'newPart' || body.type === 'openPart') {
      return {
        kind: 'ok',
        body: { type: 'part', part: PART, views: [view([1], true)], around: null, translated: null },
      };
    }
    if (body.type === 'savePart') {
      return { kind: 'ok', body: { type: 'partFile', content: 'part' } };
    }
    if (body.type === 'assembly') {
      return assemblyAnswer(body.request, shown);
    }
    if (body.type === 'openSketch') {
      return { kind: 'ok', body: { type: 'sketch', sketch: SKETCH, views: [view([1], true)] } };
    }
    if (body.type === 'snapPoints') {
      return { kind: 'ok', body: { type: 'snapPoints', points: [], images: [] } };
    }
    if (body.type === 'sketchSurroundings') {
      // The component 6 offers its face 40 by the name 600, every other nothing the kernel could name.
      return body.path.join() === '6'
        ? { kind: 'ok', body: { type: 'sketchSurroundings', objects: [{ object: 40, known: 600 }] } }
        : { kind: 'failed', error: { type: 'badRequest', detail: 'no such component' } };
    }
    return { kind: 'failed', error: { type: 'unsupported', code: body.type } };
  };
}

/** A started store on the assembly kernel. */
async function started() {
  const shown = { assembly: assembly([1], [occurrence([5]), occurrence([6])]) };
  const transport = new ScriptedTransport(kernel(shown));
  let clock = 0;
  const app = createApp({
    transport,
    storage: null,
    library: memoryLibrary(() => 0),
    fonts: memoryFonts(),
    now: () => clock++,
    specNames: REGION_NAMES,
    specNumbers: () => [],
    earlier: null,
  });
  await app.actions.start();
  return { app, transport, shown };
}

describe('an assembly in the store', () => {
  it('replaces the part with a new assembly and composes its definitions', async () => {
    const { app } = await started();
    expect(app.store.getState().part).not.toBeNull();
    await app.actions.newAssembly('Frame');
    const state = app.store.getState();
    expect(state.assembly?.view.occurrences).toHaveLength(2);
    expect([...(state.assembly?.meshes.get(1)?.faces.keys() ?? [])]).toEqual([40]);
    expect(state.part).toBeNull();
    expect(state.views).toBe(EMPTY_VIEWS);
  });

  it('shows the part edited in context with the assembly around it, and drops it when the edit ends', async () => {
    const { app } = await started();
    await app.actions.newAssembly('Frame');
    app.actions.select([5]);
    expect(await app.actions.assemblyRequest({ type: 'editInContext', path: [5], quality: null })).toBe(true);
    let state = app.store.getState();
    expect(state.part).toEqual(PART);
    expect([...state.views.Main.faces.keys()]).toEqual([30]);
    expect(state.assembly?.view.editing?.path).toEqual([5]);
    expect(state.selection).toEqual([]);
    expect(await app.actions.assemblyRequest({ type: 'exitInContext', quality: null })).toBe(true);
    state = app.store.getState();
    expect(state.part).toBeNull();
    expect(state.views).toBe(EMPTY_VIEWS);
    expect(state.assembly?.view.editing).toBeNull();
  });

  it('has the open sketch know a component around once, and forgets it with the sketch', async () => {
    const { app, transport } = await started();
    await app.actions.newAssembly('Frame');
    await app.actions.assemblyRequest({ type: 'editInContext', path: [5], quality: null });
    expect(await app.actions.meetNeighbour([6]), 'no sketch is open').toBe(false);
    await app.actions.openSketch(3);
    expect(app.store.getState().sketch?.feature).toBe(3);
    // Asked twice at once and once more after, the kernel is asked once.
    const met = await Promise.all([app.actions.meetNeighbour([6]), app.actions.meetNeighbour([6])]);
    expect([...met, await app.actions.meetNeighbour([6])]).toEqual([true, true, true]);
    expect(transport.requestsOf('sketchSurroundings')).toHaveLength(1);
    expect(app.store.getState().neighbours).toEqual([{ occurrence: occurrence([6]), known: new Map([[40, 600]]) }]);
    expect(outsideObjects(app.store.getState()).has(600)).toBe(true);
    // The points to snap to are asked for with the components known.
    await app.actions.snapPoints(null);
    expect(transport.requestsOf('snapPoints').at(-1)).toMatchObject({ around: [[6]] });
    // A refusal is no message, and a component that is not there no question.
    expect(await app.actions.meetNeighbour([5])).toBe(false);
    expect(await app.actions.meetNeighbour([99])).toBe(false);
    expect(transport.requestsOf('sketchSurroundings')).toHaveLength(2);
    expect(app.store.getState().notices).toEqual([]);
    await app.actions.openSketch(3);
    expect(app.store.getState().neighbours).toEqual([]);
    await app.actions.meetNeighbour([6]);
    expect(transport.requestsOf('sketchSurroundings')).toHaveLength(3);
  });

  it('is the open document: ready, of its kind, with the history of the part edited in context while one is', async () => {
    const { app } = await started();
    expect([documentReady(app.store.getState()), openDocumentKind(app.store.getState())]).toEqual([true, 'part']);
    await app.actions.newAssembly('Frame');
    let state = app.store.getState();
    expect([documentReady(state), openDocumentKind(state)]).toEqual([true, 'assembly']);
    const held = state.assembly?.view;
    if (held === undefined) {
      throw new Error('a new assembly is held');
    }
    app.store.setState({ assembly: { view: { ...held, canUndo: true }, meshes: new Map(), placed: null } });
    expect([canUndoDocument(app.store.getState()), canRedoDocument(app.store.getState())]).toEqual([true, false]);
    app.actions.select([5]);
    await app.actions.assemblyRequest({ type: 'editInContext', path: [5], quality: null });
    state = app.store.getState();
    expect([documentReady(state), openDocumentKind(state)]).toEqual([true, 'assembly']);
    const around = state.assembly;
    if (around === null) {
      throw new Error('the assembly is held around the part edited in context');
    }
    // The assembly has a step to undo, the part edited in it none: the history is that of the part.
    app.store.setState({ assembly: { ...around, view: { ...around.view, canUndo: true } } });
    state = app.store.getState();
    expect([PART.canUndo, PART.canRedo]).toEqual([false, false]);
    expect([canUndoDocument(state), canRedoDocument(state)]).toEqual([false, false]);
    expect(documentReady({ ...state, part: null, assembly: null })).toBe(false);
  });

  it('asks which kinds a pair of references supports, and leaves a refusal to the caller', async () => {
    const { app } = await started();
    await app.actions.newAssembly('Frame');
    const before = app.store.getState();
    expect(await app.actions.mateKinds(faceOn([5]), faceOn([6]))).toEqual({
      type: 'mateKinds',
      kinds: ['coincident', 'lock'],
      first: 'coincident',
    });
    expect(await app.actions.mateKinds(faceOn([5]), faceOn([5]))).toBeNull();
    // Nothing changes, and the refusal is not told.
    const after = app.store.getState();
    expect([after.assembly, after.mode, after.notices]).toEqual([before.assembly, before.mode, before.notices]);
  });

  it('checks the interference of occurrences and asks the region of a pair, changing nothing', async () => {
    const { app, transport } = await started();
    await app.actions.newAssembly('Frame');
    const before = app.store.getState();
    const options = { contacts: true, subAssemblies: false, multiBody: true, hidden: false };
    expect(await app.actions.assemblyInterference([[5], [7, 8]], options)).toEqual({ solids: [SOLID], pairs: [] });
    const asked = transport.requestsOf('assembly').map((body) => body.request);
    expect(asked.at(-1)).toEqual({ type: 'interference', scope: [[5], [7, 8]], options });
    const region = await app.actions.assemblyInterferenceRegion(SOLID, { path: [7], body: 6 });
    expect(region).toEqual({ shared: [], areas: [], curves: [], points: new Float32Array() });
    // A refusal is told, and nothing else changes.
    expect(await app.actions.assemblyInterferenceRegion(SOLID, SOLID)).toBeNull();
    const after = app.store.getState();
    expect([after.assembly, after.mode]).toEqual([before.assembly, before.mode]);
    expect(after.notices).toHaveLength(before.notices.length + 1);
  });

  it('saves the assembly as an assembly, counts it, and gives way to a part that replaces it', async () => {
    const { app, transport } = await started();
    await app.actions.newAssembly('Frame');
    expect(await app.actions.saveDocument()).toBe('assembly');
    expect(await app.actions.bom('partsOnly')).toEqual([{ level: 0, definition: 1, quantity: 2, volume: 8 }]);
    await app.actions.newPart();
    await settle();
    expect(app.store.getState().assembly).toBeNull();
    expect(await app.actions.saveDocument()).toBe('part');
    // The store asks the meshes of a request at the quality of the views, whatever the request names.
    expect(transport.requestsOf('assembly').map((body) => body.request.type)).toContain('newAssembly');
  });

  it('takes back on Cancel what was changed for a page and on it, and keeps it when the page closes', async () => {
    const { app, transport } = await started();
    await app.actions.newAssembly('Frame');
    const undone = () => transport.requestsOf('undo').length;
    const move: Revived<AssemblyRequest> = {
      type: 'moveComponent',
      component: 5,
      motion: { type: 'translate', shift: [1, 0, 0] },
      quality: null,
    };
    // Two steps on the page, the second not answered yet, and a question that changes nothing.
    app.actions.openAssemblyPage({ kind: 'move', component: 5 });
    await app.actions.assemblyRequest(move);
    await app.actions.bom('partsOnly');
    const last = app.actions.assemblyRequest(move);
    await app.actions.cancelAssemblyPage();
    expect(await last).toBe(true);
    expect([app.store.getState().mode.kind, undone()]).toEqual(['model', 2]);
    // One made for the page before it opened, none on it; choosing something on the page counts nothing.
    app.actions.openAssemblyPage({ kind: 'move', component: null }, 1);
    app.actions.setAssemblyPage({ kind: 'move', component: 5 });
    await app.actions.cancelAssemblyPage();
    expect(undone()).toBe(3);
    app.actions.openAssemblyPage({ kind: 'move', component: 5 });
    await app.actions.assemblyRequest(move);
    app.actions.closeAssemblyPage();
    await app.actions.cancelAssemblyPage();
    expect(undone()).toBe(3);
  });

  it('shows the poses of a drag until the next change, those of a preview only while the page of a mate is open', async () => {
    const { app } = await started();
    await app.actions.newAssembly('Frame');
    const held = app.store.getState().assembly;
    if (held === null) {
      throw new Error('the store holds the assembly');
    }
    expect(shownOccurrences(held)).toBe(held.view.occurrences);
    const ray = { origin: [0, 0, 10], direction: [0, 0, -1] } as const;
    const drag: Revived<AssemblyRequest> = { type: 'drag', path: [5], grab: [0, 0, 0], ...ray };
    expect(await app.actions.placeRequest(drag, 'drag')).toBe(true);
    const dragged = app.store.getState().assembly;
    expect(dragged && shownOccurrences(dragged)).toEqual(MOVED);
    expect(dragged?.view).toBe(held.view);
    await app.actions.assemblyRequest({ type: 'endDrag', quality: null });
    expect(app.store.getState().assembly?.placed).toBeNull();
    // A preview that answers after its page closed shows nothing.
    const spec = {
      kind: { type: 'coincident' },
      a: { type: 'on', source: { path: [5], reference: 1 } },
      b: { type: 'on', source: { path: [6], reference: 1 } },
      alignment: null,
      side: null,
      limits: null,
    } as const;
    const preview: Revived<AssemblyRequest> = { type: 'previewMate', mate: null, spec };
    expect(await app.actions.placeRequest(preview, 'previewMate')).toBe(true);
    expect(app.store.getState().assembly?.placed).toBeNull();
    app.actions.openAssemblyPage({ kind: 'mate', target: null, draft: spec, offered: null });
    await app.actions.placeRequest(preview, 'previewMate');
    expect(app.store.getState().assembly?.placed).toEqual({ occurrences: MOVED, mates: [] });
    app.actions.closeAssemblyPage();
    expect(app.store.getState().assembly?.placed).toBeNull();
    expect(placedOf({ type: 'assembly', assembly: held.view, meshes: [], translated: null })).toBeNull();
    expect(withPlaced(held, null)).toEqual(held);
  });
});
