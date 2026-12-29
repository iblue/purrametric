// The flows of the open cage of the store against a kernel double: opening, edits with their differences, previews of a
// drag, undo and redo, finishing and cancelling, and the views of a cage that cannot be converted.
import { type ScriptedAnswer, ScriptedTransport, settle } from '@purrametric/kernel-client/testing';
import {
  type ErrorView,
  type FeatureView,
  type FrameView,
  type NameNode,
  type PartView,
  PROTOCOL_VERSION,
  type Request,
  type Revived,
  type SubdElement,
  type SubdOp,
  type SubdView,
} from '@purrametric/protocol';
import { describe, expect, it } from 'vitest';

import { type App, createApp } from './app-store';
import { memoryFonts } from './fonts';
import { memoryLibrary } from './part-library';
import { elementKey, type HeldSubd, selectedOfKind, shownSubd } from './subd';
import { cageView, encodedReply, subdView, TWO_QUADS, triangleMesh } from '@purrametric/protocol/testing';

/** The feature the kernel double inserts. */
const FEATURE = 10;

const face = (number: number): Revived<SubdElement> => ({ kind: 'face', number, image: 0 });
const vertex = (number: number): Revived<SubdElement> => ({ kind: 'vertex', number, image: 0 });

/** The frame the kernel double reports for any selection. */
const FRAME: FrameView = { origin: [1, 2, 3], x: [0, 1, 0], y: [-1, 0, 0], z: [0, 0, 1] };

/** The vertices the kernel double reports to move with any selection, and the share of each. */
const INFLUENCED = Uint32Array.from([1, 4]);
const INFLUENCES = Float32Array.from([1, 0.25]);

const PART_FEATURE = (faces: 'merged' | 'perCageFace'): FeatureView => ({
  name: FEATURE,
  spec: { type: 'subd', faces },
  suppressed: false,
  hidden: false,
  consumedBy: null,
  drivers: [],
  status: { type: 'ok' },
  warnings: [],
});

/** A kernel with a cage whose state it keeps: a history of the views it answers, as the session does. */
class CageKernel {
  features: FeatureView[] = [];
  faces: 'merged' | 'perCageFace' = 'merged';
  /** Whether the cage is open. */
  open = false;
  /** How many steps of the history there are behind the shown state. */
  undoable = 0;
  redoable = 0;
  /** The error the next conversion reports. */
  conversionError: SubdView['error'] = null;
  /** What the next edit or preview answers with, besides the flags; the first view of a cage if none. */
  next: Partial<Revived<SubdView>> | null = null;
  /** The selection the next edit leaves. */
  leaves: Revived<SubdElement>[] = [];
  /** Why the next operation is refused for the geometry of the model it takes, or none. */
  refuseModel: ErrorView | null = null;
  /** Why the next operation is refused, or none. */
  refuse: { readonly code: string; readonly elements: Revived<SubdElement>[] } | null = null;
  /** The matches the feature keeps, which every view lists. */
  matches: Revived<SubdView>['matches'] = [];
  /** The deviation the next answer to an edit or a preview reports. */
  deviation: number | null = null;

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

  view(extra: Partial<Revived<SubdView>> = {}): Revived<SubdView> {
    return {
      ...cageView(TWO_QUADS.points, TWO_QUADS.faces),
      feature: FEATURE,
      surface: [triangleMesh(7)],
      canUndo: this.undoable > 0,
      canRedo: this.redoable > 0,
      error: this.conversionError,
      matches: this.matches,
      ...extra,
    };
  }

  /** A view that lists nothing of the cage and its surface, but for what `extra` adds, with the flags of the history. */
  difference(extra: Partial<Revived<SubdView>> = {}): Revived<SubdView> {
    const { vertices, edges, faces } = subdView();
    return this.view({ reset: false, vertices, edges, faces, surface: [], ...extra });
  }

  /** The reply of a request on the cage with the view; the first view resets, the others are differences. */
  reply(view: Revived<SubdView>, selection: Revived<SubdElement>[] = []): ScriptedAnswer {
    const body = { type: 'subd' as const, subd: view, created: [], selection, deviation: this.deviation, views: [] };
    const { body: encoded, buffers } = encodedReply(body);
    return { kind: 'ok', body: encoded, buffers };
  }

  answer = (request: Request): ScriptedAnswer => {
    const { body } = request;
    if (body.type === 'hello') {
      return { kind: 'ok', body: { type: 'hello', version: PROTOCOL_VERSION, build: 'fake', basePlanes: [] } };
    }
    if (body.type === 'newPart' || body.type === 'openPart') {
      this.features = [];
      return { kind: 'ok', body: { type: 'part', part: this.part(), views: [], around: null, translated: null } };
    }
    if (body.type === 'edit') {
      if (body.edit.type === 'insert' && body.edit.spec.type === 'subd') {
        const names: NameNode[] = [{ id: FEATURE, body: { type: 'numbered', owner: null, kind: 'Subd', number: 1 } }];
        this.features = [PART_FEATURE(body.edit.spec.faces)];
        return {
          kind: 'ok',
          body: { type: 'part', part: this.part(), views: [], around: null, translated: null },
          names,
        };
      }
      if (body.edit.type === 'replace' && body.edit.spec.type === 'subd') {
        this.features = [PART_FEATURE(body.edit.spec.faces)];
        this.faces = body.edit.spec.faces;
      }
      return { kind: 'ok', body: { type: 'part', part: this.part(), views: [], around: null, translated: null } };
    }
    if (body.type === 'resync') {
      return { kind: 'ok', body: { type: 'resynced', names: body.names } };
    }
    if (body.type === 'openSubd') {
      this.open = true;
      return this.reply(this.view({ reset: true }));
    }
    if (body.type === 'editSubd' || body.type === 'replaceSubdEdit' || body.type === 'previewSubd') {
      if (this.refuseModel !== null) {
        return { kind: 'failed', error: { type: 'refused', error: this.refuseModel } };
      }
      if (this.refuse !== null) {
        const { code, elements } = this.refuse;
        return { kind: 'failed', error: { type: 'subd', error: { code, elements, names: [], numbers: [] } } };
      }
      if (body.type === 'editSubd') {
        this.undoable += 1;
      }
      if (body.type !== 'previewSubd') {
        this.redoable = 0;
      }
      return this.reply(
        this.difference({ ...this.next, reset: false, previewing: body.type === 'previewSubd' }),
        body.type === 'previewSubd' ? [] : this.leaves,
      );
    }
    if (body.type === 'endSubdPreview') {
      return this.reply(this.difference());
    }
    if (body.type === 'undoSubd') {
      this.undoable -= 1;
      this.redoable += 1;
      return this.reply(this.difference({ removed: [face(2)] }));
    }
    if (body.type === 'redoSubd') {
      this.undoable += 1;
      this.redoable -= 1;
      return this.reply(this.difference());
    }
    if (body.type === 'finishSubd' || body.type === 'cancelSubd') {
      this.open = false;
      this.features = body.type === 'cancelSubd' ? [] : this.features;
      return { kind: 'ok', body: { type: 'subdClosed', part: this.part(), views: [], around: null } };
    }
    if (body.type === 'selectSubd') {
      return { kind: 'ok', body: { type: 'subdSelection', elements: [face(1), face(2)] } };
    }
    if (body.type === 'subdFrame') {
      return { kind: 'ok', body: { type: 'subdFrame', frame: FRAME } };
    }
    if (body.type === 'subdInfluence') {
      const influence = { type: 'subdInfluence' as const, numbers: INFLUENCED, weights: INFLUENCES };
      const { body: encoded, buffers } = encodedReply(influence);
      return { kind: 'ok', body: encoded, buffers };
    }
    if (body.type === 'removeSubdMatch') {
      this.matches = this.matches.filter((_, at) => at !== body.index);
      this.undoable += 1;
      return this.reply(this.difference());
    }
    return { kind: 'failed', error: { type: 'unsupported', code: body.type } };
  };
}

async function started(): Promise<{ app: App; transport: ScriptedTransport; kernel: CageKernel }> {
  const kernel = new CageKernel();
  const transport = new ScriptedTransport(kernel.answer);
  const app = createApp({
    transport,
    storage: null,
    library: memoryLibrary(() => 0),
    fonts: memoryFonts(),
    now: () => 0,
    specNames: { names: () => [], renamed: (spec) => spec },
    specNumbers: () => [],
    earlier: null,
  });
  await app.actions.start();
  return { app, transport, kernel };
}

const OPEN = async () => {
  const context = await started();
  expect(await context.app.actions.createSubd()).toBe(true);
  return context;
};

describe('opening a cage', () => {
  it('inserts the feature with an empty cage, opens it and holds the cage and its surface', async () => {
    const { app, transport } = await OPEN();
    expect(transport.requestsOf('edit')[0]?.edit).toEqual({
      type: 'insert',
      spec: { type: 'subd', faces: 'merged' },
      expressions: [],
    });
    expect(transport.requestsOf('openSubd')).toHaveLength(1);
    const state = app.store.getState();
    expect(state.mode).toEqual({ kind: 'subd', feature: FEATURE });
    expect([state.subd?.held.cage.vertices.size, state.subd?.held.cage.faces.size]).toEqual([6, 2]);
    expect([...(state.subd?.held.surface.keys() ?? [])]).toEqual([7]);
    expect(state.subd?.kinds).toEqual({ vertices: true, edges: true, faces: true });
    expect(state.subd?.display).toBe('both');
  });

  it('restores the chosen thickness cage in a new session', async () => {
    const { app, transport } = await started();
    await app.actions.createSubd();
    await app.actions.cancelSubd();
    await app.actions.openSubd(FEATURE, true);
    const held = app.actions.held();
    expect(held.mode).toEqual({ kind: 'subd', feature: FEATURE, thickness: true });
    await app.actions.cancelSubd();
    await app.actions.restore(held);
    expect(transport.requestsOf('openSubd').at(-1)).toMatchObject({ feature: FEATURE, thickness: true });
    expect(app.store.getState().mode).toEqual(held.mode);
  });

  it('is restored as an open cage after a reload, by the name of its feature in the new session', async () => {
    const { app, transport } = await started();
    await app.actions.createSubd();
    const held = app.actions.held();
    expect(held.mode).toEqual({ kind: 'subd', feature: FEATURE });
    await app.actions.cancelSubd();
    expect(app.store.getState().mode.kind).toBe('model');
    await app.actions.restore(held);
    expect(transport.requestsOf('resync')).toHaveLength(1);
    expect(app.store.getState().mode).toEqual({ kind: 'subd', feature: FEATURE });
  });
});

describe('edits', () => {
  it('apply the difference of the answer and take the selection the tool leaves', async () => {
    const { app, kernel, transport } = await OPEN();
    kernel.leaves = [face(2)];
    kernel.next = {
      vertices: {
        numbers: Uint32Array.of(5),
        images: Uint32Array.of(0),
        positions: Float32Array.of(1, 1, 4),
        flags: Uint32Array.of(0),
      },
    };
    const op: Revived<SubdOp> = { type: 'flip', faces: [face(1)] };
    const result = await app.actions.editSubd([op]);
    expect(result.kind).toBe('ok');
    expect(transport.requestsOf('editSubd')[0]?.ops).toEqual([op]);
    const open = app.store.getState().subd;
    expect(open?.held.cage.vertices.get(elementKey(vertex(5)))?.position).toEqual([1, 1, 4]);
    expect(selectedOfKind(open?.selection ?? new Map(), 'face').map((element) => element.number)).toEqual([2]);
    expect(open?.canUndo).toBe(true);
    expect(open?.refusal).toBeNull();
  });

  it('keep the selection through a preview that removes elements, and drop what an edit removes', async () => {
    const { app, kernel } = await OPEN();
    app.actions.setSubdSelection([face(1), face(2), vertex(1)]);
    const names = () =>
      [...(app.store.getState().subd?.selection.values() ?? [])].map((element) => `${element.kind}${element.number}`);
    kernel.next = { removed: [face(2)] };
    kernel.leaves = [];
    await app.actions.previewSubd([{ type: 'flip', faces: [face(1)] }]);
    // The elements the preview removes stay selected: ending the preview shows them again.
    expect(names()).toEqual(['face1', 'face2', 'vertex1']);
    expect(app.store.getState().subd?.previewing).toBe(true);
    kernel.next = { removed: [face(2)] };
    kernel.leaves = [face(1)];
    await app.actions.editSubd([{ type: 'flip', faces: [face(1)] }]);
    expect(names()).toEqual(['face1']);
  });

  it('keep the reason of a refusal for the page and change nothing', async () => {
    const { app, kernel } = await OPEN();
    kernel.refuse = { code: 'Cage.NotBoundary', elements: [{ kind: 'edge', number: 3, image: 0 }] };
    const before = app.store.getState().subd?.held;
    const result = await app.actions.editSubd([{ type: 'unweld', edges: [] }]);
    expect(result.kind).toBe('refused');
    const open = app.store.getState().subd;
    expect(open?.refusal?.error.code).toBe('Cage.NotBoundary');
    expect(open?.held).toBe(before);
    expect(app.store.getState().notices).toHaveLength(0);
    // The next answer that is not a refusal clears it.
    kernel.refuse = null;
    await app.actions.editSubd([{ type: 'flip', faces: [face(1)] }]);
    expect(app.store.getState().subd?.refusal).toBeNull();
  });

  it('keep the reason why a tool cannot take an object of the model for the page too', async () => {
    const { app, kernel } = await OPEN();
    const error = { code: 'Subd.FaceCorners', objects: [12], numbers: [3], position: null };
    kernel.refuseModel = error;
    const result = await app.actions.previewSubd([{ type: 'fromFaces', faces: [12], counts: [4, 4] }]);
    expect(result.kind).toBe('refused');
    expect(app.store.getState().subd?.refusal).toEqual({ type: 'refused', error });
    expect(app.store.getState().notices).toHaveLength(0);
  });
});

/** A Transform of the vertex 1 by a translation up. */
const moved = (z: number): Revived<SubdOp> => ({
  type: 'transform',
  elements: { type: 'elements', elements: [vertex(1)] },
  motion: { type: 'translation', offset: [0, 0, z] },
  soft: null,
  space: 'world',
});

describe('previews', () => {
  it('send only the newest of several waiting, as a drag does', async () => {
    const { app, transport, kernel } = await OPEN();
    transport.setScript((request) =>
      request.body.type === 'previewSubd' && transport.requestsOf('previewSubd').length === 1
        ? { kind: 'hold', answer: kernel.answer(request) }
        : kernel.answer(request),
    );
    const first = app.actions.previewSubd([moved(1)]);
    await settle();
    const second = app.actions.previewSubd([moved(2)]);
    const third = app.actions.previewSubd([moved(3)]);
    transport.release();
    expect((await second).kind).toBe('superseded');
    await Promise.all([first, third]);
    const offsets = transport
      .requestsOf('previewSubd')
      .map((body) => (body.ops[0]?.type === 'transform' ? body.ops[0].motion : null));
    expect(offsets).toEqual([
      { type: 'translation', offset: [0, 0, 1] },
      { type: 'translation', offset: [0, 0, 3] },
    ]);
  });

  it('end where a preview is refused, with the cage as its history has it and the reason of the refusal', async () => {
    const { app, kernel, transport } = await OPEN();
    await app.actions.previewSubd([{ type: 'flip', faces: [face(1)] }]);
    expect(app.store.getState().subd?.previewing).toBe(true);
    // Other values of the tool are refused: the preview of the earlier values must not stay beside the reason.
    kernel.refuse = { code: 'Cage.InsetTooLarge', elements: [face(1)] };
    const result = await app.actions.previewSubd([{ type: 'flip', faces: [face(2)] }]);
    expect(result.kind).toBe('refused');
    expect(transport.requestsOf('endSubdPreview')).toHaveLength(1);
    expect(app.store.getState().subd).toMatchObject({ previewing: false });
    expect(app.store.getState().subd?.refusal?.error.code).toBe('Cage.InsetTooLarge');
  });

  it('keep the preview of a refused one where nothing was previewed, and ask for no end', async () => {
    const { app, kernel, transport } = await OPEN();
    kernel.refuse = { code: 'Cage.InsetTooLarge', elements: [] };
    await app.actions.previewSubd([{ type: 'flip', faces: [face(1)] }]);
    expect(transport.requestsOf('endSubdPreview')).toHaveLength(0);
    expect(app.store.getState().subd?.refusal?.error.code).toBe('Cage.InsetTooLarge');
  });

  it('leave a newer preview waiting alone when the one before it is refused', async () => {
    const { app, kernel, transport } = await OPEN();
    await app.actions.previewSubd([moved(1)]);
    kernel.refuse = { code: 'Cage.InsetTooLarge', elements: [] };
    transport.setScript((request) =>
      request.body.type === 'previewSubd' && transport.requestsOf('previewSubd').length === 2
        ? { kind: 'hold', answer: kernel.answer(request) }
        : kernel.answer(request),
    );
    const refused = app.actions.previewSubd([moved(2)]);
    await settle();
    kernel.refuse = null;
    const newer = app.actions.previewSubd([moved(3)]);
    transport.release();
    expect((await refused).kind).toBe('refused');
    expect((await newer).kind).toBe('ok');
    expect(transport.requestsOf('endSubdPreview')).toHaveLength(0);
    expect(app.store.getState().subd?.previewing).toBe(true);
  });

  it('end with the answer that shows the cage as its history has it', async () => {
    const { app } = await OPEN();
    await app.actions.previewSubd([{ type: 'flip', faces: [face(1)] }]);
    expect(app.store.getState().subd?.previewing).toBe(true);
    await app.actions.endSubdPreview();
    expect(app.store.getState().subd?.previewing).toBe(false);
  });
});

describe('undo and redo', () => {
  it('follow the flags of the answers and drop the elements an undo removes', async () => {
    const { app } = await OPEN();
    await app.actions.editSubd([{ type: 'flip', faces: [face(1)] }]);
    expect(app.store.getState().subd).toMatchObject({ canUndo: true, canRedo: false });
    app.actions.setSubdSelection([face(2)]);
    await app.actions.undoSubd();
    const undone = app.store.getState().subd;
    expect(undone).toMatchObject({ canUndo: false, canRedo: true });
    expect(undone?.held.cage.faces.size).toBe(1);
    expect(undone?.selection.size).toBe(0);
    await app.actions.redoSubd();
    expect(app.store.getState().subd).toMatchObject({ canUndo: true, canRedo: false });
  });
});

describe('a cage that cannot be converted', () => {
  it('keeps the last surface and holds the error of the view', async () => {
    const { app, kernel } = await OPEN();
    kernel.conversionError = { code: 'Surface.Fold', elements: [face(1)], names: [], numbers: [] };
    await app.actions.editSubd([{ type: 'flip', faces: [face(1)] }]);
    const open = app.store.getState().subd;
    expect(open?.error?.code).toBe('Surface.Fold');
    expect([...(open?.held.surface.keys() ?? [])]).toEqual([7]);
    kernel.conversionError = null;
    await app.actions.editSubd([{ type: 'flip', faces: [face(1)] }]);
    expect(app.store.getState().subd?.error).toBeNull();
  });
});

describe('queries', () => {
  it('answer with the elements and change nothing', async () => {
    const { app } = await OPEN();
    const found = await app.actions.selectSubd({ type: 'all', kinds: { vertices: false, edges: false, faces: true } });
    expect(found).toEqual([face(1), face(2)]);
    expect(app.store.getState().subd?.selection.size).toBe(0);
  });
});

describe('the frame of a selection', () => {
  it('is asked of the kernel for the elements, and changes nothing of the cage', async () => {
    const { app, transport } = await OPEN();
    const before = app.store.getState().subd;
    const frame = await app.actions.subdFrame([face(1), vertex(3)]);
    expect(frame).toEqual(FRAME);
    expect(transport.requestsOf('subdFrame')).toEqual([
      expect.objectContaining({ type: 'subdFrame', elements: [face(1), vertex(3)] }),
    ]);
    expect(app.store.getState().subd).toBe(before);
  });
});

describe('the influence of a soft selection', () => {
  it('is asked of the kernel for the elements, by the number of the vertex, and changes nothing of the cage', async () => {
    const { app, transport } = await OPEN();
    const before = app.store.getState().subd;
    const soft = { reach: { type: 'rings', count: 2 }, falloff: 'smooth' } as const;
    const influence = await app.actions.subdInfluence([face(1)], soft);
    expect([...(influence ?? [])]).toEqual([
      [1, 1],
      [4, 0.25],
    ]);
    expect(transport.requestsOf('subdInfluence')).toEqual([
      expect.objectContaining({ type: 'subdInfluence', elements: [face(1)], soft }),
    ]);
    expect(app.store.getState().subd).toBe(before);
  });
});

/** What a view changes that moves the first vertex of the cage to the height `z`. */
function lifted(z: number): Partial<Revived<SubdView>> {
  const { vertices } = subdView();
  return {
    vertices: {
      ...vertices,
      numbers: Uint32Array.from([1]),
      images: Uint32Array.from([0]),
      positions: Float32Array.from([0, 0, z]),
      flags: Uint32Array.from([0]),
    },
  };
}

/** The height of the first vertex of a cage. */
function height(subd: HeldSubd | null | undefined): number | undefined {
  return subd?.cage.vertices.get(elementKey(vertex(1)))?.position[2];
}

describe('the last edit and the shape before it', () => {
  const op = { type: 'delete', elements: [] } as const;

  it('an edit put in the place of the last one leaves the step count and the shape before it', async () => {
    const { app, transport, kernel } = await OPEN();
    const open = () => app.store.getState().subd;
    expect(open()?.before).toBeNull();
    kernel.next = lifted(1);
    kernel.leaves = [vertex(1)];
    await app.actions.editSubd([op]);
    expect([height(open()?.before), height(open()?.kept)]).toEqual([0, 1]);
    kernel.next = lifted(2.5);
    const result = await app.actions.replaceSubdEdit([op]);
    expect(result.kind).toBe('ok');
    expect(transport.requestsOf('replaceSubdEdit')[0]?.ops).toEqual([op]);
    expect([height(open()?.before), height(open()?.kept)]).toEqual([0, 2.5]);
    expect([...(open()?.selection.values() ?? [])]).toEqual([vertex(1)]);
    expect([kernel.undoable, open()?.canUndo, open()?.canRedo]).toEqual([1, true, false]);
  });

  it('is shown while the user looks back: before the last change, and under a preview the cage of the history', async () => {
    const { app, kernel } = await OPEN();
    const open = () => app.store.getState().subd;
    const shown = () => {
      const state = open();
      return height(state === null ? null : shownSubd(state));
    };
    // Before the first change there is no other shape to show.
    app.actions.lookBackSubd(true);
    expect(shown()).toBe(0);
    app.actions.lookBackSubd(false);
    kernel.next = lifted(1);
    await app.actions.editSubd([op]);
    expect(shown()).toBe(1);
    app.actions.lookBackSubd(true);
    expect(shown()).toBe(0);
    kernel.next = lifted(7);
    await app.actions.previewSubd([op]);
    expect(shown()).toBe(1);
    app.actions.lookBackSubd(false);
    expect(shown()).toBe(7);
    // The end of a preview is no change.
    await app.actions.endSubdPreview();
    expect(height(open()?.before)).toBe(0);
  });
});

describe('matches and the deviation', () => {
  const MATCH = { chain: [1, 2, 5], target: [40], continuity: 'g0' } as const;

  it('are held as the last view lists them, and the deviation as the last edit or preview measured it', async () => {
    const { app, kernel } = await OPEN();
    expect(app.store.getState().subd).toMatchObject({ matches: [], deviation: null });
    kernel.matches = [MATCH];
    kernel.deviation = 0.25;
    const result = await app.actions.previewSubd([moved(1)]);
    expect(result).toMatchObject({ kind: 'ok', deviation: 0.25 });
    expect(app.store.getState().subd).toMatchObject({ matches: [MATCH], deviation: 0.25 });
    kernel.deviation = null;
    await app.actions.editSubd([moved(1)]);
    expect(app.store.getState().subd).toMatchObject({ matches: [MATCH], deviation: null });
  });

  it('keep the deviation of the last edit while a preview shows its own, and lose it where the cage is another', async () => {
    const { app, kernel } = await OPEN();
    kernel.deviation = 0.25;
    await app.actions.editSubd([moved(1)]);
    expect(app.store.getState().subd).toMatchObject({ deviation: 0.25, keptDeviation: 0.25 });
    // The preview shows the deviation of what it makes, and the end of the preview the one of the history again.
    kernel.deviation = 0.5;
    await app.actions.previewSubd([moved(2)]);
    expect(app.store.getState().subd).toMatchObject({ deviation: 0.5, keptDeviation: 0.25 });
    kernel.deviation = null;
    await app.actions.endSubdPreview();
    expect(app.store.getState().subd).toMatchObject({ deviation: 0.25, keptDeviation: 0.25 });
    // A preview that measures none shows none, and the kept one returns after it.
    await app.actions.previewSubd([moved(2)]);
    expect(app.store.getState().subd?.deviation).toBeNull();
    await app.actions.endSubdPreview();
    expect(app.store.getState().subd?.deviation).toBe(0.25);
    // An undo shows a cage no edit measured.
    await app.actions.undoSubd();
    expect(app.store.getState().subd).toMatchObject({ deviation: null, keptDeviation: null });
  });

  it('are removed by their position, as a step of the history, and the view without them is held', async () => {
    const { app, kernel, transport } = await OPEN();
    kernel.matches = [MATCH, { ...MATCH, chain: [3, 4] }];
    await app.actions.editSubd([moved(1)]);
    expect(app.store.getState().subd?.matches).toHaveLength(2);
    const result = await app.actions.removeSubdMatch(0);
    expect(result.kind).toBe('ok');
    expect(transport.requestsOf('removeSubdMatch')[0]).toMatchObject({ index: 0 });
    expect(app.store.getState().subd?.matches).toEqual([{ ...MATCH, chain: [3, 4] }]);
    expect(app.store.getState().subd?.canUndo).toBe(true);
  });
});

describe('finishing and cancelling', () => {
  it('finish closes the cage and takes the part', async () => {
    const { app, transport } = await OPEN();
    await app.actions.finishSubd();
    const state = app.store.getState();
    expect([state.mode.kind, state.subd]).toEqual(['model', null]);
    expect(transport.requestsOf('finishSubd')).toHaveLength(1);
    expect(transport.requestsOf('edit')).toHaveLength(1);
  });

  it('finish gives the feature the option the page chose, in a step of its own', async () => {
    const { app, transport, kernel } = await OPEN();
    app.actions.setSubdFaces('perCageFace');
    await app.actions.finishSubd();
    const replaced = transport.requestsOf('edit').map((body) => body.edit);
    expect(replaced[1]).toEqual({
      type: 'replace',
      feature: FEATURE,
      spec: { type: 'subd', faces: 'perCageFace' },
      expressions: [],
    });
    expect(kernel.faces).toBe('perCageFace');
  });

  it('cancel drops the cage, and the draft feature with it', async () => {
    const { app } = await OPEN();
    await app.actions.cancelSubd();
    const state = app.store.getState();
    expect([state.mode.kind, state.subd, state.part?.features.length]).toEqual(['model', null, 0]);
  });

  it('a session that is lost leaves the cage', async () => {
    const { app, transport } = await OPEN();
    expect(app.store.getState().subd).not.toBeNull();
    transport.setScript(() => ({ kind: 'transport', failure: 'sessionLost' }));
    await app.actions.editSubd([{ type: 'flip', faces: [face(1)] }]);
    await settle();
    expect(app.store.getState().mode.kind).toBe('model');
    expect(app.store.getState().subd).toBeNull();
  });
});
