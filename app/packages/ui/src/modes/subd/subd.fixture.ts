// A kernel double with an open cage, the app on it and the doubles around, for the tests of the SubD mode (used by tests
// only): a plane of two quads 200 mm by 100 mm that the viewer double sees at the same size in pixels, looked at from above.
import { ScriptedTransport, type ScriptedAnswer } from '@purrametric/kernel-client/testing';
import {
  type BasePlaneView,
  type FeatureView,
  type FrameView,
  type ModelView,
  type NameNode,
  type PartView,
  PROTOCOL_VERSION,
  type Request,
  type Revived,
  type SubdElement,
  type SubdErrorView,
  type SubdMatchView,
  type SubdView,
} from '@purrametric/protocol';
import { cageView, encodedReply, subdView, triangleMesh } from '@purrametric/protocol/testing';
import { type App, createApp, memoryFonts, memoryLibrary } from '@purrametric/store';

import { SPEC_NAMES, SPEC_NUMBERS } from '../../features/registry';
import { createUiStore } from '../../ui-store';
import { EnvironmentDouble, ViewerDouble } from '../../components/shell.fixture';
import type { ControllerDependencies } from '../controller';

/** The feature the kernel double inserts. */
export const FEATURE = 10;

/** The corners of the two quads in mm: 200 wide, 100 deep, in the plane z = 0. */
export const POINTS = [
  [0, 0, 0],
  [100, 0, 0],
  [200, 0, 0],
  [0, 100, 0],
  [100, 100, 0],
  [200, 100, 0],
] as const;

/** The faces on them, by the numbers of their vertices. */
export const FACES = [
  [1, 2, 5, 4],
  [2, 3, 6, 5],
] as const;

export const vertex = (number: number): Revived<SubdElement> => ({ kind: 'vertex', number, image: 0 });
export const edge = (number: number): Revived<SubdElement> => ({ kind: 'edge', number, image: 0 });
export const face = (number: number): Revived<SubdElement> => ({ kind: 'face', number, image: 0 });

/** The frames of the base planes the double reports. */
const BASE_PLANES: BasePlaneView[] = [
  { plane: 'Top', frame: { origin: [0, 0, 0], x: [1, 0, 0], y: [0, 1, 0], z: [0, 0, 1] } },
  { plane: 'Front', frame: { origin: [0, 0, 0], x: [1, 0, 0], y: [0, 0, 1], z: [0, -1, 0] } },
  { plane: 'Right', frame: { origin: [0, 0, 0], x: [0, 1, 0], y: [0, 0, 1], z: [1, 0, 0] } },
];

/** A kernel with one cage open, that answers the requests of the mode and records what it was asked. */
export class CageKernel {
  features: FeatureView[] = [];
  /** What the next operation leaves selected. */
  leaves: Revived<SubdElement>[] = [];
  /** Why the next operation is refused, or none. */
  refuse: SubdErrorView | null = null;
  /** Why the cage cannot be converted, or none. */
  conversionError: SubdErrorView | null = null;
  /** What a query answers. */
  found: Revived<SubdElement>[] = [];
  /** What the next edit or preview changes of the cage and the surface, as the kernel reports differences. */
  next: Partial<Revived<SubdView>> = {};
  /** How many steps of history there are behind the shown state. */
  steps = 0;
  /** The text of the export. */
  exported = 'o cage';
  /** Whether the cage was opened by the last request. */
  open = false;
  /** The frame the kernel reports for a selection: at the centre of the first face, along the axes of the world. */
  frame: FrameView = { origin: [50, 50, 0], x: [1, 0, 0], y: [0, 1, 0], z: [0, 0, 1] };
  /** The shares the kernel reports for any selection with a soft selection, by the number of the vertex. */
  influence: ReadonlyMap<number, number> = new Map([
    [1, 1],
    [2, 0.5],
  ]);
  /** The matches the feature keeps with the cage: every view lists them, as the kernel's does. */
  matches: Revived<SubdMatchView>[] = [];
  /** The views of the model a closed cage leaves, as changes. */
  model: Revived<ModelView>[] = [];
  /** The largest deviation the next answer to an edit or a preview reports, or none. */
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

  /** The first view of the cage. */
  first(): Revived<SubdView> {
    return {
      ...cageView(POINTS, FACES),
      feature: FEATURE,
      surface: [triangleMesh(7)],
      matches: this.matches,
      canUndo: this.steps > 0,
      error: this.conversionError,
    };
  }

  /** A view that lists nothing of the cage but the flags of the history. */
  difference(extra: Partial<Revived<SubdView>> = {}): Revived<SubdView> {
    return subdView({
      feature: FEATURE,
      canUndo: this.steps > 0,
      error: this.conversionError,
      matches: this.matches,
      ...extra,
    });
  }

  reply(view: Revived<SubdView>, selection: Revived<SubdElement>[] = []): ScriptedAnswer {
    const { body, buffers } = encodedReply({
      type: 'subd',
      subd: view,
      created: [],
      selection,
      deviation: this.deviation,
      views: [],
    });
    return { kind: 'ok', body, buffers };
  }

  answer = (request: Request): ScriptedAnswer => {
    const { body } = request;
    if (body.type === 'hello') {
      return { kind: 'ok', body: { type: 'hello', version: PROTOCOL_VERSION, build: 'fake', basePlanes: BASE_PLANES } };
    }
    if (body.type === 'newPart' || body.type === 'openPart') {
      this.features = [];
      return { kind: 'ok', body: { type: 'part', part: this.part(), views: [], around: null, translated: null } };
    }
    if (body.type === 'edit' && body.edit.type === 'insert' && body.edit.spec.type === 'subd') {
      const names: NameNode[] = [{ id: FEATURE, body: { type: 'numbered', owner: null, kind: 'Subd', number: 1 } }];
      this.features = [
        {
          name: FEATURE,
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
    if (body.type === 'resync') {
      return { kind: 'ok', body: { type: 'resynced', names: body.names } };
    }
    if (body.type === 'openSubd') {
      this.open = true;
      return this.reply(this.first());
    }
    if (body.type === 'editSubd' || body.type === 'replaceSubdEdit' || body.type === 'previewSubd') {
      if (this.refuse !== null) {
        return { kind: 'failed', error: { type: 'subd', error: this.refuse } };
      }
      const preview = body.type === 'previewSubd';
      this.steps += body.type === 'editSubd' ? 1 : 0;
      return this.reply(this.difference({ ...this.next, previewing: preview }), preview ? [] : this.leaves);
    }
    if (body.type === 'endSubdPreview') {
      return this.reply(this.difference());
    }
    if (body.type === 'undoSubd' || body.type === 'redoSubd') {
      this.steps += body.type === 'undoSubd' ? -1 : 1;
      return this.reply(this.difference());
    }
    if (body.type === 'subdFrame') {
      return { kind: 'ok', body: { type: 'subdFrame', frame: this.frame } };
    }
    if (body.type === 'subdInfluence') {
      const { body: encoded, buffers } = encodedReply({
        type: 'subdInfluence',
        numbers: Uint32Array.from(this.influence.keys()),
        weights: Float32Array.from(this.influence.values()),
      });
      return { kind: 'ok', body: encoded, buffers };
    }
    if (body.type === 'removeSubdMatch') {
      this.steps += 1;
      this.matches = this.matches.filter((_, at) => at !== body.index);
      return this.reply(this.difference());
    }
    if (body.type === 'selectSubd') {
      return { kind: 'ok', body: { type: 'subdSelection', elements: this.found } };
    }
    if (body.type === 'checkSubd') {
      const counts = subdView().findings;
      return {
        kind: 'ok',
        body: {
          type: 'subdFindings',
          findings: {
            counts,
            irregularVertices: [{ vertex: vertex(5), valence: 3 }],
            nonQuadFaces: [],
            boundaryLoops: [],
            automaticCorners: [],
            cornerFrames: [],
            error: null,
          },
        },
      };
    }
    if (body.type === 'exportSubdMesh') {
      return { kind: 'ok', body: { type: 'subdMesh', content: this.exported } };
    }
    if (body.type === 'finishSubd' || body.type === 'cancelSubd') {
      this.open = false;
      this.features = body.type === 'cancelSubd' ? [] : this.features;
      const closed = encodedReply({ type: 'subdClosed', part: this.part(), views: this.model, around: null });
      return { kind: 'ok', body: closed.body, buffers: closed.buffers };
    }
    return { kind: 'failed', error: { type: 'unsupported', code: body.type } };
  };
}

/** What a test of the mode works with. */
export interface OpenCage extends ControllerDependencies {
  readonly kernel: CageKernel;
  readonly transport: ScriptedTransport;
  readonly viewer: ViewerDouble;
  readonly environment: EnvironmentDouble;
}

/** The app on the kernel double, started, with the cage of the kernel open and the doubles of the 3D view and the page. */
export async function openCage(): Promise<OpenCage> {
  const kernel = new CageKernel();
  const transport = new ScriptedTransport(kernel.answer);
  const app: App = createApp({
    transport,
    storage: null,
    library: memoryLibrary(() => 0),
    fonts: memoryFonts(),
    now: () => 0,
    specNames: SPEC_NAMES,
    specNumbers: SPEC_NUMBERS,
    earlier: null,
  });
  await app.actions.start();
  if (!(await app.actions.createSubd())) {
    throw new Error('the cage opens on the kernel double');
  }
  return {
    app,
    ui: createUiStore('en'),
    viewer: new ViewerDouble(),
    environment: new EnvironmentDouble(),
    kernel,
    transport,
  };
}
