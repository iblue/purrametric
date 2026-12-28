import { ScriptedTransport } from '@purrametric/kernel-client/testing';
import {
  type ComposedView,
  composeView,
  EMPTY_VIEW,
  EMPTY_VIEWS,
  type Revived,
  type SketchView,
} from '@purrametric/protocol';
import { change, mesh } from '@purrametric/protocol/testing';
import { describe, expect, it } from 'vitest';

import { type FeatureDraft, type Mode, MODEL_MODE, type PreviewAnswer, type PreviewState } from './mode';
import { type AppState, createApp } from './app-store';
import { memoryFonts } from './fonts';
import { memoryLibrary } from './part-library';
import { REGION_NAMES } from './held.fixture';
import {
  activeView,
  bodyNames,
  isReady,
  featureOfObject,
  selectedFeature,
  shownAnswer,
  sketchHolds,
  sketchStatus,
  solidNames,
} from './selectors';
import {
  bodyOfFace,
  visibleViews,
  facesAndEdgesBesides,
  facesWithEdges,
  isTopologyOf,
  sketchOfCurve,
  sketchCurves,
  sketchOfRegion,
  sketchProfile,
  startsReversed,
  viewMiddle,
  viewObjects,
  viewPolylines,
} from './views';

describe('the questions about a view', () => {
  it('finds the body of a face and the sketch of a region', () => {
    const empty = new Float32Array(0);
    const view = composeView(
      EMPTY_VIEW,
      change({
        faces: [mesh(1, 9)],
        sketches: [
          {
            feature: 20,
            regionGaps: [],
            pieces: [],
            frame: { origin: [0, 0, 0], x: [1, 0, 0], y: [0, 1, 0], z: [0, 0, 1] },
            curves: [],
            points: [],
            regions: [
              {
                name: 21,
                positions: empty,
                triangles: new Uint32Array(0),
                inSketchProfile: true,
                startsReversed: false,
                laid: null,
              },
            ],
          },
        ],
      }),
    );
    expect(bodyOfFace(view, 1)).toBe(9);
    expect(bodyOfFace(view, 2)).toBeNull();
    expect(sketchOfRegion(view, 21)).toBe(20);
    expect(sketchOfRegion(view, 1)).toBeNull();
  });

  it('finds the sketch of a curve', () => {
    const view = composeView(
      EMPTY_VIEW,
      change({
        sketches: [
          {
            feature: 20,
            regionGaps: [],
            pieces: [],
            frame: { origin: [0, 0, 0], x: [1, 0, 0], y: [0, 1, 0], z: [0, 0, 1] },
            curves: [{ entity: 22, curve: null, polylines: [], middle: null }],
            points: [],
            regions: [],
          },
        ],
      }),
    );
    expect(sketchOfCurve(view, 22)).toBe(20);
    expect(sketchOfCurve(view, 20)).toBeNull();
  });
});

describe('sketchProfile', () => {
  const empty = new Float32Array(0);
  const region = (name: number, inSketchProfile: boolean, reversed = false) => ({
    name,
    positions: empty,
    triangles: new Uint32Array(0),
    inSketchProfile,
    startsReversed: reversed,
    laid: null,
  });
  const sketch = (feature: number, regions: ReturnType<typeof region>[]) => ({
    feature,
    frame: { origin: [0, 0, 0], x: [1, 0, 0], y: [0, 1, 0], z: [0, 0, 1] } as const,
    curves: [],
    points: [],
    regions,
    regionGaps: [],
    pieces: [],
  });
  const view = composeView(
    EMPTY_VIEW,
    change({
      sketches: [
        // A plate with a hole whose disc is no part of the profile, and an island in the hole that is.
        sketch(20, [region(21, true), region(22, false), region(23, true)]),
        sketch(30, [region(31, true, true)]),
      ],
    }),
  );

  it('is the regions of the sketch that its profile as a whole has, in the order of the view', () => {
    expect(sketchProfile(view, 20)).toEqual([21, 23]);
    expect(sketchProfile(view, 30)).toEqual([31]);
  });

  it('is empty for a sketch the view does not show', () => {
    expect(sketchProfile(view, 40)).toEqual([]);
  });

  it('starts a feature reversed from the regions of which the kernel says so, and from no other name', () => {
    expect([21, 31, 40].map((name) => startsReversed(view, name))).toEqual([false, true, false]);
  });
});

/** A curve of a sketch as the view shows it, of the kind `kind`; none for a text or a point entity. */
function curveView(entity: number, kind: 'line' | null) {
  return { entity, curve: kind, polylines: [], middle: null };
}

describe('sketchCurves', () => {
  const view = composeView(
    EMPTY_VIEW,
    change({
      sketches: [
        {
          feature: 20,
          frame: { origin: [0, 0, 0], x: [1, 0, 0], y: [0, 1, 0], z: [0, 0, 1] } as const,
          // Two lines and between them a text or a point entity, which has no curve.
          curves: [curveView(21, 'line'), curveView(22, null), curveView(23, 'line')],
          points: [],
          regions: [],
          regionGaps: [],
          pieces: [],
        },
      ],
    }),
  );

  it('is the entities of the sketch with a curve, in the order of the view', () => {
    expect(sketchCurves(view, 20)).toEqual([21, 23]);
  });

  it('is empty for a sketch the view does not show', () => {
    expect(sketchCurves(view, 40)).toEqual([]);
  });
});

/** A face of body 9 bounded by the edges `edges`. */
function bounded(face: number, edges: readonly number[]) {
  const empty = new Float32Array(0);
  return {
    ...mesh(face, 9),
    edges: edges.map((edge) => ({
      edge,
      curve: 'line' as const,
      indices: new Uint32Array(0),
      tangents: empty,
      curvatures: empty,
      middle: [0, 0, 0] as [number, number, number],
    })),
  };
}

describe('visibleViews', () => {
  it('filters by Body in each view without removing geometry from the input', () => {
    const main: ComposedView = {
      ...EMPTY_VIEW,
      bodies: [
        { name: 9, solid: true, faces: [1] },
        { name: 10, solid: false, faces: [2] },
      ],
      faces: new Map([
        [1, bounded(1, [3])],
        [2, mesh(2, 10)],
      ]),
      edgePieces: [{ name: 4, edge: 3, polyline: new Float32Array(0), middle: [0, 0, 0] }],
      bounds: { min: [0, 0, 0], max: [1, 1, 1] },
    };
    const views = { ...EMPTY_VIEWS, Main: main, Preview: main, Base: main };
    expect(visibleViews(views, new Set())).toBe(views);
    const result = visibleViews(views, new Set([9]));
    for (const view of [result.Main, result.Base, result.Preview]) {
      expect(view.bodies.map((b) => b.name)).toEqual([10]);
      expect([...view.faces.keys()]).toEqual([2]);
      expect(view.faces.get(2)).toBe(main.faces.get(2));
      expect(view.edgePieces).toEqual([]);
    }
    expect(result.Reference).toBe(views.Reference);
    expect(visibleViews(views, new Set([9, 10])).Main.bounds).toBeNull();
    expect(main.faces.size).toBe(2);
  });
});

describe('facesWithEdges and facesAndEdgesBesides', () => {
  // Three faces in a row: 1 and 2 share edge 12, 2 and 3 share edge 23; 10, 20 and 30 bound one face each.
  const view = composeView(
    EMPTY_VIEW,
    change({ faces: [bounded(1, [10, 12]), bounded(2, [12, 20, 23]), bounded(3, [23, 30])] }),
  );

  it('outlines faces with their edges, each edge once, and nothing of a face the view does not have', () => {
    expect(facesWithEdges(view, [1, 2])).toEqual([1, 2, 10, 12, 20, 23]);
    expect(facesWithEdges(view, [4])).toEqual([4]);
    expect(facesWithEdges(view, [])).toEqual([]);
  });

  it('fades the other faces and every edge that bounds none of the faces kept', () => {
    // Edge 23 bounds face 2, which is kept: it stays, though it also bounds face 3, which fades.
    expect(facesAndEdgesBesides(view, [2])).toEqual([1, 3, 10, 30]);
    expect(facesAndEdgesBesides(view, [1, 2, 3])).toEqual([]);
    expect(facesAndEdgesBesides(view, [])).toEqual([1, 2, 3, 10, 12, 20, 23, 30]);
  });
});

describe('isTopologyOf', () => {
  it('knows the faces of the view and the edges and vertices of their meshes, nothing else', () => {
    const empty = new Float32Array(0);
    const face = {
      ...mesh(1, 9),
      edges: [
        {
          edge: 30,
          curve: 'line' as const,
          indices: new Uint32Array(0),
          tangents: empty,
          curvatures: empty,
          middle: [0, 0, 0] as [number, number, number],
        },
      ],
      vertices: [{ vertex: 40, index: 0 }],
    };
    const view = composeView(EMPTY_VIEW, change({ faces: [face] }));
    expect([1, 30, 40].map((name) => isTopologyOf(view, name))).toEqual([true, true, true]);
    // The body and a name the view does not have.
    expect([9, 2].map((name) => isTopologyOf(view, name))).toEqual([false, false]);
  });
});

describe('viewObjects', () => {
  it('tells faces whether planar, vertices, edges and sketch curves with the kinds of their curves, the pieces of both, points of sketches, construction planes and construction curves', () => {
    const empty = new Float32Array(0);
    const face = {
      ...mesh(1, 9),
      edges: [
        {
          edge: 30,
          curve: 'circle' as const,
          indices: new Uint32Array(0),
          tangents: empty,
          curvatures: empty,
          middle: [0, 0, 0] as [number, number, number],
        },
      ],
      vertices: [{ vertex: 40, index: 0 }],
    };
    const frame = { origin: [0, 0, 0] as const, x: [1, 0, 0] as const, y: [0, 1, 0] as const, z: [0, 0, 1] as const };
    const sketch = {
      feature: 5,
      frame,
      curves: [{ entity: 50, curve: null, polylines: [empty], middle: null }],
      points: [{ point: 60, position: [1, 2, 3] as const }],
      regions: [],
      regionGaps: [],
      pieces: [{ name: 55, entity: 50, polyline: empty, middle: [0, 0, 0] as const }],
    };
    const curved = { ...mesh(2, 9), planar: false };
    const plane = { name: 70, frame };
    const helix = {
      name: 80,
      polyline: Float32Array.from([0, 0, 0, 1, 0, 1]),
      middle: [0.5, 0, 0.5] as const,
      points: [
        { name: 81, position: [0, 0, 0] as const },
        { name: 82, position: [1, 0, 1] as const },
      ],
    };
    const edgePiece = {
      name: 35,
      edge: 30,
      polyline: Float32Array.from([1, 0, 0, 0, 1, 0]),
      middle: [0.5, 0.5, 0] as const,
    };
    const composed = composeView(
      EMPTY_VIEW,
      change({ faces: [face, curved], sketches: [sketch], planes: [plane], curves: [helix], edgePieces: [edgePiece] }),
    );
    const objects = viewObjects(composed);
    expect(objects.get(1)).toEqual({ kind: 'face', planar: true, bodies: new Set([9]) });
    expect(objects.get(2)).toEqual({ kind: 'face', planar: false, bodies: new Set([9]) });
    expect(objects.get(70)).toEqual({ kind: 'plane' });
    expect(objects.get(80)).toEqual({ kind: 'curve', closed: false });
    expect(objects.get(81)).toEqual({ kind: 'curvePoint', curve: 80 });
    expect(objects.get(82)).toEqual({ kind: 'curvePoint', curve: 80 });
    expect(objects.get(30)).toEqual({ kind: 'edge', curve: 'circle', closed: false, bodies: new Set([9]) });
    expect(objects.get(40)).toEqual({ kind: 'vertex', bodies: new Set([9]) });
    expect(objects.get(50)).toEqual({ kind: 'sketchCurve', curve: null, closed: false });
    expect(objects.get(60)).toEqual({ kind: 'sketchPoint' });
    expect(objects.get(55)).toEqual({ kind: 'sketchPiece', entity: 50 });
    expect(objects.get(35)).toEqual({ kind: 'edgePiece', edge: 30 });
    // A piece of an edge lies where the kernel reports it, with its middle.
    expect(viewPolylines(composed, 35)).toEqual([[1, 0, 0, 0, 1, 0]]);
    expect(viewMiddle(composed, 35)).toEqual([0.5, 0.5, 0]);
    expect(objects.has(9)).toBe(false);
  });
});

describe('viewObjects of curves', () => {
  it('tells an edge, a curve of a sketch and a construction curve that end where they begin as closed', () => {
    const empty = new Float32Array(0);
    const middle: [number, number, number] = [0, 0, 0];
    const edge = (name: number, indices: readonly number[]) => ({
      edge: name,
      curve: 'circle' as const,
      indices: Uint32Array.from(indices),
      tangents: empty,
      curvatures: empty,
      middle,
    });
    // The corner 3 is the corner 0 once more, as at the seam of a face.
    const face = {
      ...mesh(1, 9),
      positions: Float32Array.from([1, 0, 0, 0, 1, 0, 0, 0, 1, 1, 0, 0]),
      edges: [edge(30, [0, 1, 2, 0]), edge(31, [0, 1, 2, 3]), edge(32, [0, 1, 2])],
    };
    const around = Float32Array.from([1, 0, 0, 0, 1, 0, 1, 0, 0]);
    const along = around.slice(0, 6);
    const curve = (entity: number, polylines: Float32Array<ArrayBuffer>[]) => ({
      entity,
      curve: 'circle' as const,
      polylines,
      middle,
    });
    const frame = { origin: middle, x: [1, 0, 0] as const, y: [0, 1, 0] as const, z: [0, 0, 1] as const };
    const sketch = {
      feature: 5,
      frame,
      curves: [curve(50, [around]), curve(51, [along]), curve(52, [around, along]), curve(53, [])],
      points: [],
      regions: [],
      regionGaps: [],
      pieces: [],
    };
    const curves = [
      { name: 80, polyline: around, middle, points: [] },
      { name: 81, polyline: along, middle, points: [] },
    ];
    const objects = viewObjects(composeView(EMPTY_VIEW, change({ faces: [face], sketches: [sketch], curves })));
    const closed = [...objects].flatMap(([name, object]) => ('closed' in object && object.closed ? [name] : []));
    expect(closed).toEqual([30, 31, 50, 80]);
  });
});

/**
 * A view with the edge 30 and the vertex 40 of a face, the line 50, its piece 52, the text 51 and the point 60 of a
 * sketch.
 */
function shapes(): ComposedView {
  const empty = new Float32Array(0);
  const face = {
    ...mesh(1, 9),
    positions: new Float32Array([0, 0, 0, 1, 2, 3, 4, 5, 6]),
    edges: [
      {
        edge: 30,
        curve: 'line' as const,
        indices: new Uint32Array([1, 2]),
        tangents: empty,
        curvatures: empty,
        middle: [2.5, 3.5, 4.5] as [number, number, number],
      },
    ],
    vertices: [{ vertex: 40, index: 2 }],
  };
  const sketch = {
    feature: 20,
    frame: { origin: [0, 0, 0] as const, x: [1, 0, 0] as const, y: [0, 1, 0] as const, z: [0, 0, 1] as const },
    curves: [
      {
        entity: 50,
        curve: 'line' as const,
        polylines: [new Float32Array([7, 8, 9, 9, 8, 7])],
        middle: [8, 8, 8] as [number, number, number],
      },
      { entity: 51, curve: null, polylines: [new Float32Array([1, 1, 1])], middle: null },
    ],
    points: [{ point: 60, position: [10, 11, 12] as const }],
    regions: [],
    regionGaps: [],
    pieces: [
      {
        name: 52,
        entity: 50,
        polyline: new Float32Array([7, 8, 9, 8, 8, 8]),
        middle: [7.5, 8, 8.5] as [number, number, number],
      },
    ],
  };
  return composeView(EMPTY_VIEW, change({ faces: [face], sketches: [sketch] }));
}

describe('viewPolylines and viewMiddle', () => {
  it('gives the points of edges, vertices, sketch curves and points of sketches, and none for anything else', () => {
    const view = shapes();
    expect(viewPolylines(view, 30)).toEqual([[1, 2, 3, 4, 5, 6]]);
    expect(viewPolylines(view, 40)).toEqual([[4, 5, 6]]);
    expect(viewPolylines(view, 50)).toEqual([[7, 8, 9, 9, 8, 7]]);
    expect(viewPolylines(view, 60)).toEqual([[10, 11, 12]]);
    expect(viewPolylines(view, 52)).toEqual([[7, 8, 9, 8, 8, 8]]);
    expect(viewPolylines(view, 1)).toBeNull();
  });

  it('gives the middle the kernel reports of an edge, a sketch curve and a piece, and a vertex or a point itself', () => {
    const view = shapes();
    expect(viewMiddle(view, 30)).toEqual([2.5, 3.5, 4.5]);
    expect(viewMiddle(view, 50)).toEqual([8, 8, 8]);
    expect(viewMiddle(view, 52)).toEqual([7.5, 8, 8.5]);
    expect(viewMiddle(view, 40)).toEqual(viewPolylines(view, 40)?.[0]);
    expect(viewMiddle(view, 60)).toEqual(viewPolylines(view, 60)?.[0]);
  });

  it('gives no middle of a text, which has no curve, and of what the view does not have', () => {
    const view = shapes();
    expect(viewMiddle(view, 51)).toBeNull();
    expect(viewMiddle(view, 1)).toBeNull();
  });
});

describe('activeView', () => {
  const draft: FeatureDraft = {
    target: null,
    spec: {
      type: 'fillet',
      sets: [],
      sizeKind: 'radius',
      propagate: true,
      propagatesOver: 'bodyAsRounded',
      overflow: 'byConvexity',
      crossSection: { type: 'circular' },
      transition: 'straight',
    },
    awaiting: [],
    previewable: true,
    expressions: [],
    accepted: null,
    previewMode: 'full',
    reference: 'Main',
    preview: { status: 'none' },
  };
  const editing = (preview: PreviewState): Mode => ({ kind: 'editFeature', draft: { ...draft, preview } });
  const shown: PreviewAnswer = {
    status: 'shown',
    feature: null,
    parameters: [],
    connectors: null,
    instances: [],
    seedParameters: [],
    fillet: null,
    curve: null,
    freeform: null,
    manipulator: null,
    changedObjects: [],
  };
  const refused: PreviewAnswer = { status: 'refused', error: { type: 'unsupported', code: 'Edit' } };

  it('keeps the applied model for Ghost and None even if a preview is known', () => {
    for (const previewMode of ['ghost', 'none'] as const) {
      expect(activeView({ kind: 'editFeature', draft: { ...draft, previewMode, preview: shown } })).toBe('Main');
    }
  });

  it('shows the applied part in the model', () => {
    expect(activeView(MODEL_MODE)).toBe('Main');
  });

  it('shows the preview once the kernel previewed the draft', () => {
    expect(activeView(editing({ status: 'pending', previous: null }))).toBe('Main');
    expect(activeView(editing(shown))).toBe('Preview');
  });

  it('keeps showing the previous preview while the next one is pending', () => {
    expect(activeView(editing({ status: 'pending', previous: shown }))).toBe('Preview');
  });

  it('shows the applied part without a preview, or when the kernel refused it', () => {
    expect(activeView(editing({ status: 'none' }))).toBe('Main');
    expect(activeView(editing(refused))).toBe('Main');
    expect(activeView(editing({ status: 'pending', previous: refused }))).toBe('Main');
  });
});

describe('shownAnswer', () => {
  const shown: PreviewAnswer = {
    status: 'shown',
    feature: null,
    parameters: [],
    connectors: null,
    instances: [],
    seedParameters: [],
    fillet: null,
    curve: null,
    freeform: null,
    manipulator: null,
    changedObjects: [],
  };
  const refused: PreviewAnswer = { status: 'refused', error: { type: 'unsupported', code: 'Edit' } };

  it('is the current answer', () => {
    expect(shownAnswer(shown)).toBe(shown);
    expect(shownAnswer(refused)).toBe(refused);
  });

  it('is the previous answer while the next preview is pending', () => {
    expect(shownAnswer({ status: 'pending', previous: shown })).toBe(shown);
    expect(shownAnswer({ status: 'pending', previous: refused })).toBe(refused);
  });

  it('is none before the first answer and without a preview', () => {
    expect(shownAnswer({ status: 'pending', previous: null })).toBeNull();
    expect(shownAnswer({ status: 'none' })).toBeNull();
  });
});

describe('sketchStatus', () => {
  const sketch: Revived<SketchView> = {
    feature: 1,
    space: 'planar',
    frame: { origin: [0, 0, 0], x: [1, 0, 0], y: [0, 1, 0], z: [0, 0, 1] },
    points: [{ name: 2, position: [0, 0, 0], defined: true, derivation: null, copy: null, instance: null }],
    origin: 2,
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

  it('holds its origin and points, and nothing else', () => {
    expect(sketchHolds(sketch, 2)).toBe(true);
    expect(sketchHolds({ ...sketch, origin: 3 }, 3)).toBe(true);
    expect(sketchHolds(sketch, 1)).toBe(false);
  });

  it('is fully defined when every point and entity is', () => {
    expect(sketchStatus(sketch)).toBe('full');
  });

  it('is under-defined when a point moves freely', () => {
    expect(
      sketchStatus({
        ...sketch,
        points: [{ name: 2, position: [0, 0, 0], defined: false, derivation: null, copy: null, instance: null }],
      }),
    ).toBe('under');
  });
});

/** The state of a store that has not started. */
function initial(): AppState {
  const transport = new ScriptedTransport(() => ({ kind: 'transport', failure: 'unreachable' }));
  return createApp({
    transport,
    storage: null,
    library: memoryLibrary(() => 0),
    fonts: memoryFonts(),
    now: () => 0,
    specNames: REGION_NAMES,
    specNumbers: () => [],
    earlier: null,
  }).store.getState();
}

/** The open page of a feature that builds on the view `reference`. */
function page(reference: 'Base' | 'Main'): Mode {
  return {
    kind: 'editFeature',
    draft: {
      target: null,
      spec: {
        type: 'fillet',
        sets: [],
        sizeKind: 'radius',
        propagate: true,
        propagatesOver: 'bodyAsRounded',
        overflow: 'byConvexity',
        crossSection: { type: 'circular' },
        transition: 'straight',
      },
      awaiting: [],
      previewable: true,
      expressions: [],
      accepted: null,
      previewMode: 'ghost',
      reference,
      preview: { status: 'none' },
    },
  };
}

describe('bodyNames and isReady', () => {
  it('lists the bodies of the applied part in its order', () => {
    const bodies = [
      { name: 9, solid: true, faces: [1] },
      { name: 7, solid: false, faces: [] },
    ];
    const main = composeView(EMPTY_VIEW, change({ bodies, faces: [mesh(1, 9)] }));
    expect(bodyNames({ ...initial(), views: { ...EMPTY_VIEWS, Main: main } })).toEqual([9, 7]);
    expect(bodyNames(initial())).toEqual([]);
  });

  it('lists of those bodies the solids only', () => {
    const bodies = [
      { name: 9, solid: true, faces: [1] },
      { name: 7, solid: false, faces: [] },
      { name: 5, solid: true, faces: [] },
    ];
    const main = composeView(EMPTY_VIEW, change({ bodies, faces: [mesh(1, 9)] }));
    expect(solidNames({ ...initial(), views: { ...EMPTY_VIEWS, Main: main } })).toEqual([9, 5]);
    expect(solidNames(initial())).toEqual([]);
  });

  it('lists the bodies a feature builds on while its page is open, not those it creates itself', () => {
    // The part after the edited feature holds the body 9 it created beside the body 7 it builds on.
    const built = { name: 7, solid: true, faces: [] };
    const created = { name: 9, solid: true, faces: [1] };
    const after = composeView(EMPTY_VIEW, change({ bodies: [built, created], faces: [mesh(1, 9)] }));
    const before = composeView(EMPTY_VIEW, change({ bodies: [built] }));
    const views = { ...EMPTY_VIEWS, Main: after, Base: before };
    expect(bodyNames({ mode: page('Base'), views })).toEqual([7]);
    expect(bodyNames({ mode: page('Main'), views })).toEqual([7, 9]);
    expect(bodyNames({ mode: { kind: 'model' }, views })).toEqual([7, 9]);
  });

  it('is ready once the kernel answered and the part is there', () => {
    const ready = { status: 'ready', build: 'test', basePlanes: [] } as const;
    const part = {
      features: [],
      rollback: 0,
      canUndo: false,
      canRedo: false,
      variables: [],
      appearance: { part: null, features: [], faces: [] },
    };
    expect(isReady(initial())).toBe(false);
    expect(isReady({ ...initial(), connection: ready })).toBe(false);
    expect(isReady({ ...initial(), part })).toBe(false);
    expect(isReady({ ...initial(), connection: ready, part })).toBe(true);
  });
});

describe('selectedFeature', () => {
  const sketch = {
    name: 4,
    spec: { type: 'sketch' as const, placement: { type: 'base' as const, plane: 'Top' as const }, flip: false },
    suppressed: false,
    hidden: false,
    consumedBy: null,
    drivers: [],
    status: { type: 'ok' as const },
    warnings: [],
  };
  const part = {
    features: [sketch, { ...sketch, name: 5 }],
    rollback: 2,
    canUndo: false,
    canRedo: false,
    variables: [],
    appearance: { part: null, features: [], faces: [] },
  };

  it('is the one selected feature with its position', () => {
    expect(selectedFeature({ ...initial(), part, selection: [5] })).toEqual({
      feature: { ...sketch, name: 5 },
      index: 1,
    });
  });

  it('names the feature of any object, selected or not: its own, or the one that made the Face', () => {
    const main = composeView(EMPTY_VIEW, change({ faces: [{ ...bounded(1, []), feature: 5 }] }));
    const state = { ...initial(), part, views: { ...EMPTY_VIEWS, Main: main } };
    const made = { feature: { ...sketch, name: 5 }, index: 1 };
    expect([1, 5, 9].map((name) => featureOfObject(state, name))).toEqual([made, made, null]);
    expect(featureOfObject({ ...state, part: null }, 1)).toBeNull();
  });

  it('uses the creator of a single Face only when requested and unambiguous', () => {
    const main = composeView(
      EMPTY_VIEW,
      change({
        faces: [
          { ...bounded(1, []), feature: 5 },
          { ...bounded(2, []), feature: null },
        ],
      }),
    );
    const state = { ...initial(), part, views: { ...EMPTY_VIEWS, Main: main }, selection: [1] };
    expect(selectedFeature(state)).toBeNull();
    expect(selectedFeature(state, 'featureOrFace')).toEqual(selectedFeature({ ...state, selection: [5] }));
    expect(selectedFeature({ ...state, selection: [2] }, 'featureOrFace')).toBeNull();
    expect(selectedFeature({ ...state, selection: [1, 2] }, 'featureOrFace')).toBeNull();
    expect(selectedFeature({ ...state, selection: [5] }, 'featureOrFace')).toEqual(
      selectedFeature({ ...state, selection: [5] }),
    );
  });

  it('is none for no selection, several, an object that is no feature, or without a part', () => {
    expect(selectedFeature({ ...initial(), part, selection: [] })).toBeNull();
    expect(selectedFeature({ ...initial(), part, selection: [4, 5] })).toBeNull();
    expect(selectedFeature({ ...initial(), part, selection: [99] })).toBeNull();
    expect(selectedFeature({ ...initial(), selection: [4] })).toBeNull();
  });
});
