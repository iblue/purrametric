import type { FaceMesh, ModelView, Revived, SketchView } from '@purrametric/protocol';
import { describe, expect, it } from 'vitest';

import { type FeatureDraft, type Mode, MODEL_MODE, type PreviewAnswer, type PreviewState } from './mode';
import { shownAnswer, sketchStatus, viewChoice } from './selectors';
import { bodyOfFace, composeView, EMPTY_VIEW, fullModelView, isTopologyOf, sketchOfRegion, viewObjects } from './views';

/** A face mesh without triangles; the composition never looks into meshes. */
function mesh(face: number, body: number): Revived<FaceMesh> {
  const empty = new Float32Array(0);
  return {
    face,
    body,
    planar: true,
    positions: empty,
    normals: empty,
    sideNormals: empty,
    triangles: new Uint32Array(0),
    edges: [],
    vertices: [],
  };
}

function change(partial: Partial<Revived<ModelView>>): Revived<ModelView> {
  return { kind: 'Main', reset: false, bodies: [], faces: [], removedFaces: [], sketches: [], ...partial };
}

describe('composeView', () => {
  it('adds, replaces and removes faces', () => {
    const first = composeView(EMPTY_VIEW, change({ faces: [mesh(1, 9), mesh(2, 9)] }));
    const replacement = mesh(2, 9);
    const second = composeView(first, change({ faces: [replacement], removedFaces: [1] }));
    expect([...second.faces.keys()]).toEqual([2]);
    expect(second.faces.get(2)).toBe(replacement);
    expect(first.faces.size).toBe(2);
  });

  it('drops everything on a reset', () => {
    const first = composeView(EMPTY_VIEW, change({ faces: [mesh(1, 9)] }));
    expect([...composeView(first, change({ reset: true, faces: [mesh(3, 9)] })).faces.keys()]).toEqual([3]);
  });

  it('gives the whole view as one reset', () => {
    const view = composeView(EMPTY_VIEW, change({ faces: [mesh(1, 9)] }));
    const full = fullModelView('Preview', view);
    expect(full.reset).toBe(true);
    expect(full.kind).toBe('Preview');
    expect(full.faces.map((face) => face.face)).toEqual([1]);
  });

  it('finds the body of a face and the sketch of a region', () => {
    const empty = new Float32Array(0);
    const view = composeView(
      EMPTY_VIEW,
      change({
        faces: [mesh(1, 9)],
        sketches: [
          {
            feature: 20,
            frame: { origin: [0, 0, 0], x: [1, 0, 0], y: [0, 1, 0], z: [0, 0, 1] },
            curves: [],
            regions: [{ name: 21, positions: empty, triangles: new Uint32Array(0) }],
          },
        ],
      }),
    );
    expect(bodyOfFace(view, 1)).toBe(9);
    expect(bodyOfFace(view, 2)).toBeNull();
    expect(sketchOfRegion(view, 21)).toBe(20);
    expect(sketchOfRegion(view, 1)).toBeNull();
  });
});

describe('isTopologyOf', () => {
  it('knows the faces of the view and the edges and vertices of their meshes, nothing else', () => {
    const empty = new Float32Array(0);
    const face = {
      ...mesh(1, 9),
      edges: [{ edge: 30, curve: 'line' as const, indices: new Uint32Array(0), tangents: empty, curvatures: empty }],
      vertices: [{ vertex: 40, index: 0 }],
    };
    const view = composeView(EMPTY_VIEW, change({ faces: [face] }));
    expect([1, 30, 40].map((name) => isTopologyOf(view, name))).toEqual([true, true, true]);
    // The body and a name the view does not have.
    expect([9, 2].map((name) => isTopologyOf(view, name))).toEqual([false, false]);
  });
});

describe('viewObjects', () => {
  it('tells faces, vertices, edges and sketch curves with the kinds of their curves', () => {
    const empty = new Float32Array(0);
    const face = {
      ...mesh(1, 9),
      edges: [{ edge: 30, curve: 'circle' as const, indices: new Uint32Array(0), tangents: empty, curvatures: empty }],
      vertices: [{ vertex: 40, index: 0 }],
    };
    const frame = { origin: [0, 0, 0] as const, x: [1, 0, 0] as const, y: [0, 1, 0] as const, z: [0, 0, 1] as const };
    const sketch = { feature: 5, frame, curves: [{ entity: 50, curve: null, polyline: empty }], regions: [] };
    const objects = viewObjects(composeView(EMPTY_VIEW, change({ faces: [face], sketches: [sketch] })));
    expect(objects.get(1)).toEqual({ kind: 'face' });
    expect(objects.get(30)).toEqual({ kind: 'edge', curve: 'circle' });
    expect(objects.get(40)).toEqual({ kind: 'vertex' });
    expect(objects.get(50)).toEqual({ kind: 'sketchCurve', curve: null });
    expect(objects.has(9)).toBe(false);
  });
});

describe('viewChoice', () => {
  const draft: FeatureDraft = {
    target: null,
    insertAt: 0,
    spec: { type: 'fillet', sets: [], propagate: true },
    awaiting: [],
    preview: { status: 'none' },
  };
  const editing = (preview: PreviewState): Mode => ({ kind: 'editFeature', draft: { ...draft, preview } });
  const shown: PreviewAnswer = { status: 'shown', feature: null };
  const refused: PreviewAnswer = { status: 'refused', error: { type: 'unsupported', code: 'Edit' } };

  it('shows the applied part in the model', () => {
    expect(viewChoice(MODEL_MODE)).toEqual({ active: 'Main', ghost: null });
  });

  it('shows the preview once the kernel previewed the draft', () => {
    expect(viewChoice(editing({ status: 'pending', previous: null })).active).toBe('Main');
    expect(viewChoice(editing(shown)).active).toBe('Preview');
  });

  it('keeps showing the previous preview while the next one is pending', () => {
    expect(viewChoice(editing({ status: 'pending', previous: shown })).active).toBe('Preview');
  });

  it('shows the applied part without a preview, or when the kernel refused it', () => {
    expect(viewChoice(editing({ status: 'none' })).active).toBe('Main');
    expect(viewChoice(editing(refused)).active).toBe('Main');
    expect(viewChoice(editing({ status: 'pending', previous: refused })).active).toBe('Main');
  });
});

describe('shownAnswer', () => {
  const shown: PreviewAnswer = { status: 'shown', feature: null };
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
    frame: { origin: [0, 0, 0], x: [1, 0, 0], y: [0, 1, 0], z: [0, 0, 1] },
    points: [{ name: 2, position: [0, 0, 0], defined: true, derivation: null }],
    origin: 2,
    entities: [],
    constraints: [],
    regions: [],
    created: [],
    conflicting: [],
    derivations: [],
    canUndo: false,
    canRedo: false,
  };

  it('is fully defined when every point and entity is', () => {
    expect(sketchStatus(sketch)).toBe('full');
  });

  it('is under-defined when a point moves freely', () => {
    expect(
      sketchStatus({ ...sketch, points: [{ name: 2, position: [0, 0, 0], defined: false, derivation: null }] }),
    ).toBe('under');
  });

  it('is over-constrained when constraints contradict', () => {
    expect(sketchStatus({ ...sketch, conflicting: [3] })).toBe('over');
  });
});
