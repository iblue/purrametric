import type { FaceMesh, ModelView, Revived, SketchView } from '@purrametric/protocol';
import { describe, expect, it } from 'vitest';

import { MODEL_MODE } from './mode';
import { sketchStatus, viewChoice } from './selectors';
import { bodyOfFace, composeView, EMPTY_VIEW, fullModelView, sketchOfRegion } from './views';

/** A face mesh without triangles; the composition never looks into meshes. */
function mesh(face: number, body: number): Revived<FaceMesh> {
  const empty = new Float32Array(0);
  return {
    face,
    body,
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

describe('viewChoice', () => {
  it('shows the applied part in the model', () => {
    expect(viewChoice(MODEL_MODE)).toEqual({ active: 'Main', ghost: null });
  });

  it('shows the preview once the kernel previewed the draft', () => {
    const draft = {
      target: null,
      insertAt: 0,
      spec: { type: 'fillet' as const, sets: [], propagate: true },
      preview: { status: 'pending' as const },
    };
    expect(viewChoice({ kind: 'editFeature', draft }).active).toBe('Main');
    expect(
      viewChoice({ kind: 'editFeature', draft: { ...draft, preview: { status: 'shown', feature: null } } }).active,
    ).toBe('Preview');
  });
});

describe('sketchStatus', () => {
  const sketch: Revived<SketchView> = {
    feature: 1,
    frame: { origin: [0, 0, 0], x: [1, 0, 0], y: [0, 1, 0], z: [0, 0, 1] },
    points: [{ name: 2, position: [0, 0, 0], defined: true }],
    entities: [],
    constraints: [],
    regions: [],
    created: [],
    conflicting: [],
    canUndo: false,
    canRedo: false,
  };

  it('is fully defined when every point and entity is', () => {
    expect(sketchStatus(sketch)).toBe('full');
  });

  it('is under-defined when a point moves freely', () => {
    expect(sketchStatus({ ...sketch, points: [{ name: 2, position: [0, 0, 0], defined: false }] })).toBe('under');
  });

  it('is over-constrained when constraints contradict', () => {
    expect(sketchStatus({ ...sketch, conflicting: [3] })).toBe('over');
  });
});
