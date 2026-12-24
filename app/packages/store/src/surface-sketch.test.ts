import type { LaidFacesView, Revived, SketchView, SurfaceSketchView } from '@purrametric/protocol';
import { describe, expect, it } from 'vitest';

import { keptFlat } from './surface-sketch';

/** Laid Faces of one triangle, its arrays views on one shared buffer as an envelope holds them. */
function laidInEnvelope(): Revived<LaidFacesView> {
  const envelope = new ArrayBuffer(256);
  return {
    faces: [
      {
        face: 7,
        flat: new Float32Array(envelope, 0, 6).fill(1),
        positions: new Float32Array(envelope, 24, 9).fill(2),
        normals: new Float32Array(envelope, 60, 9).fill(3),
        sideNormals: new Float32Array(envelope, 96, 9).fill(4),
        triangles: new Uint32Array(envelope, 132, 3),
        outline: [new Uint32Array(envelope, 144, 4)],
        changes: new Float32Array(6).fill(5),
      },
    ],
    joins: [new Float32Array(envelope, 160, 4)],
    ends: [new Float32Array(envelope, 176, 4)],
  };
}

/** A sketch view of the given surface, the rest of no concern here. */
function sketchWith(surface: Revived<SurfaceSketchView> | null): Revived<SketchView> {
  return {
    feature: 1,
    space: 'planar',
    frame: { origin: [0, 0, 0], x: [1, 0, 0], y: [0, 1, 0], z: [0, 0, 1] },
    points: [],
    origin: 2,
    entities: [],
    constraints: [],
    regions: [],
    created: [],
    previewed: [],
    derivations: [],
    patterns: [],
    canUndo: false,
    canRedo: false,
    revision: 0,
    surface,
  };
}

describe('keptFlat', () => {
  it('keeps nothing of a sketch in a plane, or of a reply that does not lay the Faces', () => {
    expect(keptFlat(sketchWith(null))).toBeNull();
    const surface = {
      laid: null,
      turns: [],
      cut: null,
      faceCount: 1,
      largestStrain: null,
      largestAngleChange: null,
      goesAround: true,
    };
    expect(keptFlat(sketchWith(surface))).toBeNull();
  });

  it('keeps the laid Faces in arrays of their own, apart from the envelope', () => {
    const laid = laidInEnvelope();
    const surface = {
      laid,
      turns: [],
      cut: null,
      faceCount: 1,
      largestStrain: null,
      largestAngleChange: null,
      goesAround: false,
    };
    const sketch = sketchWith(surface);
    const kept = keptFlat(sketch)?.laid;
    expect(keptFlat(sketch)?.frame).toBe(sketch.frame);
    expect(kept).toEqual(laid);
    const [face] = kept?.faces ?? [];
    const [sent] = laid.faces;
    expect(face?.flat.buffer).not.toBe(sent?.flat.buffer);
    expect(face?.sideNormals.buffer).not.toBe(sent?.sideNormals.buffer);
    expect(face?.outline[0]?.buffer).not.toBe(sent?.outline[0]?.buffer);
    expect(kept?.ends[0]?.buffer).not.toBe(laid.ends[0]?.buffer);
  });
});
