import { type ComposedView, EMPTY_VIEW, EMPTY_VIEWS, type ModelViews } from '@purrametric/protocol';
import { describe, expect, it } from 'vitest';

import { type ShownMap, valuesOnMeshes, viewsOfMap } from './shown-meshes';

/** A main view of the faces given, each with one triangle whose first corner lies at the height given. */
function view(heights: Readonly<Record<number, number>>): ComposedView {
  const faces = Object.entries(heights).map(([name, height]) => {
    const face = Number(name);
    const flat = Float32Array.from([0, 0, 1, 0, 0, 1, 0, 0, 1]);
    const mesh = {
      face,
      body: 1,
      feature: 2,
      planar: false,
      positions: Float32Array.from([0, 0, height, 1, 0, 0, 0, 1, 0]),
      normals: flat,
      sideNormals: flat,
      triangles: Uint32Array.from([0, 1, 2]),
      edges: [],
      vertices: [],
    };
    return [face, mesh] as const;
  });
  return { ...EMPTY_VIEW, faces: new Map(faces) };
}

/** A map answered for `views` of the shape `viewsShape`. */
function answered(views: ModelViews, viewsShape: number): ShownMap {
  return { value: { type: 'normalMap', map: { faces: [] } }, views, viewsShape };
}

/** One value over the one triangle of a face. */
const own = (face: number) => ({ face, levels: Uint8Array.from([0]), values: Float32Array.from([1, 0, 0]) });

describe('viewsOfMap', () => {
  const coarse: ModelViews = { ...EMPTY_VIEWS, Main: view({ 5: 0 }) };
  const finer: ModelViews = { ...EMPTY_VIEWS, Main: view({ 5: 0.1 }) };

  it('keeps the meshes of the map where only the meshes changed', () => {
    expect(viewsOfMap(finer, 3, answered(coarse, 3))).toBe(coarse);
  });

  it('shows a changed model at once, and the meshes as they are without a map', () => {
    expect(viewsOfMap(finer, 4, answered(coarse, 3))).toBe(finer);
    expect(viewsOfMap(finer, 3, null)).toBe(finer);
  });
});

describe('valuesOnMeshes', () => {
  it('gives a face its values while it is shown in the mesh they are of, also where that came again', () => {
    const mapped = view({ 5: 0, 6: 0, 7: 0 });
    const [five, six, seven] = [own(5), own(6), own(7)];
    // 5 came again as it was, 6 changed, 7 is gone, 8 is new.
    expect(valuesOnMeshes([five, six, seven], mapped, view({ 5: 0, 6: 0.5, 8: 0 }))).toEqual(new Map([[5, five]]));
    expect([...valuesOnMeshes([five, six, seven], mapped, mapped).keys()]).toEqual([5, 6, 7]);
  });
});
