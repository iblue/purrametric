import { describe, expect, it } from 'vitest';

import { pointAt } from '../math/vec3';
import type { CageDisplay, CagePickKind, ScreenPoint, Vec3 } from '../api';
import type { CameraPose, Viewport } from '../camera/camera';
import { depthReach, orbit, ScreenProjection, standardOrientation } from '../camera/camera';
import { CageModel } from '../scene/cage-model';
import { SubdSurface } from '../scene/subd-surface';
import { cubeCage, cubeEdge, edgeId, faceId, quadMesh, vertexId } from '../testing/cage-fixtures';
import type { CagePickScene } from './cage-picking';
import { CAGE_EDGE_PICK_RADIUS, CAGE_VERTEX_PICK_RADIUS, pickCage, pickCageBox } from './cage-picking';
import type { PickCamera } from './picking';

const VIEWPORT: Viewport = { width: 1000, height: 1000 };

/**
 * From the front, right and top, turned a little about the vertical, at the cube's centre, 40 mm across the view: the
 * vertex farthest from the viewer lies inside the cube's image, away from the nearest, which in a true isometric view
 * lies on it.
 */
const ISOMETRIC: CameraPose = orbit(
  { orientation: standardOrientation('isometric'), target: [5, 5, 5], height: 40 },
  20,
  0,
  [5, 5, 5],
);

/** From above, a little beside the cube's centre so that no corner lies on a pixel boundary. */
const TOP: CameraPose = { orientation: standardOrientation('top'), target: [5.013, 5.017, 5], height: 40 };

const camera = (pose: CameraPose): PickCamera => ({ pose, viewport: VIEWPORT, reach: depthReach(pose, null) });
const screenOf = (pose: CameraPose, p: Vec3): ScreenPoint => new ScreenProjection(pose, VIEWPORT).point(p);
const kinds = (...k: CagePickKind[]): ReadonlySet<CagePickKind> => new Set(k);
const ALL = kinds('cageVertex', 'cageEdge', 'cageFace');

function sceneOf(display: CageDisplay, surface: ReturnType<typeof quadMesh>[] = []): CagePickScene {
  const holder = new SubdSurface();
  holder.replaceAll(surface);
  return { model: new CageModel(cubeCage()), surface: holder, display, facesHide: true };
}

/** The vertex of the cube farthest from the viewer in the isometric view, and where it lies. */
function hiddenCorner(): { vertex: number; position: Vec3 } {
  const model = new CageModel(cubeCage());
  const projection = new ScreenProjection(ISOMETRIC, VIEWPORT);
  const depthOf = (v: number): number => projection.depth(...pointAt(model.positions, v));
  let vertex = 0;
  for (let v = 1; v < 8; v++) {
    if (depthOf(v) < depthOf(vertex)) {
      vertex = v;
    }
  }
  return { vertex, position: pointAt(model.positions, vertex) };
}

/** A square mesh in the plane z = `z` over the footprint of the cube and a margin, on the cage face `face`. */
const slab = (id: number, z: number, face: number) =>
  quadMesh(
    id,
    [
      [-2, -2, z],
      [12, -2, z],
      [12, 12, z],
      [-2, 12, z],
    ],
    face,
  );

describe('pickCage: vertices, edges, faces in this order', () => {
  const scene = sceneOf('box');

  it('takes the vertex within its radius before the edge and the face that lie under it', () => {
    const at = screenOf(ISOMETRIC, [10, 0, 10]);
    const hit = pickCage(scene, camera(ISOMETRIC), { x: at.x + 3, y: at.y - 2 }, ALL, null);
    expect(hit?.kind).toBe('cageVertex');
    expect(hit?.id).toBe(vertexId(5));
    expect(hit?.point).toEqual([10, 0, 10]);
  });

  it('takes the nearest vertex when two lie within the radius', () => {
    const a = screenOf(ISOMETRIC, [10, 0, 10]);
    // Vertex 5 (10, 0, 10) and vertex 7 (10, 10, 10) lie far apart on the screen: take a point near 7.
    const b = screenOf(ISOMETRIC, [10, 10, 10]);
    expect(Math.hypot(a.x - b.x, a.y - b.y)).toBeGreaterThan(2 * CAGE_VERTEX_PICK_RADIUS);
    expect(pickCage(scene, camera(ISOMETRIC), { x: b.x + 1, y: b.y }, kinds('cageVertex'), null)?.id).toBe(vertexId(7));
  });

  it('takes the edge within its radius where no vertex is near, with the point of the edge nearest to the pointer', () => {
    const middle = screenOf(ISOMETRIC, [10, 5, 10]);
    const hit = pickCage(scene, camera(ISOMETRIC), middle, ALL, null);
    expect(hit?.kind).toBe('cageEdge');
    expect(hit?.id).toBe(edgeId(cubeEdge(5, 7)));
    expect(hit?.point[0]).toBeCloseTo(10, 4);
    expect(hit?.point[1]).toBeCloseTo(5, 3);
    expect(hit?.point[2]).toBeCloseTo(10, 4);
  });

  it('takes an edge within the edge radius and not beyond it, and then the face under the pointer', () => {
    const pose = ISOMETRIC;
    const middle = screenOf(pose, [10, 5, 10]);
    // The edge runs along y; across it on the screen is perpendicular to its image. Offset along the screen's up.
    const up = screenOf(pose, [10, 5, 10.5]);
    const step = Math.hypot(up.x - middle.x, up.y - middle.y);
    const along = (pixels: number): ScreenPoint => ({
      x: middle.x + ((up.x - middle.x) / step) * pixels,
      y: middle.y + ((up.y - middle.y) / step) * pixels,
    });
    expect(pickCage(scene, camera(pose), along(CAGE_EDGE_PICK_RADIUS - 1), kinds('cageEdge'), null)?.kind).toBe(
      'cageEdge',
    );
    expect(pickCage(scene, camera(pose), along(CAGE_EDGE_PICK_RADIUS + 2), kinds('cageEdge'), null)).toBeNull();
    expect(pickCage(scene, camera(pose), along(-CAGE_EDGE_PICK_RADIUS - 2), ALL, null)?.kind).toBe('cageFace');
  });

  it('takes the nearest face under the pointer, with the point hit', () => {
    const hit = pickCage(scene, camera(TOP), screenOf(TOP, [3.3, 6.6, 10]), ALL, null);
    expect(hit?.kind).toBe('cageFace');
    expect(hit?.id).toBe(faceId(1));
    expect(hit?.point[2]).toBeCloseTo(10, 4);
    expect(hit?.point[0]).toBeCloseTo(3.3, 3);
  });

  it('takes only the kinds asked', () => {
    const on = screenOf(TOP, [3.3, 6.6, 10]);
    expect(pickCage(scene, camera(TOP), on, kinds('cageVertex', 'cageEdge'), null)).toBeNull();
    expect(pickCage(scene, camera(TOP), on, kinds(), null)).toBeNull();
    const corner = screenOf(TOP, [0, 0, 10]);
    expect(pickCage(scene, camera(TOP), corner, kinds('cageFace'), null)?.kind).toBe('cageFace');
  });

  it('takes nothing beside the cage', () => {
    expect(pickCage(scene, camera(TOP), { x: 5, y: 5 }, ALL, null)).toBeNull();
  });
});

describe('pickCage: elements on one line of sight', () => {
  it('takes the one nearer to the viewer, where nothing hides either: the top vertex over the bottom one', () => {
    const scene = sceneOf('both');
    // From above the vertices (10, 10, 0) and (10, 10, 10) have one image; the first has the lower index.
    const at = screenOf(TOP, [10, 10, 10]);
    expect(pickCage(scene, camera(TOP), at, kinds('cageVertex'), null)?.id).toBe(vertexId(7));
    const edge = screenOf(TOP, [5, 0, 10]);
    expect(pickCage(scene, camera(TOP), edge, kinds('cageEdge'), null)?.id).toBe(edgeId(cubeEdge(4, 5)));
    // From below it is the other way round.
    const below: CameraPose = { ...TOP, orientation: standardOrientation('bottom') };
    expect(pickCage(scene, camera(below), screenOf(below, [10, 10, 0]), kinds('cageVertex'), null)?.id).toBe(
      vertexId(3),
    );
  });
});

describe('pickCage: what is hidden is not taken', () => {
  it('does not take a vertex or edge behind the faces of the cage in box, but takes them where nothing hides them', () => {
    const { vertex, position } = hiddenCorner();
    const at = screenOf(ISOMETRIC, position);
    expect(pickCage(sceneOf('box'), camera(ISOMETRIC), at, kinds('cageVertex'), null)).toBeNull();
    // The edges at the hidden vertex are hidden too, but one of them near its far end shows the face in front.
    const edgeAt = screenOf(ISOMETRIC, [position[0] === 0 ? 2 : 8, position[1], position[2]]);
    const edge = pickCage(sceneOf('box'), camera(ISOMETRIC), edgeAt, kinds('cageEdge'), null);
    expect(edge === null || edge.id !== edgeId(cubeEdge(vertex, vertex ^ 1))).toBe(true);
    // In both there is no surface: the cage's faces are not drawn, so they hide nothing.
    expect(pickCage(sceneOf('both'), camera(ISOMETRIC), at, kinds('cageVertex'), null)?.id).toBe(vertexId(vertex));
  });

  it('takes what the faces would hide where they hide nothing: in a wireframe', () => {
    const { vertex, position } = hiddenCorner();
    const wire = { ...sceneOf('box'), facesHide: false };
    const at = screenOf(ISOMETRIC, position);
    expect(pickCage(wire, camera(ISOMETRIC), at, kinds('cageVertex'), null)?.id).toBe(vertexId(vertex));
    const everything = { left: 0, top: 0, right: 1000, bottom: 1000 };
    expect(pickCageBox(wire, camera(ISOMETRIC), everything, ALL, true, null).vertices.length).toBe(8);
  });

  it('takes the top edge, not the bottom one that lies under it, from above in box', () => {
    const at = screenOf(TOP, [5, 0, 10]);
    const hit = pickCage(sceneOf('box'), camera(TOP), at, kinds('cageEdge'), null);
    expect(hit?.id).toBe(edgeId(cubeEdge(4, 5)));
  });

  it('is hidden by the surface in both and smooth, not by the faces of the cage', () => {
    // A slab through the middle of the cube hides the bottom vertices from above, not the top ones.
    const surface = [slab(1, 5, 1)];
    for (const display of ['both', 'smooth'] as const) {
      const scene = sceneOf(display, surface);
      expect(pickCage(scene, camera(TOP), screenOf(TOP, [3, 3, 0]), kinds('cageEdge'), null)).toBeNull();
      const top = screenOf(TOP, [10, 0, 10]);
      expect(pickCage(scene, camera(TOP), top, kinds('cageVertex'), null)?.id).toBe(vertexId(5));
      // The bottom vertex under it is not taken even where the pointer is nearer to it.
      expect(pickCage(scene, camera(TOP), screenOf(TOP, [0.2, 0.1, 0]), kinds('cageVertex'), null)?.id).toBe(
        vertexId(4),
      );
    }
  });

  it('takes no vertex a section cuts away, and sees the cut cage through the section', () => {
    const section = { normal: [0, 0, 1] as Vec3, offset: 8 };
    const top = screenOf(TOP, [10, 0, 10]);
    expect(pickCage(sceneOf('box'), camera(TOP), top, kinds('cageVertex'), section)?.id).not.toBe(vertexId(5));
    expect(pickCage(sceneOf('box'), camera(TOP), top, kinds('cageVertex'), null)?.id).toBe(vertexId(5));
  });
});

describe('pickCage: faces in each display', () => {
  const surface = [slab(1, 10, 1), slab(2, 0, 0)];

  it('takes the cage face the ray meets first in box and both, drawn or not', () => {
    for (const display of ['box', 'both'] as const) {
      const scene = sceneOf(display, surface);
      expect(pickCage(scene, camera(TOP), screenOf(TOP, [2, 3, 10]), kinds('cageFace'), null)?.id).toBe(faceId(1));
    }
  });

  it('takes the cage face of the surface triangle the ray meets first in smooth, from the mapping of the triangles', () => {
    const scene = sceneOf('smooth', [slab(1, 5, 3), slab(2, 0, 0)]);
    const hit = pickCage(scene, camera(TOP), screenOf(TOP, [2, 3, 5]), kinds('cageFace'), null);
    expect(hit?.id).toBe(faceId(3));
    expect(hit?.point[2]).toBeCloseTo(5, 4);
    // Without a surface under the pointer the cage face is not taken, though the cage has one there.
    expect(pickCage(sceneOf('smooth'), camera(TOP), screenOf(TOP, [2, 3, 5]), kinds('cageFace'), null)).toBeNull();
  });

  it('takes no face for a triangle whose cage face is gone', () => {
    const scene = sceneOf('smooth', [slab(1, 5, 99)]);
    expect(pickCage(scene, camera(TOP), screenOf(TOP, [2, 3, 5]), kinds('cageFace'), null)).toBeNull();
  });
});

describe('pickCageBox', () => {
  const everything = { left: 0, top: 0, right: 1000, bottom: 1000 };

  it('takes every vertex inside the rectangle and every edge and face whose vertices are all inside', () => {
    const scene = sceneOf('box');
    const all = pickCageBox(scene, camera(ISOMETRIC), everything, ALL, false, null);
    expect(all.vertices.length).toBe(8);
    expect(all.edges.length).toBe(12);
    expect(all.faces.length).toBe(6);
    expect(new Set(all.vertices)).toEqual(new Set(Array.from({ length: 8 }, (_, i) => vertexId(i))));
    // The corner at x = 0, y = 0, z = 10 and the rectangle around only the top face's corners in the top view.
    const corners = [
      [0, 0],
      [10, 0],
      [10, 10],
      [0, 10],
    ].map(([x, y]) => screenOf(TOP, [x ?? 0, y ?? 0, 10]));
    const rectangle = {
      left: Math.min(...corners.map((c) => c.x)) - 3,
      right: Math.max(...corners.map((c) => c.x)) + 3,
      top: Math.min(...corners.map((c) => c.y)) - 3,
      bottom: Math.max(...corners.map((c) => c.y)) + 3,
    };
    const top = pickCageBox(scene, camera(TOP), rectangle, ALL, false, null);
    // From above the bottom vertices lie under the top ones: all eight are inside, so are all edges and faces.
    expect(top.vertices.length).toBe(8);
    // A rectangle around half of the cube takes only what is entirely in it.
    const half = { ...rectangle, right: (rectangle.left + rectangle.right) / 2 };
    const left = pickCageBox(scene, camera(TOP), half, ALL, false, null);
    expect(left.vertices.length).toBe(4);
    expect(left.edges.length).toBe(4);
    expect(left.faces.length).toBe(1);
  });

  it('takes only the kinds asked, and none from an empty rectangle', () => {
    const scene = sceneOf('box');
    const vertices = pickCageBox(scene, camera(ISOMETRIC), everything, kinds('cageVertex'), false, null);
    expect([vertices.vertices.length, vertices.edges.length, vertices.faces.length]).toEqual([8, 0, 0]);
    const none = pickCageBox(scene, camera(ISOMETRIC), { left: 0, top: 0, right: 3, bottom: 3 }, ALL, false, null);
    expect([none.vertices, none.edges, none.faces]).toEqual([[], [], []]);
  });

  it('with visibleOnly leaves out what the cage faces hide in box: the far vertex, its edges, the faces behind', () => {
    const { vertex } = hiddenCorner();
    const hits = pickCageBox(sceneOf('box'), camera(ISOMETRIC), everything, ALL, true, null);
    expect(hits.vertices.length).toBe(7);
    expect(hits.vertices).not.toContain(vertexId(vertex));
    // The three edges at the hidden vertex are hidden by the faces in front of them.
    expect(hits.edges.length).toBe(9);
    // Three faces turn their fronts to the viewer; the three behind them are hidden.
    expect(hits.faces.length).toBe(3);
  });

  it('with visibleOnly takes everything where nothing hides it: in both without a surface', () => {
    const hits = pickCageBox(sceneOf('both'), camera(ISOMETRIC), everything, ALL, true, null);
    expect([hits.vertices.length, hits.edges.length, hits.faces.length]).toEqual([8, 12, 6]);
  });

  it('with visibleOnly is hidden by the surface in both and smooth', () => {
    const slabs = [slab(1, 5, 1)];
    for (const display of ['both', 'smooth'] as const) {
      const hits = pickCageBox(sceneOf(display, slabs), camera(TOP), everything, kinds('cageVertex'), true, null);
      // From above the slab through the middle hides the four bottom vertices.
      expect(hits.vertices.length).toBe(4);
      expect(hits.vertices).toContain(vertexId(4));
      expect(hits.vertices).not.toContain(vertexId(0));
    }
  });

  it('takes no element a section cuts away', () => {
    const section = { normal: [0, 0, 1] as Vec3, offset: 8 };
    const hits = pickCageBox(sceneOf('both'), camera(ISOMETRIC), everything, kinds('cageVertex'), false, section);
    expect(hits.vertices.length).toBe(4);
    expect(hits.vertices).not.toContain(vertexId(4));
  });
});
