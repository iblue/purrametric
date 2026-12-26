import { describe, expect, it } from 'vitest';

import type { PickHit, PickKind, Placement, Pose, ScreenPoint, Vec3 } from '../api';
import { AssemblyScene, type PlacedUnit } from '../scene/assembly-scene';
import type { CameraPose, Viewport } from '../camera/camera';
import { depthReach, ScreenProjection, screenRay, standardOrientation } from '../camera/camera';
import type { PlaneShape } from '../scene/plane-shapes';
import { basePlaneShape, constructionPlaneShape } from '../scene/plane-shapes';
import { assembleViewGeometry } from '../scene/view-geometry';
import type { ViewGeometry } from '../scene/view-geometry';
import { ViewState } from '../scene/view-state';
import { assembleDebugGeometry } from '../scene/debug-geometry';
import {
  BASE_PLANES,
  cube,
  debugPoints,
  debugPolyline,
  debugQuad,
  debugValue,
  composedView,
  squareSketch,
  straightEdgePiece,
  straightPiece,
} from '../testing/fixtures';
import { near } from '../testing/matchers';
import type { NearOnScreen, PickCamera } from './picking';
import {
  curveDepth,
  EDGE_PICK_RADIUS,
  faceAt,
  nearestMeshHit,
  nearestPlacedHit,
  nearestPlacedOnScreen,
  nearestPlaneHit,
  nearestPolyline,
  occlusion,
  occlusionTolerance,
  pick,
  POINT_PICK_RADIUS,
} from './picking';

const VIEWPORT: Viewport = { width: 1000, height: 1000 };
const ALL: ReadonlySet<PickKind> = new Set(['face', 'edge', 'vertex', 'region', 'sketchCurve', 'basePlane', 'plane']);

/** Looking down from the top at the origin, 100 mm across the view: one pixel is 0.1 mm. */
const TOP: CameraPose = { orientation: standardOrientation('top'), target: [0, 0, 0], height: 100 };

function camera(pose: CameraPose): PickCamera {
  return { pose, viewport: VIEWPORT, reach: depthReach(pose, null) };
}

/** The screen position of a world point. */
function screen(pose: CameraPose, p: Vec3): ScreenPoint {
  return new ScreenProjection(pose, VIEWPORT).point(p);
}

function geometryOf(change: Parameters<typeof composedView>[0]): ViewGeometry {
  const view = new ViewState();
  view.set(composedView(change));
  return assembleViewGeometry(view);
}

function picked(hit: PickHit | null): string {
  if (hit === null) {
    return 'none';
  }
  if (hit.kind === 'basePlane') {
    return `basePlane ${hit.plane}`;
  }
  if (hit.kind === 'origin') {
    return 'origin';
  }
  if (hit.kind === 'debug') {
    const object = hit.object === null ? '' : ` ${hit.object.kind} ${hit.object.index}`;
    return `debug ${hit.value}.${hit.shape}${object}`;
  }
  if (hit.kind === 'placement') {
    return `placement ${hit.placement} ${hit.object} ${hit.name}`;
  }
  return `${hit.kind} ${hit.name}`;
}

describe('pick', () => {
  const { body, faces } = cube([-10, -10, 0], [10, 10, 20]);
  const geometry = geometryOf({ bodies: [body], faces });

  it('takes the face nearest to the camera, with the point hit', () => {
    const hit = pick(geometry, [], null, ALL, camera(TOP), screen(TOP, [2, 3, 20]), true);
    expect(picked(hit)).toBe('face 11');
    expect(hit?.point[2]).toBeCloseTo(20, 6);
    expect(hit?.point[0]).toBeCloseTo(2, 6);
  });

  it('takes no face, edge or vertex a section cuts away, and takes a cap at the plane, hiding what lies behind', () => {
    // Cut at z = 10: the top face (z = 20) and its edges are gone; the back of the bottom face (z = 0), seen through
    // the cut, is the cap, which lies at the plane and hides the edges of the bottom face.
    const section = { normal: [0, 0, 1] as Vec3, offset: 10 };
    const face = pick(geometry, [], null, ALL, camera(TOP), screen(TOP, [2, 3, 20]), true, section);
    expect(picked(face)).toBe('face 10');
    expect(face?.point[2]).toBeCloseTo(10, 6);
    const behindCap = pick(geometry, [], null, ALL, camera(TOP), screen(TOP, [0, 10 - 0.3, 20]), true, section);
    expect(picked(behindCap)).toBe('face 10');
    // Seen from below, the bottom face is a front face: no cap, its edges are taken.
    const below = { orientation: standardOrientation('bottom'), target: [0, 0, 0] as Vec3, height: 100 };
    const edge = pick(geometry, [], null, ALL, camera(below), screen(below, [0, 10 - 0.3, 0]), true, section);
    expect(edge?.kind).toBe('edge');
    expect(edge?.point[2]).toBeCloseTo(0, 4);
    // Cut away the whole cube: nothing of it is taken.
    const all = { normal: [0, 0, -1] as Vec3, offset: -30 };
    expect(pick(geometry, [], null, ALL, camera(TOP), screen(TOP, [2, 3, 20]), true, all)).toBeNull();
  });

  it('keeps every hit of a mesh that the accepting function takes', () => {
    const ray = screenRay(TOP, VIEWPORT, depthReach(TOP, null), screen(TOP, [2, 3, 20]));
    const first = nearestMeshHit(ray, geometry.faces);
    const beyond = nearestMeshHit(ray, geometry.faces, (t) => first === null || t > first.t);
    expect(first?.mesh.name).toBe(11);
    expect(beyond?.mesh.name).toBe(10);
  });

  it('prefers an edge near the pointer to the face under it', () => {
    // 3 pixels from the edge along y = 10 of the top face.
    const at = screen(TOP, [0, 10 - 0.3, 20]);
    const hit = pick(geometry, [], null, ALL, camera(TOP), at, true);
    expect(hit?.kind).toBe('edge');
    expect(hit?.point[1]).toBeCloseTo(10, 4);
    const farther = screen(TOP, [0, 10 - (EDGE_PICK_RADIUS + 1) * 0.1, 20]);
    expect(picked(pick(geometry, [], null, ALL, camera(TOP), farther, true))).toBe('face 11');
  });

  it('takes a point of a sketch and the origin only if asked for, before a vertex', () => {
    const sketch = { ...squareSketch(100, 101, [], 5, 20), points: [{ point: 106, position: [10, 10, 20] as Vec3 }] };
    const withPoint = geometryOf({ bodies: [body], faces, sketches: [sketch] });
    const points: ReadonlySet<PickKind> = new Set([...ALL, 'sketchPoint', 'origin']);
    const at = screen(TOP, [10, 10, 20]);
    expect(picked(pick(withPoint, [], null, points, camera(TOP), at, true))).toBe('sketchPoint 106');
    expect(pick(withPoint, [], null, ALL, camera(TOP), at, true)?.kind).toBe('vertex');
    expect(picked(pick(geometry, [], null, points, camera(TOP), screen(TOP, [0, 0, 20]), true))).toBe('origin');
    expect(picked(pick(geometry, [], null, ALL, camera(TOP), screen(TOP, [0, 0, 20]), true))).toBe('face 11');
  });

  it('takes a construction point if asked for, before the vertex it lies on', () => {
    const withPoint = geometryOf({ bodies: [body], faces, points: [{ name: 107, position: [10, 10, 20] }] });
    expect(withPoint.points).toEqual([{ name: 107, point: [10, 10, 20] }]);
    const at = screen(TOP, [10, 10, 20]);
    expect(picked(pick(withPoint, [], null, new Set([...ALL, 'point']), camera(TOP), at, true))).toBe('point 107');
    expect(pick(withPoint, [], null, ALL, camera(TOP), at, true)?.kind).toBe('vertex');
  });

  it('takes a construction curve if asked for, over the face in front of it and before the edge it lies on', () => {
    // A curve along the edge y = 10 of the top face, and on down the side, hidden by nothing as it is drawn on top.
    const polyline = Float32Array.from([-10, 10, 20, 10, 10, 20, 10, 10, 0]);
    const withCurve = geometryOf({
      bodies: [body],
      faces,
      curves: [{ name: 108, polyline, middle: [10, 10, 20], points: [] }],
    });
    const curves: ReadonlySet<PickKind> = new Set([...ALL, 'curve']);
    const onEdge = screen(TOP, [0, 10 - 0.3, 20]);
    const hit = pick(withCurve, [], null, curves, camera(TOP), onEdge, true);
    expect(picked(hit)).toBe('curve 108');
    expect(hit?.point[1]).toBeCloseTo(10, 4);
    expect(pick(withCurve, [], null, ALL, camera(TOP), onEdge, true)?.kind).toBe('edge');
    // Cut away by a section, it is not taken.
    const section = { normal: [0, 0, 1] as Vec3, offset: 10 };
    expect(pick(withCurve, [], null, curves, camera(TOP), screen(TOP, [0, 10, 20]), true, section)?.kind).not.toBe(
      'curve',
    );
  });

  it('takes the piece of an edge under the pointer where pieces of edges are asked for, an edge without pieces whole, else the edge', () => {
    // The edge 26 along y = 10 of the top face is cut at x = 0 into the pieces 120 and 121.
    const halves = [
      straightEdgePiece(120, 26, [-10, 10, 20], [0, 10, 20]),
      straightEdgePiece(121, 26, [0, 10, 20], [10, 10, 20]),
    ];
    const cut = geometryOf({ bodies: [body], faces, edgePieces: halves });
    const pieces: ReadonlySet<PickKind> = new Set(['face', 'edgePiece', 'edge']);
    const onPiece = screen(TOP, [5, 10 - 0.3, 20]);
    expect(picked(pick(cut, [], null, pieces, camera(TOP), onPiece, true))).toBe('edgePiece 121');
    expect(picked(pick(cut, [], null, pieces, camera(TOP), screen(TOP, [-5, 10 - 0.3, 20]), true))).toBe(
      'edgePiece 120',
    );
    // The edge along y = −10 has no pieces: it is its own only piece.
    expect(pick(cut, [], null, pieces, camera(TOP), screen(TOP, [5, -10 + 0.3, 20]), true)?.kind).toBe('edge');
    // Where edges are asked for, the edge, as without pieces.
    expect(picked(pick(cut, [], null, ALL, camera(TOP), onPiece, true))).toBe('edge 26');
    // A piece is seen as its edge is: behind the front face, it is not taken.
    const iso: CameraPose = { ...TOP, orientation: standardOrientation('isometric') };
    const behind = [straightEdgePiece(122, 20, [-10, -10, 0], [-10, 0, 0])];
    const hidden = geometryOf({ bodies: [body], faces, edgePieces: behind });
    expect(pick(hidden, [], null, pieces, camera(iso), screen(iso, [-10, -5, 0]), true)?.kind).toBe('face');
  });

  it('prefers a vertex near the pointer to its edges', () => {
    const hit = pick(geometry, [], null, ALL, camera(TOP), screen(TOP, [10 - 0.2, 10 - 0.2, 20]), true);
    expect(hit?.kind).toBe('vertex');
    expect(hit?.point).toEqual([10, 10, 20]);
    const beyond = screen(TOP, [10 - (POINT_PICK_RADIUS + 2) * 0.1, 10 - 0.1, 20]);
    expect(pick(geometry, [], null, ALL, camera(TOP), beyond, true)?.kind).toBe('edge');
  });

  it('does not take edges and vertices hidden behind faces', () => {
    // From front, right and top, the bottom left edge at x = −10, z = 0 lies behind the middle of the front face.
    const iso: CameraPose = { ...TOP, orientation: standardOrientation('isometric') };
    const hiddenEdgePoint = screen(iso, [-10, 0, 0]);
    expect(picked(pick(geometry, [], null, ALL, camera(iso), hiddenEdgePoint, true))).toBe('face 12');
    expect(picked(pick(geometry, [], null, new Set(['edge', 'vertex']), camera(iso), hiddenEdgePoint, true))).toBe(
      'none',
    );
    const visibleEdgePoint = screen(iso, [10, 0, 20]);
    expect(pick(geometry, [], null, ALL, camera(iso), visibleEdgePoint, true)?.kind).toBe('edge');
  });

  it('takes no vertex and no edge that the body hides with the pointer beside the body, which meets no face', () => {
    // From above and a little from the front the bottom edge at the back lies behind the body, three pixels inside its
    // outline, where the top edge at the back is seen.
    const tilted: CameraPose = { ...TOP, orientation: [0.007, 0, 0, 0.9999755] };
    const [hidden, outline] = [screen(tilted, [0, 10, 0]), screen(tilted, [0, 10, 20])];
    expect(outline.y).toBeLessThan(hidden.y);
    const beside = { x: outline.x, y: outline.y - 1 };
    expect(picked(pick(geometry, [], null, ALL, camera(tilted), beside, true))).toBe('edge 26');
    const corner = screen(tilted, [10, 10, 20]);
    const besideCorner = { x: corner.x + 2, y: corner.y - 1 };
    expect(picked(pick(geometry, [], null, ALL, camera(tilted), besideCorner, true))).toBe('vertex 47');
    const onlyHidden = geometryOf({
      bodies: [body],
      faces: faces.map((mesh) => ({
        ...mesh,
        edges: mesh.edges.filter(({ edge }) => edge !== 26),
        vertices: mesh.vertices.filter(({ vertex }) => vertex !== 47),
      })),
    });
    const edges: ReadonlySet<PickKind> = new Set(['edge', 'vertex']);
    expect(picked(pick(onlyHidden, [], null, edges, camera(tilted), beside, true))).toBe('none');
    expect(picked(pick(onlyHidden, [], null, edges, camera(tilted), beside, false))).toBe('edge 21');
  });

  it('takes the vertex and the edge in front of those that lie behind them, wherever the pointer is beside them', () => {
    // Looking down, the corners and the edges of the bottom lie exactly behind those of the top.
    for (const [dx, dy] of [
      [0.1, 0.2],
      [-0.1, 0.2],
      [0.2, -0.2],
      [0, 0],
    ] as const) {
      for (const facesHide of [true, false]) {
        const corner = pick(geometry, [], null, ALL, camera(TOP), screen(TOP, [10 + dx, 10 + dy, 20]), facesHide);
        expect(corner).toMatchObject({ kind: 'vertex', point: [10, 10, 20] });
        const edge = pick(geometry, [], null, ALL, camera(TOP), screen(TOP, [3, 10 + dy, 20]), facesHide);
        expect(edge).toMatchObject({ kind: 'edge' });
        expect(edge?.point).toEqual(near([3, 10, 20]));
      }
    }
  });

  it('takes edges and vertices behind faces where faces hide nothing, as in a wireframe', () => {
    const iso: CameraPose = { ...TOP, orientation: standardOrientation('isometric') };
    const hiddenEdgePoint = screen(iso, [-10, 0, 0]);
    expect(pick(geometry, [], null, ALL, camera(iso), hiddenEdgePoint, false)?.kind).toBe('edge');
    // Where no edge or vertex is near, the face is still taken.
    const faceMiddle = screen(TOP, [2, 3, 20]);
    expect(picked(pick(geometry, [], null, ALL, camera(TOP), faceMiddle, false))).toBe(
      picked(pick(geometry, [], null, ALL, camera(TOP), faceMiddle, true)),
    );
  });

  it('picks only the kinds asked for', () => {
    const at = screen(TOP, [0, 10 - 0.3, 20]);
    expect(picked(pick(geometry, [], null, new Set(['face']), camera(TOP), at, true))).toBe('face 11');
    expect(pick(geometry, [], null, new Set(['vertex']), camera(TOP), at, true)).toBeNull();
    expect(pick(geometry, [], null, new Set(), camera(TOP), at, true)).toBeNull();
  });

  it('takes a region over the face it lies on, and sketch curves before edges', () => {
    const withSketch = geometryOf({
      bodies: [body],
      faces,
      sketches: [squareSketch(100, 101, [102, 103, 104, 105], 5, 20)],
    });
    expect(picked(pick(withSketch, [], null, ALL, camera(TOP), screen(TOP, [1, 1, 20]), true))).toBe('region 101');
    expect(picked(pick(withSketch, [], null, ALL, camera(TOP), screen(TOP, [5.2, 0, 20]), true))).toBe(
      'sketchCurve 103',
    );
    expect(
      picked(pick(withSketch, [], null, new Set(['face', 'edge']), camera(TOP), screen(TOP, [1, 1, 20]), true)),
    ).toBe('face 11');
  });

  it('takes the piece under the pointer where pieces are asked for, a curve without pieces whole, else the curve', () => {
    // The lower side 102 of the square is cut at its middle into the pieces 110 and 111.
    const square = squareSketch(100, 101, [102, 103, 104, 105], 5, 20);
    const halves = [
      straightPiece(110, 102, [-5, -5, 20], [0, -5, 20]),
      straightPiece(111, 102, [0, -5, 20], [5, -5, 20]),
    ];
    const cut = geometryOf({ bodies: [body], faces, sketches: [{ ...square, pieces: halves }] });
    const pieces: ReadonlySet<PickKind> = new Set(['sketchPiece', 'sketchCurve', 'edge']);
    const onPiece = screen(TOP, [2.5, -5.2, 20]);
    expect(picked(pick(cut, [], null, pieces, camera(TOP), onPiece, true))).toBe('sketchPiece 111');
    expect(picked(pick(cut, [], null, pieces, camera(TOP), screen(TOP, [-2.5, -5, 20]), true))).toBe('sketchPiece 110');
    // The right side has no pieces: it is its own only piece.
    expect(picked(pick(cut, [], null, pieces, camera(TOP), screen(TOP, [5.2, 0, 20]), true))).toBe('sketchCurve 103');
    // Where curves are asked for, the curve, as without pieces.
    expect(picked(pick(cut, [], null, ALL, camera(TOP), onPiece, true))).toBe('sketchCurve 102');
  });

  it('takes a region in front of a face and not one behind it', () => {
    const above = geometryOf({ bodies: [body], faces, sketches: [squareSketch(100, 101, [], 5, 30)] });
    expect(picked(pick(above, [], null, ALL, camera(TOP), screen(TOP, [1, 1, 30]), true))).toBe('region 101');
    const below = geometryOf({ bodies: [body], faces, sketches: [squareSketch(100, 101, [], 5, 10)] });
    expect(picked(pick(below, [], null, ALL, camera(TOP), screen(TOP, [1, 1, 10]), true))).toBe('face 11');
  });

  const planes: PlaneShape[] = BASE_PLANES.map((view) => basePlaneShape(view, 40));

  it('takes a base plane where nothing else is hit', () => {
    const empty = geometryOf({});
    expect(picked(pick(empty, planes, null, ALL, camera(TOP), screen(TOP, [30, 30, 0]), true))).toBe('basePlane Top');
    expect(pick(empty, planes, null, ALL, camera(TOP), screen(TOP, [45, 45, 0]), true)).toBeNull();
  });

  it('takes a base plane over a face only near its border, and only if in front', () => {
    const iso: CameraPose = { ...TOP, orientation: standardOrientation('isometric'), height: 200 };
    const nearBorder = screen(iso, [39.9, -39.9, 0]);
    const plate = cube([30, -45, -5], [45, -30, -1]);
    const below = geometryOf({ bodies: [plate.body], faces: plate.faces });
    // The plate lies below the Top plane: the plane's border is in front.
    expect(pick(below, planes, null, ALL, camera(iso), nearBorder, true)?.kind).toBe('basePlane');
    const inside = screen(iso, [35, -35, 0]);
    expect(pick(below, planes, null, ALL, camera(iso), inside, true)?.kind).toBe('face');
  });

  it('takes a construction plane of the view by its name, and each kind of plane only where pickable', () => {
    const frame = { origin: [0, 0, 5], x: [1, 0, 0], y: [0, 1, 0], z: [0, 0, 1] } as const;
    const display = { name: 70, frame };
    const withPlane = geometryOf({ planes: [display] });
    expect(withPlane.planes).toEqual([display]);
    const shapes = [...planes, constructionPlaneShape(display, 40)];
    const at = screen(TOP, [30, 30, 5]);
    expect(picked(pick(withPlane, shapes, null, ALL, camera(TOP), at, true))).toBe('plane 70');
    const onlyBase = new Set<PickKind>(['basePlane']);
    expect(picked(pick(withPlane, shapes, null, onlyBase, camera(TOP), at, true))).toBe('basePlane Top');
    expect(pick(withPlane, shapes, null, new Set<PickKind>(['face']), camera(TOP), at, true)).toBeNull();
  });
});

describe('pick with debug values', () => {
  const { body, faces } = cube([-10, -10, 0], [10, 10, 20]);
  const geometry = geometryOf({ bodies: [body], faces });
  const FACE_7 = { kind: 'Face', index: 7 } as const;
  const WITH_DEBUG: ReadonlySet<PickKind> = new Set([...ALL, 'debug']);
  const debug = assembleDebugGeometry([
    debugValue('a sheet inside the cube', [
      debugQuad(
        [
          [-5, -5, 10],
          [5, -5, 10],
          [5, 5, 10],
          [-5, 5, 10],
        ],
        FACE_7,
      ),
    ]),
    debugValue('a curve and a point', [
      debugPolyline([
        [-5, 8, 10],
        [5, 8, 10],
      ]),
      debugPoints([[0, -8, 10]]),
    ]),
  ]);

  it('takes debug shapes over the model, which they are drawn over', () => {
    expect(picked(pick(geometry, [], debug, WITH_DEBUG, camera(TOP), screen(TOP, [1, 1, 10]), true))).toBe(
      'debug 0.0 Face 7',
    );
    expect(picked(pick(geometry, [], debug, WITH_DEBUG, camera(TOP), screen(TOP, [0, 8.2, 10]), true))).toBe(
      'debug 1.0',
    );
    expect(picked(pick(geometry, [], debug, WITH_DEBUG, camera(TOP), screen(TOP, [0.3, -8, 10]), true))).toBe(
      'debug 1.1',
    );
  });

  it('takes the first of two debug points at the same place', () => {
    const twins = assembleDebugGeometry([debugValue('twins', [debugPoints([[0, 3, 10]]), debugPoints([[0, 3, 10]])])]);
    expect(picked(pick(geometry, [], twins, WITH_DEBUG, camera(TOP), screen(TOP, [0.1, 3, 10]), true))).toBe(
      'debug 0.0',
    );
  });

  it('gives the point hit on a debug mesh', () => {
    const hit = pick(geometry, [], debug, WITH_DEBUG, camera(TOP), screen(TOP, [1, 2, 10]), true);
    expect(hit?.point).toEqual(near([1, 2, 10], 9));
  });

  it('takes the model where no debug shape is, and debug shapes only when asked for', () => {
    expect(picked(pick(geometry, [], debug, WITH_DEBUG, camera(TOP), screen(TOP, [8, 0, 20]), true))).toBe('face 11');
    const modelOnly: ReadonlySet<PickKind> = new Set(['face']);
    expect(picked(pick(geometry, [], debug, modelOnly, camera(TOP), screen(TOP, [1, 1, 10]), true))).toBe('face 11');
  });
});

describe('nearestMeshHit', () => {
  it('skips meshes whose boxes the ray misses and finds the nearest triangle, telling front from back', () => {
    const { body, faces } = cube([0, 0, 0], [1, 1, 1]);
    const geometry = geometryOf({ bodies: [body], faces });
    const ray = screenRay(TOP, VIEWPORT, 100, screen(TOP, [0.5, 0.5, 0]));
    expect(nearestMeshHit(ray, geometry.faces)?.mesh.name).toBe(11);
    expect(nearestMeshHit(ray, geometry.faces)?.back).toBe(false);
    expect(nearestMeshHit(ray, geometry.faces)?.triangle).toBeGreaterThanOrEqual(0);
    const bottom = nearestMeshHit(ray, geometry.faces, (t) => t > (nearestMeshHit(ray, geometry.faces)?.t ?? 0));
    expect(bottom?.mesh.name).toBe(10);
    expect(bottom?.back).toBe(true);
    const miss = screenRay(TOP, VIEWPORT, 100, screen(TOP, [5, 5, 0]));
    expect(nearestMeshHit(miss, geometry.faces)).toBeNull();
  });

  it('finds the same with trees as without, across meshes, and the first of two that lie on each other', () => {
    const boxes = [cube([0, 0, 0], [4, 4, 4]), cube([1, 1, 2], [3, 3, 6]), cube([1, 1, 2], [3, 3, 6])];
    const withTrees = boxes.flatMap((box) => geometryOf({ bodies: [box.body], faces: box.faces }).faces);
    const without = withTrees.map((face) => ({ ...face, tree: null }));
    const tilted: CameraPose = { orientation: standardOrientation('isometric'), target: [2, 2, 2], height: 100 };
    for (const pose of [TOP, tilted]) {
      for (let x = -1; x <= 5; x += 0.5) {
        for (let y = -1; y <= 5; y += 0.5) {
          const ray = screenRay(pose, VIEWPORT, 100, screen(pose, [x, y, 3]));
          const [fast, plain] = [nearestMeshHit(ray, withTrees), nearestMeshHit(ray, without)];
          expect([fast?.t, fast?.triangle, fast?.back]).toEqual([plain?.t, plain?.triangle, plain?.back]);
          expect(withTrees.findIndex((face) => face === fast?.mesh)).toBe(
            without.findIndex((face) => face === plain?.mesh),
          );
        }
      }
    }
  });
});

describe('faceAt', () => {
  const { body, faces } = cube([-10, -10, 0], [10, 10, 20]);
  const geometry = geometryOf({ bodies: [body], faces });

  it('finds the face nearest to the camera with the point and the triangle of its mesh hit', () => {
    const hit = faceAt(geometry, camera(TOP), screen(TOP, [2, 3, 20]), null);
    expect(hit?.name).toBe(11);
    expect(hit?.point).toEqual(near([2, 3, 20]));
    // The triangle holds the point: its corners span it.
    const top = geometry.faces.find((face) => face.name === 11);
    const triangle = hit?.triangle ?? -1;
    const corners = [0, 1, 2].map((k) => {
      const corner = top?.triangles[3 * triangle + k] ?? -1;
      return [0, 1, 2].map((axis) => top?.positions[3 * corner + axis] ?? NaN);
    });
    expect(corners.every((corner) => corner[2] === 20)).toBe(true);
    const xs = corners.map((corner) => corner[0] ?? NaN);
    const ys = corners.map((corner) => corner[1] ?? NaN);
    expect(Math.min(...xs) <= 2 && Math.max(...xs) >= 2 && Math.min(...ys) <= 3 && Math.max(...ys) >= 3).toBe(true);
  });

  it('is the face pick takes, whatever kinds are pickable, cut by a section as the view is, and none beside faces', () => {
    const section = { normal: [0, 0, 1] as Vec3, offset: 10 };
    const at = screen(TOP, [2, 3, 20]);
    expect(faceAt(geometry, camera(TOP), at, section)?.name).toBe(
      pick(geometry, [], null, new Set(['face']), camera(TOP), at, true, section)?.kind === 'face' ? 10 : -1,
    );
    expect(faceAt(geometry, camera(TOP), at, section)?.point[2]).toBeCloseTo(10, 6);
    expect(faceAt(geometry, camera(TOP), screen(TOP, [30, 30, 0]), null)).toBeNull();
    expect(faceAt(null, camera(TOP), at, null)).toBeNull();
  });
});

describe('nearestPlaneHit', () => {
  it('marks hits near the border and prefers them', () => {
    const planes: PlaneShape[] = BASE_PLANES.map((view) => basePlaneShape(view, 40));
    const ray = screenRay(TOP, VIEWPORT, 100, screen(TOP, [39.5, 0, 0]));
    const hit = nearestPlaneHit(ray, planes, 0.1);
    expect(hit?.shape.owner).toEqual({ kind: 'basePlane', plane: 'Top' });
    expect(hit?.nearBorder).toBe(true);
    const middle = nearestPlaneHit(screenRay(TOP, VIEWPORT, 100, screen(TOP, [20, 20, 0])), planes, 0.1);
    expect(middle?.nearBorder).toBe(false);
  });
});

describe('occlusion', () => {
  const { body, faces } = cube([-10, -10, 0], [10, 10, 20]);
  const geometry = geometryOf({ bodies: [body], faces });

  it('finds a point behind the faces in front of it, and none on the faces it lies on', () => {
    expect(occlusion(geometry, camera(TOP), null)([0, 0, 0])).toBe(true);
    expect(occlusion(geometry, camera(TOP), null)([0, 0, 10])).toBe(true);
    expect(occlusion(geometry, camera(TOP), null)([2, 3, 20])).toBe(false);
    expect(occlusion(geometry, camera(TOP), null)([20, 0, 0])).toBe(false);
  });

  it('lets faces cut away by a section hide nothing, and the cap hide what lies behind the plane', () => {
    const section = { normal: [0, 0, 1] as Vec3, offset: 10 };
    // The top face is cut away; the cap at z = 10 hides the inside of the cube below the plane, and the bottom face.
    expect(occlusion(geometry, camera(TOP), section)([0, 10, 10])).toBe(false);
    expect(occlusion(geometry, camera(TOP), section)([0, 0, 5])).toBe(true);
    expect(occlusion(geometry, camera(TOP), section)([0, 0, 0])).toBe(true);
    expect(occlusion(geometry, camera(TOP), section)([0, 0, -5])).toBe(true);
    // A sheet has no inside: its back is no cap and hides only what lies behind it.
    const sheet = geometryOf({ bodies: [{ ...body, solid: false }], faces });
    expect(occlusion(sheet, camera(TOP), section)([0, 0, 5])).toBe(false);
  });
});

describe('curveDepth', () => {
  const { body, faces } = cube([-10, -10, 0], [10, 10, 20]);
  const geometry = geometryOf({ bodies: [body], faces, sketches: [squareSketch(60, 61, [50, 51, 52, 53], 5, 5)] });
  /** The edges at y = 10 of the top and of the bottom. */
  const [TOP_EDGE, BOTTOM_EDGE] = [26, 21];
  const middle = { point: [0, 10, 40] as Vec3, direction: [0, 0, 1] as Vec3 };

  it('tells how deep an edge is seen where a line passes it, and that one behind faces is not', () => {
    const depth = (name: number, facesHide = true) =>
      curveDepth(geometry, camera(TOP), null, facesHide, name, middle) ?? Number.NaN;
    expect(depth(TOP_EDGE)).toBeCloseTo(-20);
    const iso: CameraPose = { ...TOP, orientation: standardOrientation('isometric') };
    expect(curveDepth(geometry, camera(iso), null, true, BOTTOM_EDGE, middle)).toBeNull();
    expect(curveDepth(geometry, camera(iso), null, false, BOTTOM_EDGE, middle)).not.toBeNull();
    // Looking down, the bottom edge lies behind the top one: deeper, whether it counts as seen or not.
    expect(depth(BOTTOM_EDGE, false)).toBeCloseTo(0);
  });

  it('asks about the place of the line only, and anywhere about every place', () => {
    const covering = geometryOf({ bodies: [body], faces: faces.filter(({ face }) => face !== 11) });
    const bottom = curveDepth(covering, camera(TOP), null, true, BOTTOM_EDGE, 'anywhere');
    expect(bottom).toBeCloseTo(0);
    expect(curveDepth(geometry, camera(TOP), { normal: [0, 0, 1], offset: 10 }, true, TOP_EDGE, 'anywhere')).toBeNull();
  });

  it('shows a curve of a sketch over the faces in front of it, and no object that is not there', () => {
    const curve = curveDepth(geometry, camera(TOP), null, true, 50, 'anywhere');
    expect(curve).toBeCloseTo(-5);
    expect(curveDepth(geometry, camera(TOP), null, true, 999, 'anywhere')).toBeNull();
    expect(curveDepth(null, camera(TOP), null, true, 50, 'anywhere')).toBeNull();
  });
});

describe('occlusionTolerance', () => {
  it('grows with the size of a pixel, from a least depth on', () => {
    expect(occlusionTolerance(1)).toBeGreaterThan(occlusionTolerance(0.1));
    expect(occlusionTolerance(0)).toBeGreaterThan(0);
  });
});

/** The pose that moves without turning to `origin`. */
function movedTo(origin: Vec3): Pose {
  return { origin, x: [1, 0, 0], y: [0, 1, 0], z: [0, 0, 1] };
}

/** A quarter turn about z at `origin`. */
function turnedAt(origin: Vec3): Pose {
  return { origin, x: [0, 1, 0], y: [-1, 0, 0], z: [0, 0, 1] };
}

describe('picking placements', () => {
  const { body, faces } = cube([-10, -10, 0], [10, 10, 20]);
  const definition = composedView({ bodies: [body], faces });
  const placed = (poses: readonly Pose[]) => {
    const scene = new AssemblyScene();
    const placements: Placement[] = poses.map((pose) => ({
      definition: 1,
      pose,
      bodies: [],
      emphasis: null,
      look: null,
      known: null,
    }));
    scene.set({ definitions: new Map([[1, definition]]), placements, role: 'model' });
    return scene.placed();
  };
  const PLACEMENT: ReadonlySet<PickKind> = new Set(['face', 'placement']);

  it('takes the face of the placement under the pointer, in the definition, with the point in both frames', () => {
    const units = placed([movedTo([0, 0, 0]), turnedAt([30, 0, 0])]);
    const hit = pick(null, [], null, PLACEMENT, camera(TOP), screen(TOP, [32, 3, 20]), true, null, units);
    expect(picked(hit)).toBe('placement 1 face 11');
    expect(hit?.point).toEqual(near([32, 3, 20]));
    // The quarter turn takes the shift (2, 3) from the placement's origin to (3, -2) in its definition.
    expect(hit?.kind === 'placement' ? hit.local : null).toEqual(near([3, -2, 20]));
    expect(picked(pick(null, [], null, PLACEMENT, camera(TOP), screen(TOP, [2, 3, 20]), true, null, units))).toBe(
      'placement 0 face 11',
    );
    expect(pick(null, [], null, PLACEMENT, camera(TOP), screen(TOP, [20, 30, 20]), true, null, units)).toBeNull();
  });

  it('takes the nearer of a face of the model views and a placement, and no placement unless it is pickable', () => {
    const geometry = geometryOf({ bodies: [body], faces });
    const above = placed([movedTo([0, 0, 30])]);
    const below = placed([movedTo([0, 0, -30])]);
    const pointer = screen(TOP, [2, 3, 20]);
    expect(picked(pick(geometry, [], null, PLACEMENT, camera(TOP), pointer, true, null, above))).toBe(
      'placement 0 face 11',
    );
    expect(picked(pick(geometry, [], null, PLACEMENT, camera(TOP), pointer, true, null, below))).toBe('face 11');
    expect(picked(pick(geometry, [], null, new Set(['face']), camera(TOP), pointer, true, null, above))).toBe(
      'face 11',
    );
  });

  it('takes a vertex and an edge of a placement near the pointer before its face, where they are pickable', () => {
    const units = placed([movedTo([0, 0, 0]), turnedAt([30, 0, 0])]);
    const objects: ReadonlySet<PickKind> = new Set(['placement', 'placementEdge', 'placementVertex']);
    // The edge 26 along y = 10 of the top face lies at x = 20 in the world after the quarter turn; 3 pixels from it.
    const nearEdge = screen(TOP, [20 + 0.3, 0, 20]);
    const edge = pick(null, [], null, objects, camera(TOP), nearEdge, true, null, units);
    expect(picked(edge)).toBe('placement 1 edge 26');
    expect(edge?.point).toEqual(near([20, 0, 20]));
    expect(edge?.kind === 'placement' ? edge.local : null).toEqual(near([0, 10, 20]));
    expect(picked(pick(null, [], null, PLACEMENT, camera(TOP), nearEdge, true, null, units))).toBe(
      'placement 1 face 11',
    );
    // The corner 47 at (10, 10, 20) of the definition lies at (20, 10, 20); a vertex comes before its edges.
    const nearVertex = screen(TOP, [20 + 0.5, 10 - 0.3, 20]);
    const vertex = pick(null, [], null, objects, camera(TOP), nearVertex, true, null, units);
    expect(picked(vertex)).toBe('placement 1 vertex 47');
    expect(vertex?.point).toEqual(near([20, 10, 20]));
  });

  it('takes the nearer of a corner or an edge of the model and one of a placement, where they touch the own', () => {
    const geometry = geometryOf({ bodies: [body], faces });
    const objects: ReadonlySet<PickKind> = new Set(['vertex', 'edge', 'placementEdge', 'placementVertex']);
    const at = (point: Vec3, units: readonly PlacedUnit[]) =>
      picked(pick(geometry, [], null, objects, camera(TOP), screen(TOP, point), true, null, units));
    // Moved by -4 along x, the corner 47 of the placement lies at (6, 10, 20) on the edge 26 of the model: a corner
    // comes before every edge.
    expect(at([6.1, 10, 20], placed([movedTo([-4, 0, 0])]))).toBe('placement 0 vertex 47');
    // The edge 26 of a placement 0.3 beside that of the model, 3 pixels: the pointer takes the one it is nearer to.
    const beside = placed([movedTo([0, 0.3, 0])]);
    expect(at([0, 10.25, 20], beside)).toBe('placement 0 edge 26');
    expect(at([0, 10.05, 20], beside)).toBe('edge 26');
    // Of two that lie together that of the model is taken, of two one behind the other the one in front.
    const together = placed([movedTo([0, 0, 0])]);
    expect(at([0, 10, 20], together)).toBe('edge 26');
    expect(at([10, 10, 20], together)).toBe('vertex 47');
    expect(at([0, 10, 20], placed([movedTo([0, 0, 5])]))).toBe('placement 0 edge 26');
  });

  it('takes no edge of a placement that a face of another placement hides, unless faces hide nothing', () => {
    // The upper cube covers the edge 26 of the lower one at (0, 10, 20), and none of its own edges is near.
    const units = placed([movedTo([0, 0, 0]), movedTo([0, 5, 30])]);
    const objects: ReadonlySet<PickKind> = new Set(['placement', 'placementEdge', 'placementVertex']);
    const pointer = screen(TOP, [0, 10 - 0.3, 50]);
    expect(picked(pick(null, [], null, objects, camera(TOP), pointer, true, null, units))).toBe('placement 1 face 11');
    // Without faces the edges of the top and the bottom of the lower cube lie under the pointer alike.
    expect(picked(pick(null, [], null, objects, camera(TOP), pointer, false, null, units))).toMatch(
      /^placement 0 edge (21|26)$/,
    );
  });

  it('finds the object nearest the pointer on screen over every instance, in its definition', () => {
    const units = placed([movedTo([0, 0, 0]), movedTo([25, 0, 0])]);
    const at = screen(TOP, [15 + 0.2, 0, 20]);
    const edges: NearOnScreen = (unit, local, accept) =>
      nearestPolyline(local, at, unit.edges, EDGE_PICK_RADIUS, accept);
    const hit = nearestPlacedOnScreen(camera(TOP), units, edges, () => true);
    expect(hit?.placement).toBe(1);
    expect(hit?.distance).toBeCloseTo(2, 6);
    expect(hit?.local[0]).toBeCloseTo(-10, 6);
    expect(nearestPlacedOnScreen(camera(TOP), units, edges, () => false)).toBeNull();
  });

  it('finds the nearest hit along a ray over every instance, its parameter that along the ray', () => {
    const units = placed([movedTo([0, 0, -30]), movedTo([0, 0, 0])]);
    const hit = nearestPlacedHit({ origin: [2, 3, 100], direction: [0, 0, -1] }, units);
    expect(hit?.placement).toBe(1);
    expect(hit?.hit.t).toBeCloseTo(80);
    expect(nearestPlacedHit({ origin: [50, 3, 100], direction: [0, 0, -1] }, units)).toBeNull();
  });
});
