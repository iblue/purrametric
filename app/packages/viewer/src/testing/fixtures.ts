// Model views for the tests, built as the kernel sends them: planar quadrilateral faces with their edges and vertices,
// bodies, sketches with regions and curves, base planes, and debug values.
import {
  type BasePlane,
  type BasePlaneView,
  type BodyView,
  type ComposedView,
  type CurveDisplay,
  type EdgePieceView,
  composeView,
  type DebugObject,
  type DebugShape,
  type DebugValue,
  EMPTY_VIEW,
  EMPTY_VIEWS,
  type FaceMesh,
  type FrameView,
  type ModelView,
  type ModelViews,
  type NameId,
  type PlaneDisplay,
  type PointDisplay,
  type Revived,
  type SketchDisplay,
  type SketchPieceView,
  type ThreadView,
  type ViewKind,
} from '@purrametric/protocol';

import type { DebugPlacement, ShownDebugValue, Vec3 } from '../api';
import { cross, lerp, normalize, sub } from '../math/vec3';

/** The names of a quadrilateral face's edges and vertices, in the order of its corners. */
export interface QuadNames {
  readonly face: NameId;
  readonly body: NameId;
  /** The edges from corner i to corner i + 1. */
  readonly edges: readonly [NameId, NameId, NameId, NameId];
  readonly vertices: readonly [NameId, NameId, NameId, NameId];
}

/**
 * A planar face with the corners `a`, `b`, `c`, `d` (counterclockwise seen from outside): two triangles, the normal of
 * the plane everywhere, the four sides as edges.
 */
export function quadFace(names: QuadNames, corners: readonly [Vec3, Vec3, Vec3, Vec3]): Revived<FaceMesh> {
  const [a, b, c] = corners;
  const n = normalize(cross(sub(b, a), sub(c, a)));
  const triangles = Uint32Array.from([0, 1, 2, 0, 2, 3]);
  return {
    face: names.face,
    body: names.body,
    planar: true,
    feature: null,
    positions: Float32Array.from(corners.flat()),
    normals: Float32Array.from([n, n, n, n].flat()),
    sideNormals: Float32Array.from(Array.from({ length: triangles.length }, () => n).flat()),
    triangles,
    edges: names.edges.map((edge, i) => {
      // A straight side: the same tangent at both ends, no curvature.
      const tangent = normalize(sub(corners[(i + 1) % 4] ?? a, corners[i] ?? a));
      return {
        edge,
        curve: 'line',
        indices: Uint32Array.from([i, (i + 1) % 4]),
        tangents: Float32Array.from([tangent, tangent].flat()),
        curvatures: new Float32Array(6),
        // The middle of a straight side, halfway between its corners.
        middle: lerp(corners[i] ?? a, corners[(i + 1) % 4] ?? a, 0.5),
      };
    }),
    vertices: names.vertices.map((vertex, index) => ({ vertex, index })),
  };
}

/** A body. */
export function body(name: NameId, faces: readonly NameId[], solid = true): Revived<BodyView> {
  return { name, solid, faces };
}

/** A change of a view; by default of the main view, without reset, without anything. */
export function modelView(change: {
  readonly kind?: ViewKind;
  readonly reset?: boolean;
  readonly bodies?: readonly Revived<BodyView>[];
  readonly faces?: readonly Revived<FaceMesh>[];
  readonly removedFaces?: readonly NameId[];
  readonly sketches?: readonly Revived<SketchDisplay>[];
  readonly planes?: readonly Revived<PlaneDisplay>[];
  readonly points?: readonly Revived<PointDisplay>[];
  readonly curves?: readonly Revived<CurveDisplay>[];
  readonly edgePieces?: readonly Revived<EdgePieceView>[];
  readonly threads?: readonly Revived<ThreadView>[];
}): Revived<ModelView> {
  return {
    kind: change.kind ?? 'Main',
    reset: change.reset ?? false,
    bodies: change.bodies ?? [],
    faces: change.faces ?? [],
    removedFaces: change.removedFaces ?? [],
    sketches: change.sketches ?? [],
    planes: change.planes ?? [],
    points: change.points ?? [],
    curves: change.curves ?? [],
    edgePieces: change.edgePieces ?? [],
    threads: change.threads ?? [],
    looks: [],
    faceLooks: [],
    bounds: null,
  };
}

/** A view composed of one change; see `modelView`. */
export function composedView(change: Parameters<typeof modelView>[0]): ComposedView {
  return composeView(EMPTY_VIEW, modelView(change));
}

/** The views of all kinds: those given, the others empty. */
export function modelViews(views: Partial<Record<ViewKind, ComposedView>>): ModelViews {
  return { ...EMPTY_VIEWS, ...views };
}

/** The frame of the world: origin and axes. */
export const WORLD_FRAME: FrameView = { origin: [0, 0, 0], x: [1, 0, 0], y: [0, 1, 0], z: [0, 0, 1] };

/** A sketch in the plane z = `z` with one square region and its four sides as curves. */
export function squareSketch(
  feature: NameId,
  region: NameId,
  curves: readonly NameId[],
  half: number,
  z: number,
): Revived<SketchDisplay> {
  const square: Vec3[] = [
    [-half, -half, z],
    [half, -half, z],
    [half, half, z],
    [-half, half, z],
  ];
  return {
    feature,
    regionGaps: [],
    pieces: [],
    frame: { ...WORLD_FRAME, origin: [0, 0, z] },
    points: [],
    curves: curves.map((entity, i) => ({
      entity,
      curve: 'line',
      polylines: [Float32Array.from([...(square[i] ?? []), ...(square[(i + 1) % 4] ?? [])])],
      middle: lerp(square[i] ?? [0, 0, z], square[(i + 1) % 4] ?? [0, 0, z], 0.5),
    })),
    regions: [
      {
        name: region,
        positions: Float32Array.from(square.flat()),
        triangles: Uint32Array.from([0, 1, 2, 0, 2, 3]),
        inSketchProfile: true,
        startsReversed: false,
        laid: null,
      },
    ],
  };
}

/** A piece `name` of the entity `entity` that runs straight from `from` to `to`, with its middle between them. */
export function straightPiece(name: NameId, entity: NameId, from: Vec3, to: Vec3): Revived<SketchPieceView> {
  return { name, entity, polyline: Float32Array.from([...from, ...to]), middle: lerp(from, to, 0.5) };
}

/** A piece `name` of the edge `edge` that runs straight from `from` to `to`, with its middle between them. */
export function straightEdgePiece(name: NameId, edge: NameId, from: Vec3, to: Vec3): Revived<EdgePieceView> {
  return { name, edge, polyline: Float32Array.from([...from, ...to]), middle: lerp(from, to, 0.5) };
}

/** The base planes as the kernel defines them: Top (normal z), Front (normal −y), Right (normal x). */
export const BASE_PLANES: readonly BasePlaneView[] = [
  { plane: 'Top', frame: WORLD_FRAME },
  { plane: 'Front', frame: { origin: [0, 0, 0], x: [1, 0, 0], y: [0, 0, 1], z: [0, -1, 0] } },
  { plane: 'Right', frame: { origin: [0, 0, 0], x: [0, 1, 0], y: [0, 0, 1], z: [1, 0, 0] } },
];

/** The base plane view of a plane. */
export function basePlaneView(plane: BasePlane): BasePlaneView {
  const view = BASE_PLANES.find((p) => p.plane === plane);
  if (view === undefined) {
    throw new Error(`no base plane ${plane}`);
  }
  return view;
}

/** A debug value of shapes, described by `description`, with the names of objects it gives, placed as `placement`. */
export function debugValue(
  description: string,
  shapes: readonly Revived<DebugShape>[],
  names: Revived<DebugValue>['names'] = [],
  placement: DebugPlacement = 'free',
): ShownDebugValue {
  return { value: { description, shapes, names }, placement };
}

/** A debug shape of a planar quadrilateral (corners counterclockwise seen from its normal), drawing `object`. */
export function debugQuad(
  corners: readonly [Vec3, Vec3, Vec3, Vec3],
  object: Revived<DebugObject> | null = null,
): Revived<DebugShape> {
  const [a, b, c] = corners;
  const n = normalize(cross(sub(b, a), sub(c, a)));
  return {
    object,
    geometry: {
      type: 'triangles',
      positions: Float32Array.from(corners.flat()),
      normals: Float32Array.from([n, n, n, n].flat()),
      triangles: Uint32Array.from([0, 1, 2, 0, 2, 3]),
    },
  };
}

/** A debug shape of a polyline through `points`. */
export function debugPolyline(
  points: readonly Vec3[],
  object: Revived<DebugObject> | null = null,
): Revived<DebugShape> {
  return { object, geometry: { type: 'polyline', positions: Float32Array.from(points.flat()) } };
}

/** A debug shape of single points. */
export function debugPoints(points: readonly Vec3[], object: Revived<DebugObject> | null = null): Revived<DebugShape> {
  return { object, geometry: { type: 'points', positions: Float32Array.from(points.flat()) } };
}

/** A debug shape of the world's frame moved to `origin`. */
export function debugFrame(origin: Vec3): Revived<DebugShape> {
  return { object: null, geometry: { type: 'frame', frame: { ...WORLD_FRAME, origin: [...origin] } } };
}

/** A debug shape of an arrow from `start` to `tip`. */
export function debugArrow(start: Vec3, tip: Vec3): Revived<DebugShape> {
  return { object: null, geometry: { type: 'arrow', start: [...start], tip: [...tip] } };
}

/** The name of the corner `i` of the cube of [`cube`]. */
function cubeVertexName(i: number): NameId {
  return 40 + i;
}

/**
 * The six faces of the axis-aligned cube from `min` to `max` as one solid body, with shared edge and vertex names.
 * Names: body 1, faces 10…15, edges 20…31, vertices 40…47.
 */
export function cube(min: Vec3, max: Vec3): { readonly body: Revived<BodyView>; readonly faces: Revived<FaceMesh>[] } {
  const p = (i: number): Vec3 => [i & 1 ? max[0] : min[0], i & 2 ? max[1] : min[1], i & 4 ? max[2] : min[2]];
  const edgeNames = new Map<string, NameId>();
  const edgeName = (i: number, j: number): NameId => {
    const key = i < j ? `${i}-${j}` : `${j}-${i}`;
    const existing = edgeNames.get(key);
    if (existing !== undefined) {
      return existing;
    }
    const name = 20 + edgeNames.size;
    edgeNames.set(key, name);
    return name;
  };
  // Corner indices of each face, counterclockwise seen from outside.
  const quads: readonly (readonly [number, number, number, number])[] = [
    [0, 2, 3, 1], // z = min
    [4, 5, 7, 6], // z = max
    [0, 1, 5, 4], // y = min
    [2, 6, 7, 3], // y = max
    [0, 4, 6, 2], // x = min
    [1, 3, 7, 5], // x = max
  ];
  const faces = quads.map(([a, b, c, d], i) =>
    quadFace(
      {
        face: 10 + i,
        body: 1,
        edges: [edgeName(a, b), edgeName(b, c), edgeName(c, d), edgeName(d, a)],
        vertices: [cubeVertexName(a), cubeVertexName(b), cubeVertexName(c), cubeVertexName(d)],
      },
      [p(a), p(b), p(c), p(d)],
    ),
  );
  return {
    body: body(
      1,
      faces.map((f) => f.face),
    ),
    faces,
  };
}

/**
 * A cube from the origin to (10, 10, 10) (see `cube`) and a sheet of one face lying on its bottom. Names of the sheet:
 * body 5, face 50, edges 51…54, vertices 55…58.
 */
export function sheetOnCube(): { readonly bodies: Revived<BodyView>[]; readonly faces: Revived<FaceMesh>[] } {
  const { body: solid, faces } = cube([0, 0, 0], [10, 10, 10]);
  const sheet = quadFace({ face: 50, body: 5, edges: [51, 52, 53, 54], vertices: [55, 56, 57, 58] }, [
    [2, 2, 0],
    [8, 2, 0],
    [8, 8, 0],
    [2, 8, 0],
  ]);
  return { bodies: [solid, body(5, [50], false)], faces: [...faces, sheet] };
}
