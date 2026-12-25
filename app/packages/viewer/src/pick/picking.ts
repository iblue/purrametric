// What lies under the pointer: points, vertices, sketch curves, construction curves and edges by their distance on
// screen, faces, regions and planes by the ray through the pointer. Thin objects come before the surfaces they lie on,
// so that a pointer near an edge takes the edge rather than the face beside it.
import type { NameId } from '@purrametric/protocol';

import type { CurvePlace, FaceHit, PickHit, PickKind, Pose, ScreenPoint, Section, Vec3 } from '../api';
import { element } from '../bug';
import type { CameraPose, Viewport } from '../camera/camera';
import { cameraBasis, pixelSize, ScreenProjection, screenRay } from '../camera/camera';
import { frameToWorld, worldToFrame } from '../math/frame';
import type { Ray } from '../math/ray';
import { BOX_MARGIN, facesAway, pointOnRay, rayHitsBox, rayPlane } from '../math/ray';
import { nearestCandidate, nearestOnScreen, SAME_PLACE_PX, segmentParameter } from '../math/screen';
import type { TriangleHit } from '../math/triangle-tree';
import { nearestOfAll } from '../math/triangle-tree';
import { addScaled, dot, length, lerp, pointAt, scale, sub } from '../math/vec3';
import type { PlaneShape } from '../scene/plane-shapes';
import { keeps } from '../scene/section';
import type { PlacedUnit } from '../scene/assembly-scene';
import type { DebugGeometry } from '../scene/debug-geometry';
import type {
  MeshShape,
  PickFace,
  PickPoint,
  PickPolyline,
  PointShape,
  PolylineShape,
  ViewGeometry,
} from '../scene/view-geometry';

/**
 * How near the pointer a point (a vertex, a point of a sketch) is taken, in CSS pixels. Points come first and are
 * taken a little wider than curves and edges, so that corners are easy to hit: about the uncertainty of a hand on a
 * mouse.
 */
export const POINT_PICK_RADIUS = 8;

/** How near the pointer a curve (of a sketch, a construction curve or an axis) is taken, in CSS pixels. */
export const CURVE_PICK_RADIUS = 6;

/** How near the pointer an edge is taken, in CSS pixels. */
export const EDGE_PICK_RADIUS = 5;

/**
 * Within this many CSS pixels of its border a plane (a base plane or a construction plane) is taken even in front of
 * a face behind it; elsewhere only where nothing else is under the pointer, so that a plane through the model does not
 * cover it.
 */
export const PLANE_BORDER_PICK = 10;

/**
 * How far behind the nearest face (in CSS pixels of depth) a vertex or edge may lie and still count as visible: the
 * edges of a face lie on it, and the mesh deviates from them within its chord tolerance.
 */
const OCCLUSION_PIXELS = 3;

/**
 * How much nearer to the viewer than another an object at the same place of the screen lies to be in front of it, in
 * millimetres: far above the rounding of the meshes and of the view, far below what a view shows apart. It is the least
 * depth tolerance of the occlusion test as well, for views zoomed in far.
 */
export const IN_FRONT_DEPTH = 1e-3;

/**
 * How far behind the nearest face a point may lie and still count as visible, in millimetres, for a view whose CSS
 * pixel is `pixel` millimetres: [`OCCLUSION_PIXELS`] of depth, at least [`IN_FRONT_DEPTH`].
 */
export function occlusionTolerance(pixel: number): number {
  return Math.max(IN_FRONT_DEPTH, pixel * OCCLUSION_PIXELS);
}

/** The camera as the picking sees it. */
export interface PickCamera {
  readonly pose: CameraPose;
  readonly viewport: Viewport;
  /** The depth reach of the scene, see `depthReach`. */
  readonly reach: number;
}

/**
 * The nearest mesh the ray hits, with the hit's parameter along the ray, the triangle it hits (its place among the
 * mesh's triangles), and whether the ray meets its back there.
 */
export interface MeshHit<M extends MeshShape> {
  readonly mesh: M;
  readonly t: number;
  readonly triangle: number;
  readonly back: boolean;
}

/** The nearest face of a placed unit a ray hits, with the placement of the instance hit. */
export interface PlacedHit {
  /** The hit in the coordinates of the unit's definition; its parameter is that along the ray in the world. */
  readonly hit: MeshHit<PickFace>;
  readonly placement: number;
  /** The ray in the coordinates of the unit's definition, with the parameters of the ray in the world. */
  readonly local: Ray;
}

/**
 * The nearest face of the placed units (see `AssemblyScene.placed`) the ray hits, of a hit `accept` takes by its
 * parameter: each instance is hit by the ray taken into its definition's coordinates, whose parameters are those of
 * the ray, as a pose is rigid. Instances whose unit's box the ray misses are passed over.
 *
 * # Cost
 * O(i) for i instances, and that of [`nearestMeshHit`] over the faces of the unit per instance whose box the ray
 * passes.
 */
export function nearestPlacedHit(
  ray: Ray,
  placed: readonly PlacedUnit[],
  accept: (t: number) => boolean = acceptEveryHit,
): PlacedHit | null {
  let best: PlacedHit | null = null;
  for (const { unit, instances } of placed) {
    const box = unit.geometry.faceBounds;
    if (box === null) {
      continue;
    }
    for (const { placement, pose } of instances) {
      const d = ray.direction;
      const local: Ray = {
        origin: worldToFrame(pose, ray.origin),
        direction: [dot(d, pose.x), dot(d, pose.y), dot(d, pose.z)],
      };
      if (!rayHitsBox(local, box, BOX_MARGIN)) {
        continue;
      }
      const hit = nearestMeshHit(local, unit.geometry.faces, accept);
      if (hit !== null && (best === null || hit.t < best.hit.t)) {
        best = { hit, placement, local };
      }
    }
  }
  return best;
}

/** Takes every hit along a ray. */
function acceptEveryHit(): boolean {
  return true;
}

/** An object of a placed unit near the pointer on screen, found on the instance of a placement at its pose. */
export interface PlacedScreenHit {
  readonly placement: number;
  readonly pose: Pose;
  readonly name: NameId;
  /** The distance on screen in CSS pixels. */
  readonly distance: number;
  /** The point of the object nearest to the pointer, in the coordinates of the unit's definition. */
  readonly local: Vec3;
}

/**
 * Finds an object of a unit's geometry near the pointer, by a projection of the points of the unit's definition, of a
 * point `accept` takes in those coordinates; of objects at the same place of the screen the one in front by `covers`.
 */
export type NearOnScreen = (
  geometry: ViewGeometry,
  projection: ScreenProjection,
  accept: (local: Vec3) => boolean,
  covers: Covers | null,
) => ScreenHit<{ readonly name: NameId }> | null;

/**
 * The object of the placed units (see `AssemblyScene.placed`) nearest to the pointer on screen among those `near` finds
 * on each instance, of a point `accept` takes in world coordinates, and of objects at the same place the one in front by
 * `covers`: each instance projects the points of its unit in its definition's coordinates through the camera taken into
 * its pose.
 *
 * # Cost
 * O(i) for i instances, and per instance that of `near` on its unit; an allocation per point `accept` or `covers` is
 * asked about.
 */
export function nearestPlacedOnScreen(
  camera: PickCamera,
  placed: readonly PlacedUnit[],
  near: NearOnScreen,
  accept: (point: Vec3) => boolean,
  covers: Covers | null = null,
): PlacedScreenHit | null {
  const found: (PlacedScreenHit & { readonly point: Vec3 })[] = [];
  for (const { unit, instances } of placed) {
    for (const { placement, pose } of instances) {
      const projection = new ScreenProjection(camera.pose, camera.viewport, pose);
      const world = (local: Vec3) => frameToWorld(pose, local);
      const hit = near(
        unit.geometry,
        projection,
        (local) => accept(world(local)),
        covers && ((front, behind) => covers(world(front), world(behind))),
      );
      if (hit !== null) {
        const { item, distance, point } = hit;
        found.push({ placement, pose, name: item.name, distance, local: point, point: world(point) });
      }
    }
  }
  return nearestCandidate(found, () => true, covers && ((front, behind) => covers(front.point, behind.point)));
}

/**
 * The hit of the nearer to the pointer of a vertex or an edge of the model (`own`) and one of a placed definition, each
 * the nearest of its side or none; of two at the same place of the screen (see `SAME_PLACE_PX`) the placed one if it
 * lies in front by `covers`, else that of the model, as where the model touches the definition.
 */
function nearerObject(
  object: 'vertex' | 'edge',
  own: ScreenHit<{ readonly name: NameId }> | null,
  placed: PlacedScreenHit | null,
  covers: Covers,
): PickHit | null {
  const ownHit: PickHit | null = own && { kind: object, name: own.item.name, point: own.point };
  if (placed === null) {
    return ownHit;
  }
  const { placement, name, local, pose } = placed;
  const point = frameToWorld(pose, local);
  const placedHit: PickHit = { kind: 'placement', placement, object, name, point, local };
  if (own === null) {
    return placedHit;
  }
  const farther = placed.distance - own.distance;
  const placedFirst = Math.abs(farther) > SAME_PLACE_PX ? farther < 0 : covers(point, own.point);
  return placedFirst ? placedHit : ownHit;
}

/**
 * The mesh among `meshes` whose triangle the ray hits first at a parameter `accept` takes, or none; of triangles hit at
 * one parameter the first of the first mesh. A mesh with a tree of its triangles is searched through it, one without
 * triangle by triangle (see `MeshShape`).
 *
 * # Cost
 * O(m) for m meshes, and for each whose box the ray passes O(log t) for its t triangles in a tree (see `TriangleTree`),
 * O(t) without one; an allocation per mesh hit, a call of `accept` per triangle hit nearer than those before it.
 */
export function nearestMeshHit<M extends MeshShape>(
  ray: Ray,
  meshes: readonly M[],
  accept: (t: number) => boolean = acceptEveryHit,
): MeshHit<M> | null {
  let mesh: M | null = null;
  let best: TriangleHit | null = null;
  for (const candidate of meshes) {
    const { bounds, tree, positions, triangles } = candidate;
    if (bounds === null || !rayHitsBox(ray, bounds, BOX_MARGIN)) {
      continue;
    }
    const limit: number = best === null ? Infinity : best.t;
    const hit: TriangleHit | null =
      tree === null ? nearestOfAll(ray, positions, triangles, limit, accept) : tree.nearest(ray, limit, accept);
    if (hit !== null) {
      mesh = candidate;
      best = hit;
    }
  }
  if (mesh === null || best === null) {
    return null;
  }
  const { positions, triangles } = mesh;
  const first = best.triangle * 3;
  const back = facesAway(
    ray,
    positions,
    element(triangles, first),
    element(triangles, first + 1),
    element(triangles, first + 2),
  );
  return { mesh, t: best.t, triangle: best.triangle, back };
}

/**
 * Where along the ray a hit face is seen: at the hit `t`, or for a cap of the section (the back of a face of a solid,
 * which the ray reaches only through the cut) at the plane of the section, where the renderer draws the caps, so that
 * they hide what lies behind the plane from picking as they hide it from view.
 *
 * # Preconditions
 * The section's normal has unit length.
 */
export function capDepth(t: number, back: boolean, solid: boolean, ray: Ray, section: Section | null): number {
  if (section === null || !back || !solid) {
    return t;
  }
  const plane = rayPlane(ray, scale(section.normal, section.offset), section.normal);
  return plane === null ? t : Math.min(plane, t);
}

/** Where along the ray a hit face is seen: see [`capDepth`]. */
export function seenAt(hit: MeshHit<PickFace>, ray: Ray, section: Section | null): number {
  return capDepth(hit.t, hit.back, hit.mesh.solid, ray, section);
}

/** An object found near the pointer on screen, with its point nearest to the pointer. */
export interface ScreenHit<T> {
  readonly item: T;
  /** The distance on screen in CSS pixels. */
  readonly distance: number;
  /** The point of the object nearest to the pointer, in the coordinates its points are given in (the world's). */
  readonly point: Vec3;
}

/** Where a screen position lies against a segment: its distance in CSS pixels and the parameter of the nearest point. */
export interface SegmentProbe {
  distance: number;
  /** In [0, 1] along the segment, from its first point to its second (orthographic: also in space). */
  parameter: number;
}

/**
 * Measures how far a screen position is from the segment between the points `from` and `to` (indices of points of the
 * packed `x, y, z` array `positions`) on the screen, and where along the segment its nearest point lies; the result is
 * written into `probe`.
 *
 * # Preconditions
 * Both indices lie within `positions`.
 *
 * # Cost
 * Constant, no allocation.
 */
export function probeSegment(
  projection: ScreenProjection,
  at: ScreenPoint,
  positions: ArrayLike<number>,
  from: number,
  to: number,
  probe: SegmentProbe,
): void {
  const ax = element(positions, from * 3);
  const ay = element(positions, from * 3 + 1);
  const az = element(positions, from * 3 + 2);
  const bx = element(positions, to * 3);
  const by = element(positions, to * 3 + 1);
  const bz = element(positions, to * 3 + 2);
  const sax = projection.x(ax, ay, az);
  const say = projection.y(ax, ay, az);
  const sbx = projection.x(bx, by, bz);
  const sby = projection.y(bx, by, bz);
  const s = segmentParameter(at.x, at.y, sax, say, sbx, sby);
  probe.parameter = s;
  probe.distance = Math.hypot(at.x - (sax + (sbx - sax) * s), at.y - (say + (sby - say) * s));
}

/** Whether a point covers another where both lie at the same place of the screen: whether it lies in front of it. */
export type Covers = (front: Vec3, behind: Vec3) => boolean;

/**
 * The polyline nearest to the pointer on screen within `radius` CSS pixels whose nearest point `accept` takes, or none;
 * of polylines at the same place the one in front by `covers`, or the first without it (see `nearestCandidate`).
 *
 * # Cost
 * O(p) for p points of all polylines, and that of `nearestCandidate` for the segments within the radius; an allocation
 * per such segment.
 */
export function nearestPolyline<P extends PolylineShape>(
  projection: ScreenProjection,
  at: ScreenPoint,
  polylines: readonly P[],
  radius: number,
  accept: (point: Vec3) => boolean,
  covers: Covers | null = null,
): ScreenHit<P> | null {
  const near: ScreenHit<P>[] = [];
  const probe: SegmentProbe = { distance: 0, parameter: 0 };
  for (const polyline of polylines) {
    const { points } = polyline;
    const count = points.length / 3;
    for (let i = 0; i + 1 < count; i++) {
      probeSegment(projection, at, points, i, i + 1, probe);
      const { distance, parameter } = probe;
      if (distance <= radius) {
        // Orthographic: the screen parameter is the parameter along the segment in space.
        near.push({ item: polyline, distance, point: lerp(pointAt(points, i), pointAt(points, i + 1), parameter) });
      }
    }
  }
  return nearestCandidate(
    near,
    ({ point }) => accept(point),
    covers && ((front, behind) => covers(front.point, behind.point)),
  );
}

/**
 * The point nearest to the pointer on screen within `radius` CSS pixels that `accept` takes, or none; of points at the
 * same place the one in front by `covers`, or the first without it.
 *
 * # Cost
 * O(n) for n points, one allocation per point (its projection).
 */
export function nearestPoint<P extends PointShape>(
  projection: ScreenProjection,
  at: ScreenPoint,
  points: readonly P[],
  radius: number,
  accept: (point: Vec3) => boolean,
  covers: Covers | null = null,
): ScreenHit<P> | null {
  const hit = nearestOnScreen(
    points,
    at,
    radius,
    (item) => projection.point(item.point),
    (item) => accept(item.point),
    covers && ((front, behind) => covers(front.point, behind.point)),
  );
  return hit && { item: hit.item, distance: hit.distance, point: hit.item.point };
}

/** A base plane or a construction plane under the pointer. */
export interface PlaneHit {
  readonly shape: PlaneShape;
  readonly t: number;
  /** Whether the pointer is within [`PLANE_BORDER_PICK`] pixels of the plane's border. */
  readonly nearBorder: boolean;
}

/**
 * The plane the ray meets first inside its square, preferring planes hit near their border, or none.
 *
 * # Cost
 * O(n) for n planes.
 */
export function nearestPlaneHit(ray: Ray, shapes: readonly PlaneShape[], pixel: number): PlaneHit | null {
  let best: PlaneHit | null = null;
  for (const shape of shapes) {
    const { frame } = shape;
    const t = rayPlane(ray, frame.origin, frame.z);
    if (t === null || t < 0) {
      continue;
    }
    const [x, y] = worldToFrame(frame, pointOnRay(ray, t));
    const inside = shape.halfSize - Math.max(Math.abs(x), Math.abs(y));
    if (inside < 0) {
      continue;
    }
    const nearBorder = inside / pixel < PLANE_BORDER_PICK;
    const better = best === null || (nearBorder && !best.nearBorder) || (nearBorder === best.nearBorder && t < best.t);
    if (better) {
      best = { shape, t, nearBorder };
    }
  }
  return best;
}

/** Takes every point: for objects drawn over the model, never hidden by faces. */
function acceptAll(): boolean {
  return true;
}

/**
 * The debug shape under a screen position, in this order: a point (a frame by its origin) or a polyline within its
 * radius, then the triangle mesh the ray meets first. Debug shapes are drawn over the model, so nothing hides them.
 *
 * # Cost
 * That of [`nearestMeshHit`] over the meshes, and O(p) for p points of polylines and points.
 */
export function pickDebug(
  debug: DebugGeometry,
  ray: Ray,
  projection: ScreenProjection,
  at: ScreenPoint,
): PickHit | null {
  const point = nearestPoint(projection, at, debug.points, POINT_PICK_RADIUS, acceptAll);
  if (point !== null) {
    const { value, shape, object } = point.item;
    return { kind: 'debug', value, shape, object, point: point.point };
  }
  const polyline = nearestPolyline(projection, at, debug.polylines, EDGE_PICK_RADIUS, acceptAll);
  if (polyline !== null) {
    const { value, shape, object } = polyline.item;
    return { kind: 'debug', value, shape, object, point: polyline.point };
  }
  const mesh = nearestMeshHit(ray, debug.meshes);
  if (mesh !== null) {
    const { value, shape, object } = mesh.mesh;
    return { kind: 'debug', value, shape, object, point: pointOnRay(ray, mesh.t) };
  }
  return null;
}

/** The origin of the world as a point to pick; it has no name of its own, as a base plane has none. */
const WORLD_ORIGIN: PickPoint = { name: 0, point: [0, 0, 0] };

/**
 * The pickable object under a screen position, in this order: a debug shape (drawn over everything), a construction
 * point, a point of a sketch, the origin of the world, a vertex of the model or of a placed definition, a piece of a
 * sketch curve (or a curve without pieces, as `sketchCurve`), a sketch curve, a construction curve, a piece of an edge
 * (or an edge without pieces, as `edge`), an edge of the model or of a placed definition (each within its radius,
 * vertices, edges and their pieces only where no face hides the place found on them if `facesHide`; of several at the
 * same place of the screen, e.g. the corners of a block seen from above, the one in front, and of those that lie
 * together in space the one of the model), then the nearest of region, face, face of a placed definition and plane
 * along the ray. A region wins over a face it lies on; a plane (a base plane, or a construction plane, each pickable as
 * its kind says) wins over a face only near its border, else only where nothing else is hit. Without `facesHide` (a
 * wireframe, which draws no faces) every vertex and edge is seen and taken. What a `section` (with a unit normal) cuts
 * away is not taken, nor does it hide anything; debug shapes, the origin and the planes are not cut.
 *
 * # Cost
 * That of [`nearestMeshHit`] over faces, regions and debug meshes, and O(p) for p points of edges, curves and debug
 * shapes, plus the vertices; where edges or vertices of placed definitions are pickable, those of every
 * instance; one more ray over the faces for a vertex or an edge near the pointer, as far as the nearest are hidden; a
 * few allocations, and one per instance for its projection.
 */
export function pick(
  geometry: ViewGeometry | null,
  planes: readonly PlaneShape[],
  debug: DebugGeometry | null,
  kinds: ReadonlySet<PickKind>,
  camera: PickCamera,
  at: ScreenPoint,
  facesHide: boolean,
  section: Section | null = null,
  placed: readonly PlacedUnit[] = [],
): PickHit | null {
  const ray = screenRay(camera.pose, camera.viewport, camera.reach, at);
  const pixel = pixelSize(camera.pose, camera.viewport);
  const projection = new ScreenProjection(camera.pose, camera.viewport);
  if (debug !== null && kinds.has('debug')) {
    const hit = pickDebug(debug, ray, projection, at);
    if (hit !== null) {
      return hit;
    }
  }
  const tolerance = occlusionTolerance(pixel);
  // A point cut away by the section is not taken; one on the plane is, within the tolerance of the occlusion.
  const kept = (point: Vec3): boolean => keeps(section, point, tolerance);
  const keptAlongRay = (t: number): boolean => kept(pointOnRay(ray, t));
  const faceHit = geometry !== null && kinds.size > 0 ? nearestMeshHit(ray, geometry.faces, keptAlongRay) : null;
  const faceT = faceHit === null ? null : seenAt(faceHit, ray, section);
  const placedHit = kinds.has('placement') ? nearestPlacedHit(ray, placed, keptAlongRay) : null;
  const placedT = placedHit === null ? null : seenAt(placedHit.hit, ray, section);
  // A point is seen where no face lies in front of it along its own ray, a face of the model or of a placed definition:
  // beside the outline of a body the ray of the pointer meets no face that hides what lies near it behind the body.
  const hidden = facesHide ? occlusion(geometry, camera, section) : null;
  const hiddenByPlaced = facesHide ? occlusion(null, camera, section, placed) : null;
  const visible = (point: Vec3): boolean => kept(point) && hidden?.(point) !== true;
  const placedVisible = (point: Vec3): boolean => visible(point) && hiddenByPlaced?.(point) !== true;
  const inFront: Covers = (front, behind) => dot(sub(behind, front), ray.direction) > IN_FRONT_DEPTH;

  if (geometry !== null && kinds.has('point')) {
    // Construction points are drawn over the model, as the points of sketches are.
    const hit = nearestPoint(projection, at, geometry.points, POINT_PICK_RADIUS, kept, inFront);
    if (hit !== null) {
      return { kind: 'point', name: hit.item.name, point: hit.point };
    }
  }
  if (geometry !== null && kinds.has('curvePoint')) {
    // The points of construction curves are drawn over the model where a field takes them, as the curves are.
    const hit = nearestPoint(projection, at, geometry.curvePoints, POINT_PICK_RADIUS, kept, inFront);
    if (hit !== null) {
      return { kind: 'curvePoint', name: hit.item.name, point: hit.point };
    }
  }
  if (geometry !== null && kinds.has('sketchPoint')) {
    // Points of sketches are drawn over the model, as their curves are.
    const hit = nearestPoint(projection, at, geometry.sketchPoints, POINT_PICK_RADIUS, kept, inFront);
    if (hit !== null) {
      return { kind: 'sketchPoint', name: hit.item.name, point: hit.point };
    }
  }
  if (kinds.has('origin')) {
    const origin = nearestPoint(projection, at, [WORLD_ORIGIN], POINT_PICK_RADIUS, acceptAll);
    if (origin !== null) {
      return { kind: 'origin', point: origin.point };
    }
  }

  const vertex =
    geometry !== null && kinds.has('vertex')
      ? nearestPoint(projection, at, geometry.vertices, POINT_PICK_RADIUS, visible, inFront)
      : null;
  const nearVertex: NearOnScreen = (unit, local, accept, covers) =>
    nearestPoint(local, at, unit.vertices, POINT_PICK_RADIUS, accept, covers);
  const placedVertex = kinds.has('placementVertex')
    ? nearestPlacedOnScreen(camera, placed, nearVertex, placedVisible, inFront)
    : null;
  const vertexHit = nearerObject('vertex', vertex, placedVertex, inFront);
  if (vertexHit !== null) {
    return vertexHit;
  }
  if (geometry !== null) {
    if (kinds.has('sketchPiece')) {
      // Where pieces are taken, the piece under the pointer, or the curve without pieces, which is its own only piece;
      // drawn over the model as the curves are.
      const hit = nearestPolyline(projection, at, geometry.pieces, CURVE_PICK_RADIUS, kept, inFront);
      if (hit !== null) {
        return { kind: hit.item.kind, name: hit.item.name, point: hit.point };
      }
    }
    if (kinds.has('sketchCurve')) {
      // Sketch curves are drawn over the model, so they are taken where faces lie in front of them as well.
      const hit = nearestPolyline(projection, at, geometry.curves, CURVE_PICK_RADIUS, kept, inFront);
      if (hit !== null) {
        return { kind: 'sketchCurve', name: hit.item.name, point: hit.point };
      }
    }
    if (kinds.has('curve')) {
      // Construction curves are drawn with the sketch curves, over the model.
      const hit = nearestPolyline(projection, at, geometry.constructionCurves, CURVE_PICK_RADIUS, kept, inFront);
      if (hit !== null) {
        return { kind: 'curve', name: hit.item.name, point: hit.point };
      }
    }
    if (kinds.has('edgePiece')) {
      // Where pieces of edges are taken, the piece under the pointer, or the edge without pieces, which is its own
      // only piece; seen as the edges are.
      const hit = nearestPolyline(projection, at, geometry.edgePieces, EDGE_PICK_RADIUS, visible, inFront);
      if (hit !== null) {
        return { kind: hit.item.kind, name: hit.item.name, point: hit.point };
      }
    }
  }
  const edge =
    geometry !== null && kinds.has('edge')
      ? nearestPolyline(projection, at, geometry.edges, EDGE_PICK_RADIUS, visible, inFront)
      : null;
  const nearEdge: NearOnScreen = (unit, local, accept, covers) =>
    nearestPolyline(local, at, unit.edges, EDGE_PICK_RADIUS, accept, covers);
  const placedEdge = kinds.has('placementEdge')
    ? nearestPlacedOnScreen(camera, placed, nearEdge, placedVisible, inFront)
    : null;
  const edgeHit = nearerObject('edge', edge, placedEdge, inFront);
  if (edgeHit !== null) {
    return edgeHit;
  }

  const face = kinds.has('face') ? faceHit : null;
  const region = geometry !== null && kinds.has('region') ? nearestMeshHit(ray, geometry.regions, keptAlongRay) : null;
  const pickablePlanes = planes.filter((shape) => kinds.has(shape.owner.kind));
  const plane = pickablePlanes.length > 0 ? nearestPlaneHit(ray, pickablePlanes, pixel) : null;
  let surface: { readonly hit: PickHit; readonly t: number } | null = null;
  if (face !== null && faceT !== null) {
    surface = { hit: { kind: 'face', name: face.mesh.name, point: pointOnRay(ray, faceT) }, t: faceT };
  }
  if (placedHit !== null && placedT !== null && (surface === null || placedT < surface.t)) {
    const { placement, hit, local } = placedHit;
    const point = pointOnRay(ray, placedT);
    const hitHere: PickHit = {
      kind: 'placement',
      placement,
      object: 'face',
      name: hit.mesh.name,
      point,
      local: pointOnRay(local, placedT),
    };
    surface = { hit: hitHere, t: placedT };
  }
  if (region !== null && (surface === null || region.t <= surface.t + tolerance)) {
    surface = { hit: { kind: 'region', name: region.mesh.name, point: pointOnRay(ray, region.t) }, t: region.t };
  }
  if (plane !== null && (surface === null || (plane.nearBorder && plane.t <= surface.t + tolerance))) {
    const { owner } = plane.shape;
    const point = pointOnRay(ray, plane.t);
    return owner.kind === 'basePlane'
      ? { kind: 'basePlane', plane: owner.plane, point }
      : { kind: 'plane', name: owner.name, point };
  }
  return surface?.hit ?? null;
}

/**
 * The face of `geometry` nearest to the camera under a screen position, as `pick` takes faces (what `section`, with a
 * unit normal, cuts away is not taken, and a cap is seen at its plane), whatever kinds are pickable: with the point hit
 * and the triangle of its mesh the ray meets. None where no face lies under the position.
 *
 * # Cost
 * That of [`nearestMeshHit`] over the faces.
 */
export function faceAt(
  geometry: ViewGeometry | null,
  camera: PickCamera,
  at: ScreenPoint,
  section: Section | null,
): FaceHit | null {
  if (geometry === null) {
    return null;
  }
  const ray = screenRay(camera.pose, camera.viewport, camera.reach, at);
  const tolerance = occlusionTolerance(pixelSize(camera.pose, camera.viewport));
  const hit = nearestMeshHit(ray, geometry.faces, (t) => keeps(section, pointOnRay(ray, t), tolerance));
  return hit === null
    ? null
    : { name: hit.mesh.name, point: pointOnRay(ray, seenAt(hit, ray, section)), triangle: hit.triangle };
}

/**
 * Tells of points whether faces of `geometry` (none without one) or of the placed units `placed` lie in front of them as
 * the camera sees them, by more than the tolerance of the occlusion (see [`occlusionTolerance`]); faces cut away by
 * `section` (with a unit normal) hide nothing. The answers hold for this geometry, camera and section only.
 *
 * # Cost
 * Constant to set up; per point that of [`nearestMeshHit`] over the faces and of [`nearestPlacedHit`] over the units, and
 * a few allocations.
 */
export function occlusion(
  geometry: ViewGeometry | null,
  camera: PickCamera,
  section: Section | null,
  placed: readonly PlacedUnit[] = [],
): (point: Vec3) => boolean {
  const projection = new ScreenProjection(camera.pose, camera.viewport);
  const tolerance = occlusionTolerance(pixelSize(camera.pose, camera.viewport));
  return (point) => {
    const ray = screenRay(camera.pose, camera.viewport, camera.reach, projection.point(point));
    const depth = dot(sub(point, ray.origin), ray.direction) - tolerance;
    const kept = (t: number) => keeps(section, pointOnRay(ray, t), tolerance);
    const inFront = (hit: MeshHit<PickFace> | null) => hit !== null && seenAt(hit, ray, section) < depth;
    return (
      inFront(geometry && nearestMeshHit(ray, geometry.faces, kept)) ||
      inFront(nearestPlacedHit(ray, placed, kept)?.hit ?? null)
    );
  };
}

/** The points of polylines nearest to a line (see `CurvePlace`), with their distances from it in pixels of `pixel` mm. */
function placesOnLine(
  polylines: readonly PolylineShape[],
  { point, direction }: Exclude<CurvePlace, 'anywhere'>,
  pixel: number,
): readonly { readonly distance: number; readonly point: Vec3 }[] {
  // A vector as seen along the line.
  const across = (v: Vec3): Vec3 => addScaled(v, direction, -dot(v, direction));
  const places: { readonly distance: number; readonly point: Vec3 }[] = [];
  for (const { points } of polylines) {
    for (let i = 0; i + 1 < points.length / 3; i++) {
      const [from, to] = [pointAt(points, i), pointAt(points, i + 1)];
      const run = across(sub(to, from));
      const squared = dot(run, run);
      const s = squared === 0 ? 0 : Math.min(1, Math.max(0, dot(across(sub(point, from)), run) / squared));
      const at = lerp(from, to, s);
      places.push({ distance: length(across(sub(at, point))) / pixel, point: at });
    }
  }
  const nearest = places.reduce((least, { distance }) => Math.min(least, distance), Infinity);
  return places.filter(({ distance }) => distance <= nearest + SAME_PLACE_PX);
}

/** What the view shows of the assembly where [`curveDepth`] looks for a curve. */
export interface PlacedCurve {
  /** The edge that a placement knows by the name of the curve, in world coordinates; empty where none does. */
  readonly edge: readonly PickPolyline[];
  readonly units: readonly PlacedUnit[];
}

/**
 * How deep along the line of sight the view shows the edge, the curve of a sketch or the construction curve `name` at
 * `place`, in millimetres, smaller nearer to the viewer; none where it does not show it there: an object that is not in
 * `geometry`, e.g. of a hidden body, and no edge of the assembly (`placed`), an edge that faces hide there if
 * `facesHide`, what a `section` (with a unit normal) cuts away. It is what [`pick`] takes there, whatever kinds are
 * pickable; where the curve passes the place several times, the one in front.
 *
 * # Cost
 * O(p) for the polylines of the geometry and their p points, and for the places found on an edge the cost of the
 * occlusion, until one is seen; anywhere, for every point of the edge.
 */
export function curveDepth(
  geometry: ViewGeometry | null,
  camera: PickCamera,
  section: Section | null,
  facesHide: boolean,
  name: NameId,
  place: CurvePlace,
  placed: PlacedCurve | null = null,
): number | null {
  const named = (shapes: readonly PickPolyline[] = []) => shapes.filter((shape) => shape.name === name);
  const edges = named(geometry?.edges);
  const around = placed?.edge ?? [];
  const shapes =
    edges.length > 0
      ? edges
      : around.length > 0
        ? around
        : [...named(geometry?.curves), ...named(geometry?.constructionCurves)];
  const pixel = pixelSize(camera.pose, camera.viewport);
  const places =
    place === 'anywhere'
      ? shapes.flatMap(({ points }) =>
          Array.from({ length: points.length / 3 }, (_, i) => ({ distance: 0, point: pointAt(points, i) })),
        )
      : placesOnLine(shapes, place, pixel);
  const forward = scale(cameraBasis(camera.pose).back, -1);
  const tolerance = occlusionTolerance(pixel);
  // Curves are drawn over the model, edges behind the faces in front of them; the faces of the assembly hide its own.
  const hiding = edges.length > 0 ? [] : around.length > 0 ? (placed?.units ?? []) : null;
  const hidden = facesHide && hiding !== null ? occlusion(geometry, camera, section, hiding) : null;
  const front = nearestCandidate(
    places,
    ({ point }) => keeps(section, point, tolerance) && hidden?.(point) !== true,
    (a, b) => dot(sub(b.point, a.point), forward) > IN_FRONT_DEPTH,
  );
  return front && dot(front.point, forward);
}
