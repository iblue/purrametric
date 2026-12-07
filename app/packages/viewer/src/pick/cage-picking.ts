// What of a SubD cage lies under the pointer or in a rectangle: vertices and edges by their distance on the screen,
// faces by the ray through the pointer, in this order, each only where the visible surface does not hide it. The
// surface that hides is the cage's own faces in the display `box` and the surface of the cage in the others.
import type {
  CageBoxHits,
  CageDisplay,
  CageHit,
  CagePickKind,
  ScreenPoint,
  ScreenRectangle,
  Section,
  Vec3,
} from '../api';
import { element } from '../bug';
import { ScreenProjection, pixelSize, screenRay } from '../camera/camera';
import { DepthRaster, NO_DEPTH } from '../math/depth-raster';
import type { Ray } from '../math/ray';
import { pointOnRay } from '../math/ray';
import { dot, lerp, pointAt, sub } from '../math/vec3';
import type { CageModel } from '../scene/cage-model';
import type { SubdSurface } from '../scene/subd-surface';
import { keeps } from '../scene/section';
import type { MeshShape } from '../scene/view-geometry';
import type { PickCamera, SegmentProbe } from './picking';
import {
  capDepth,
  EDGE_PICK_RADIUS,
  nearestMeshHit,
  occlusionTolerance,
  POINT_PICK_RADIUS,
  probeSegment,
} from './picking';

/** How near the pointer a vertex of a cage is taken, in CSS pixels: as the points of the model are. */
export const CAGE_VERTEX_PICK_RADIUS = POINT_PICK_RADIUS;

/** How near the pointer an edge of a cage is taken, in CSS pixels: as the edges of the model are. */
export const CAGE_EDGE_PICK_RADIUS = EDGE_PICK_RADIUS;

/** The corners of a triangle, and the components of a point. */
const TRIANGLE_CORNERS = 3;
const AXES = 3;

/** The vertices of an edge. */
const EDGE_ENDS = 2;

/**
 * How much nearer to the pointer one candidate has to be than another to win by it, in CSS pixels: closer than this two
 * distances count as equal, as the images of two points on one line of sight (a view along an axis, where a vertex lies
 * behind another) differ by rounding only. Of two such candidates the one nearer to the viewer wins.
 */
export const PICK_TIE_PIXELS = 0.01;

/** The best candidate so far of a search by distance on the screen, and the rule by which a new one replaces it. */
class Candidate {
  /** The index of the best candidate, or -1 for none. */
  index = -1;
  private distance = Infinity;
  private depth = -Infinity;

  /** Whether a candidate at a distance and a depth (larger is nearer to the viewer) is better than the best so far. */
  beats(distance: number, depth: number): boolean {
    return (
      this.index < 0 ||
      distance < this.distance - PICK_TIE_PIXELS ||
      (distance <= this.distance + PICK_TIE_PIXELS && depth > this.depth)
    );
  }

  /** Makes a candidate the best. */
  take(index: number, distance: number, depth: number): void {
    this.index = index;
    this.distance = distance;
    this.depth = depth;
  }
}

/** What picking sees of a cage: the cage, its surface and what is shown of them. */
export interface CagePickScene {
  readonly model: CageModel;
  readonly surface: SubdSurface;
  readonly display: CageDisplay;
  /** Whether the visible surface hides what lies behind it: not in a wireframe, which draws no faces. */
  readonly facesHide: boolean;
}

/**
 * The meshes that hide cage elements behind them and by which a face is found: the cage's own triangles in the display
 * `box`, the pieces of the surface in the others. Also tells whether they bound a solid, so that a section caps them.
 */
function visibleMeshes(scene: CagePickScene): readonly MeshShape[] {
  if (scene.display === 'box') {
    const { model } = scene;
    return [{ positions: model.positions, triangles: model.triangles, bounds: model.bounds }];
  }
  return scene.surface.pieces;
}

/**
 * The cage element under a screen position among the kinds asked, in this order: the nearest vertex within
 * [`CAGE_VERTEX_PICK_RADIUS`], the nearest edge within [`CAGE_EDGE_PICK_RADIUS`] (both only where the visible surface
 * does not lie in front of them, as for the edges of the model, and not cut away by `section`), then a face: the cage
 * face the ray meets first in the displays `box` and `both` (the faces are the cage's own triangles, drawn or not), in
 * `smooth` the cage face of the triangle of the surface the ray meets first. A face behind the visible surface is
 * taken in `both` too: the cage's faces are not what the surface hides there. Vertices and edges are taken where the
 * cage has them. Where the faces do not hide (`facesHide` false, a wireframe) every vertex and edge is seen and taken.
 *
 * # Preconditions
 * `section`, if any, has a unit normal.
 *
 * # Cost
 * O(v + e) for the vertices and edges, O(t) for the t triangles of the faces or of the pieces whose boxes the ray passes;
 * no allocation per element.
 */
export function pickCage(
  scene: CagePickScene,
  camera: PickCamera,
  at: ScreenPoint,
  kinds: ReadonlySet<CagePickKind>,
  section: Section | null,
): CageHit | null {
  const { model } = scene;
  const ray = screenRay(camera.pose, camera.viewport, camera.reach, at);
  const projection = new ScreenProjection(camera.pose, camera.viewport);
  const tolerance = occlusionTolerance(pixelSize(camera.pose, camera.viewport));
  const kept = (point: Vec3): boolean => keeps(section, point, tolerance);
  const solid = !model.isOpen;
  // How far along the ray the visible surface lies at the pointer, as the renderer shows it (a cap at its plane).
  const surfaceHit = scene.facesHide
    ? nearestMeshHit(ray, visibleMeshes(scene), (t) => kept(pointOnRay(ray, t)))
    : null;
  const surfaceT = surfaceHit === null ? null : capDepth(surfaceHit.t, surfaceHit.back, solid, ray, section);
  const visible = (point: Vec3): boolean =>
    kept(point) && (surfaceT === null || surfaceT >= dot(sub(point, ray.origin), ray.direction) - tolerance);

  if (kinds.has('cageVertex')) {
    const candidate = new Candidate();
    for (let v = 0; v < model.vertexCount; v++) {
      const x = element(model.positions, v * AXES);
      const y = element(model.positions, v * AXES + 1);
      const z = element(model.positions, v * AXES + 2);
      const distance = Math.hypot(projection.x(x, y, z) - at.x, projection.y(x, y, z) - at.y);
      if (distance <= CAGE_VERTEX_PICK_RADIUS) {
        const depth = projection.depth(x, y, z);
        if (candidate.beats(distance, depth) && visible([x, y, z])) {
          candidate.take(v, distance, depth);
        }
      }
    }
    if (candidate.index >= 0) {
      const id = element(model.vertexIds, candidate.index);
      return { kind: 'cageVertex', id, point: pointAt(model.positions, candidate.index) };
    }
  }
  if (kinds.has('cageEdge')) {
    const probe: SegmentProbe = { distance: 0, parameter: 0 };
    const candidate = new Candidate();
    let bestPoint: Vec3 = [0, 0, 0];
    for (let e = 0; e < model.edgeCount; e++) {
      const from = element(model.edgeVertices, e * EDGE_ENDS);
      const to = element(model.edgeVertices, e * EDGE_ENDS + 1);
      probeSegment(projection, at, model.positions, from, to, probe);
      if (probe.distance > CAGE_EDGE_PICK_RADIUS) {
        continue;
      }
      const point = lerp(pointAt(model.positions, from), pointAt(model.positions, to), probe.parameter);
      const depth = projection.depth(...point);
      if (candidate.beats(probe.distance, depth) && visible(point)) {
        candidate.take(e, probe.distance, depth);
        bestPoint = point;
      }
    }
    if (candidate.index >= 0) {
      return { kind: 'cageEdge', id: element(model.edgeIds, candidate.index), point: bestPoint };
    }
  }
  if (kinds.has('cageFace')) {
    return pickFace(scene, ray, section, tolerance);
  }
  return null;
}

/** The face under the ray: see [`pickCage`]. */
function pickFace(scene: CagePickScene, ray: Ray, section: Section | null, tolerance: number): CageHit | null {
  const { model } = scene;
  const accept = (t: number): boolean => keeps(section, pointOnRay(ray, t), tolerance);
  if (scene.display === 'smooth') {
    const hit = nearestMeshHit(ray, scene.surface.pieces, accept);
    if (hit === null) {
      return null;
    }
    const face = hit.mesh.cageFaces[hit.triangle];
    // A surface that lags behind its cage (a cage face that is gone) shows no face.
    if (face === undefined || face >= model.faceCount) {
      return null;
    }
    const t = capDepth(hit.t, hit.back, !model.isOpen, ray, section);
    return { kind: 'cageFace', id: element(model.faceIds, face), point: pointOnRay(ray, t) };
  }
  const mesh: MeshShape = { positions: model.positions, triangles: model.triangles, bounds: model.bounds };
  const hit = nearestMeshHit(ray, [mesh], accept);
  if (hit === null) {
    return null;
  }
  const face = element(model.triangleFaces, hit.triangle);
  const t = capDepth(hit.t, hit.back, !model.isOpen, ray, section);
  return { kind: 'cageFace', id: element(model.faceIds, face), point: pointOnRay(ray, t) };
}

/**
 * Draws the visible meshes into a depth raster over a rectangle: every triangle with a corner in the section's kept
 * half space, projected by `projection`. Pieces whose boxes lie outside the rectangle are skipped.
 */
function rasterOfVisibleMeshes(
  scene: CagePickScene,
  projection: ScreenProjection,
  rectangle: ScreenRectangle,
  section: Section | null,
  tolerance: number,
): DepthRaster {
  const raster = new DepthRaster(rectangle);
  for (const mesh of visibleMeshes(scene)) {
    const { positions, triangles, bounds } = mesh;
    if (bounds === null || !boxTouches(projection, bounds, rectangle)) {
      continue;
    }
    for (let i = 0; i + 2 < triangles.length; i += TRIANGLE_CORNERS) {
      const a = element(triangles, i) * AXES;
      const b = element(triangles, i + 1) * AXES;
      const c = element(triangles, i + 2) * AXES;
      if (section !== null && allCut(positions, a, b, c, section, tolerance)) {
        continue;
      }
      raster.addTriangle(
        projection.x(element(positions, a), element(positions, a + 1), element(positions, a + 2)),
        projection.y(element(positions, a), element(positions, a + 1), element(positions, a + 2)),
        projection.depth(element(positions, a), element(positions, a + 1), element(positions, a + 2)),
        projection.x(element(positions, b), element(positions, b + 1), element(positions, b + 2)),
        projection.y(element(positions, b), element(positions, b + 1), element(positions, b + 2)),
        projection.depth(element(positions, b), element(positions, b + 1), element(positions, b + 2)),
        projection.x(element(positions, c), element(positions, c + 1), element(positions, c + 2)),
        projection.y(element(positions, c), element(positions, c + 1), element(positions, c + 2)),
        projection.depth(element(positions, c), element(positions, c + 1), element(positions, c + 2)),
      );
    }
  }
  return raster;
}

/** Whether all three points of `positions` (at the offsets `a`, `b`, `c`) lie beyond the section, within `tolerance`. */
function allCut(
  positions: ArrayLike<number>,
  a: number,
  b: number,
  c: number,
  section: Section,
  tolerance: number,
): boolean {
  const [nx, ny, nz] = section.normal;
  for (const offset of [a, b, c]) {
    const along =
      nx * element(positions, offset) + ny * element(positions, offset + 1) + nz * element(positions, offset + 2);
    if (along <= section.offset + tolerance) {
      return false;
    }
  }
  return true;
}

/** Whether the screen image of a box overlaps a rectangle (the box of its eight corners' images does). */
function boxTouches(
  projection: ScreenProjection,
  bounds: { readonly min: Vec3; readonly max: Vec3 },
  rectangle: ScreenRectangle,
): boolean {
  let left = Infinity;
  let top = Infinity;
  let right = -Infinity;
  let bottom = -Infinity;
  for (const x of [bounds.min[0], bounds.max[0]]) {
    for (const y of [bounds.min[1], bounds.max[1]]) {
      for (const z of [bounds.min[2], bounds.max[2]]) {
        const sx = projection.x(x, y, z);
        const sy = projection.y(x, y, z);
        left = Math.min(left, sx);
        right = Math.max(right, sx);
        top = Math.min(top, sy);
        bottom = Math.max(bottom, sy);
      }
    }
  }
  return left <= rectangle.right && right >= rectangle.left && top <= rectangle.bottom && bottom >= rectangle.top;
}

/**
 * The ids of the elements of the kinds asked that lie in a rectangle of the screen: the vertices whose positions do,
 * the edges and faces all of whose vertices do (none cut away by `section`). With `visibleOnly` only those the visible
 * surface does not hide: the visible meshes are drawn into a depth raster of the rectangle, and a vertex counts by its
 * position, an edge by its middle, a face by the mean of its corners, each hidden where the raster is nearer by more
 * than the tolerance of the occlusion.
 *
 * # Preconditions
 * The rectangle's `left` ≤ `right` and `top` ≤ `bottom`; `section`, if any, has a unit normal.
 *
 * # Cost
 * O(v + e + f + c) for the vertices, edges, faces and corners; with `visibleOnly` also the triangles of the visible
 * meshes whose boxes touch the rectangle, and four bytes per pixel of the rectangle.
 */
export function pickCageBox(
  scene: CagePickScene,
  camera: PickCamera,
  rectangle: ScreenRectangle,
  kinds: ReadonlySet<CagePickKind>,
  visibleOnly: boolean,
  section: Section | null,
): CageBoxHits {
  const { model } = scene;
  const projection = new ScreenProjection(camera.pose, camera.viewport);
  const tolerance = occlusionTolerance(pixelSize(camera.pose, camera.viewport));
  const raster =
    visibleOnly && scene.facesHide ? rasterOfVisibleMeshes(scene, projection, rectangle, section, tolerance) : null;
  const inside = (v: number): boolean => {
    const x = projection.x(
      element(model.positions, v * AXES),
      element(model.positions, v * AXES + 1),
      element(model.positions, v * AXES + 2),
    );
    const y = projection.y(
      element(model.positions, v * AXES),
      element(model.positions, v * AXES + 1),
      element(model.positions, v * AXES + 2),
    );
    return x >= rectangle.left && x <= rectangle.right && y >= rectangle.top && y <= rectangle.bottom;
  };
  const kept = (point: Vec3): boolean => keeps(section, point, tolerance);
  const visible = (point: Vec3): boolean => {
    if (!kept(point)) {
      return false;
    }
    if (raster === null) {
      return true;
    }
    const nearest = raster.depthAt(projection.x(...point), projection.y(...point));
    return nearest === NO_DEPTH || projection.depth(...point) >= nearest - tolerance;
  };
  const vertices: number[] = [];
  const edges: number[] = [];
  const faces: number[] = [];
  const vertexInside = new Uint8Array(model.vertexCount);
  for (let v = 0; v < model.vertexCount; v++) {
    vertexInside[v] = inside(v) ? 1 : 0;
  }
  if (kinds.has('cageVertex')) {
    for (let v = 0; v < model.vertexCount; v++) {
      if (element(vertexInside, v) === 1 && visible(pointAt(model.positions, v))) {
        vertices.push(element(model.vertexIds, v));
      }
    }
  }
  if (kinds.has('cageEdge')) {
    for (let e = 0; e < model.edgeCount; e++) {
      const from = element(model.edgeVertices, e * EDGE_ENDS);
      const to = element(model.edgeVertices, e * EDGE_ENDS + 1);
      if (
        element(vertexInside, from) === 1 &&
        element(vertexInside, to) === 1 &&
        visible(lerp(pointAt(model.positions, from), pointAt(model.positions, to), 1 / 2))
      ) {
        edges.push(element(model.edgeIds, e));
      }
    }
  }
  if (kinds.has('cageFace')) {
    for (let f = 0; f < model.faceCount; f++) {
      const first = element(model.faceOffsets, f);
      const count = model.cornerCount(f);
      let all = true;
      let x = 0;
      let y = 0;
      let z = 0;
      for (let k = 0; k < count && all; k++) {
        const v = element(model.faceCorners, first + k);
        all = element(vertexInside, v) === 1;
        x += element(model.positions, v * AXES);
        y += element(model.positions, v * AXES + 1);
        z += element(model.positions, v * AXES + 2);
      }
      if (all && visible([x / count, y / count, z / count])) {
        faces.push(element(model.faceIds, f));
      }
    }
  }
  return { vertices, edges, faces };
}
