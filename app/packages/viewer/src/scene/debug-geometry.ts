// The debug values the UI shows (values of the kernel drawn by its trace, e.g. what a debugger holds), assembled for
// drawing and picking: per value its corner records and line segments for the GPU, and its meshes, polylines, points,
// frames and arrows for picking and the overlay, each with the value and shape it comes from, and the box around all
// of them.
import type { DebugObject, FrameView, Revived } from '@purrametric/protocol';

import type { DebugPlacement, ShownDebugValue, Vec3 } from '../api';
import type { Bounds } from '../math/bounds';
import { BoundsBuilder } from '../math/bounds';
import { TriangleTree } from '../math/triangle-tree';
import { pointAt } from '../math/vec3';
import { CORNER_STRIDE, expandCorners } from './face-corners';
import type { MeshShape, PointShape, PolylineShape } from './view-geometry';
import { SEGMENT_VERTICES, segmentCount, SLOT_VERTEX_STRIDE, writeSegments } from './view-geometry';

/** Where a debug shape comes from. */
export interface DebugSource {
  /** The index of its value in the values shown. */
  readonly value: number;
  /** The index of the shape in its value. */
  readonly shape: number;
  /** The object of the kernel's world it draws, or none for geometry without topology. */
  readonly object: Revived<DebugObject> | null;
}

/** A triangle mesh of a debug value. */
export interface DebugMesh extends MeshShape, DebugSource {
  /** A unit normal per point, `x, y, z`. */
  readonly normals: ArrayLike<number>;
  readonly tree: TriangleTree;
}

/** A polyline of a debug value. */
export type DebugPolyline = PolylineShape & DebugSource;

/** A point of a debug value: one per point of a shape of points, and the origin of a frame. */
export type DebugPoint = PointShape & DebugSource;

/** A coordinate system of a debug value. */
export interface DebugFrame extends DebugSource {
  readonly frame: Revived<FrameView>;
}

/** The numbers of a segment of a shape of segments: two points of `x, y, z`. */
const SEGMENT_FLOATS = 6;

/** An arrow of a debug value: its shaft is also one of the polylines, the overlay draws its head. */
export interface DebugArrow extends DebugSource {
  readonly start: Vec3;
  readonly tip: Vec3;
}

/**
 * What the GPU draws of one debug value, in its colour: its triangles as corner records (see `expandCorners`, slot 0),
 * its polylines as line segments (see `ViewGeometry.edgeSegments`, slot 0) and, placed on the model, its points as
 * segments without length, which the lines' shader draws as round dots hidden by the faces in front as lines are.
 * A value on the model has no triangles to draw; one placed freely has no dots (the overlay draws its points).
 */
export interface DebugLayer {
  /** The index of the value. */
  readonly value: number;
  readonly placement: DebugPlacement;
  readonly corners: Float32Array<ArrayBuffer>;
  readonly cornerCount: number;
  readonly segments: Float32Array<ArrayBuffer>;
  readonly segmentCount: number;
  readonly dots: Float32Array<ArrayBuffer>;
  readonly dotCount: number;
}

/** The debug values, assembled. */
export interface DebugGeometry {
  /** One layer per value, in the order of the values. */
  readonly layers: readonly DebugLayer[];
  readonly meshes: readonly DebugMesh[];
  readonly polylines: readonly DebugPolyline[];
  readonly points: readonly DebugPoint[];
  readonly frames: readonly DebugFrame[];
  readonly arrows: readonly DebugArrow[];
  /** The box around every shape, or none if there is none. */
  readonly bounds: Bounds | null;
}

/** The layer of a value from its meshes, polylines and points. */
function layerOf(
  value: number,
  placement: DebugPlacement,
  meshes: readonly DebugMesh[],
  polylines: readonly DebugPolyline[],
  points: readonly DebugPoint[],
): DebugLayer {
  const filled = placement === 'free' ? meshes : [];
  const records = filled.map((mesh) => expandCorners({ ...mesh, sideNormals: null }, `debug value ${value}`));
  const cornerFloats = records.reduce((sum, r) => sum + r.length, 0);
  const corners = new Float32Array(cornerFloats);
  let offset = 0;
  for (const r of records) {
    corners.set(r, offset);
    offset += r.length;
  }
  const count = segmentCount(polylines);
  const segments = new Float32Array(count * SEGMENT_VERTICES * SLOT_VERTEX_STRIDE);
  let vertex = 0;
  for (const polyline of polylines) {
    vertex = writeSegments(segments, vertex, polyline.points, 0);
  }
  const dotted = placement === 'onModel' ? points : [];
  const dots = new Float32Array(dotted.length * SEGMENT_VERTICES * SLOT_VERTEX_STRIDE);
  let dot = 0;
  for (const { point } of dotted) {
    dot = writeSegments(dots, dot, [...point, ...point], 0);
  }
  return {
    value,
    placement,
    corners,
    cornerCount: cornerFloats / CORNER_STRIDE,
    segments,
    segmentCount: count,
    dots,
    dotCount: dotted.length,
  };
}

/**
 * The geometry of debug values for drawing and picking, in the order of the values and their shapes. The values are
 * read again at every step of the debugger: a mesh with the numbers of the one at its place in `before`, the geometry
 * shown before, keeps the boxes of its tree.
 *
 * # Errors
 * Throws `ViewerBug` when a mesh is inconsistent (see `expandCorners`).
 *
 * # Cost
 * O(p + t) for p points of all shapes and t triangles: the corner records (228 bytes per triangle) and segments (32
 * bytes per segment) of each value, one pass for the boxes, and one to compare the meshes whose trees a ray has built.
 */
export function assembleDebugGeometry(
  values: readonly ShownDebugValue[],
  before: DebugGeometry | null = null,
): DebugGeometry {
  const treesBefore = new Map(before?.meshes.map((mesh) => [`${mesh.value}:${mesh.shape}`, mesh.tree]));
  const layers: DebugLayer[] = [];
  const meshes: DebugMesh[] = [];
  const polylines: DebugPolyline[] = [];
  const points: DebugPoint[] = [];
  const frames: DebugFrame[] = [];
  const arrows: DebugArrow[] = [];
  const bounds = new BoundsBuilder();
  values.forEach(({ value, placement }, v) => {
    const ownMeshes: DebugMesh[] = [];
    const ownPolylines: DebugPolyline[] = [];
    const ownPoints: DebugPoint[] = [];
    value.shapes.forEach((shape, s) => {
      const source: DebugSource = { value: v, shape: s, object: shape.object };
      const { geometry } = shape;
      switch (geometry.type) {
        case 'points':
          for (let i = 0; i < geometry.positions.length / 3; i++) {
            ownPoints.push({ ...source, point: pointAt(geometry.positions, i) });
          }
          bounds.addPoints(geometry.positions);
          break;
        case 'polyline':
          ownPolylines.push({ ...source, points: geometry.positions });
          bounds.addPoints(geometry.positions);
          break;
        case 'segments':
          // Each segment as a polyline of its two points, a view on the received numbers.
          for (let i = 0; i < geometry.positions.length; i += SEGMENT_FLOATS) {
            ownPolylines.push({ ...source, points: geometry.positions.subarray(i, i + SEGMENT_FLOATS) });
          }
          bounds.addPoints(geometry.positions);
          break;
        case 'triangles': {
          const meshBounds = new BoundsBuilder();
          meshBounds.addPoints(geometry.positions);
          const box = meshBounds.build();
          ownMeshes.push({
            ...source,
            positions: geometry.positions,
            normals: geometry.normals,
            triangles: geometry.triangles,
            bounds: box,
            tree: TriangleTree.following(treesBefore.get(`${v}:${s}`), geometry.positions, geometry.triangles),
          });
          bounds.addBounds(box);
          break;
        }
        case 'frame': {
          const { origin } = geometry.frame;
          frames.push({ ...source, frame: geometry.frame });
          ownPoints.push({ ...source, point: origin });
          bounds.addPoint(origin[0], origin[1], origin[2]);
          break;
        }
        case 'arrow': {
          const { start, tip } = geometry;
          ownPolylines.push({ ...source, points: Float32Array.from([...start, ...tip]) });
          arrows.push({ ...source, start, tip });
          bounds.addPoint(start[0], start[1], start[2]);
          bounds.addPoint(tip[0], tip[1], tip[2]);
          break;
        }
      }
    });
    layers.push(layerOf(v, placement, ownMeshes, ownPolylines, ownPoints));
    // Appended one by one: a value can have more shapes (e.g. the sides of a large mesh) than a call takes arguments.
    for (const mesh of ownMeshes) {
      meshes.push(mesh);
    }
    for (const polyline of ownPolylines) {
      polylines.push(polyline);
    }
    for (const point of ownPoints) {
      points.push(point);
    }
  });
  return { layers, meshes, polylines, points, frames, arrows, bounds: bounds.build() };
}
