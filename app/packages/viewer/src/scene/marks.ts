// The marks of the analyses assembled for drawing: their lines as segments and their points as segments without
// length (which the line shader draws as round dots), grouped by style, so that each style is one draw; their areas as
// corner records, grouped by colour and what faces in front do, so that each is one translucent draw.
import type { AnalysisMarks, MarkArea, MarkStyle, Rgba, Vec3 } from '../api';
import type { Bounds } from '../math/bounds';
import { BoundsBuilder } from '../math/bounds';
import { CORNER_STRIDE, expandCorners } from './face-corners';
import { SEGMENT_VERTICES, segmentCount, SLOT_VERTEX_STRIDE, writeSegments } from './view-geometry';

/** The marks of one style, as segments of slot 0 (laid out as `ViewGeometry.edgeSegments`). */
export interface MarkLayer {
  readonly style: MarkStyle;
  readonly segments: Float32Array<ArrayBuffer>;
  readonly segmentCount: number;
}

/** The areas of one colour, as corner records (see `expandCorners`). */
export interface MarkAreaLayer {
  readonly color: Rgba;
  readonly behind: 'hidden' | 'faint';
  readonly corners: Float32Array<ArrayBuffer>;
  readonly cornerCount: number;
}

/**
 * The marks, assembled. Invariant: one layer per distinct style, in the order the styles first occur; one area layer
 * per distinct colour and behaviour behind faces, in the order they first occur.
 */
export interface MarkGeometry {
  readonly layers: readonly MarkLayer[];
  readonly areas: readonly MarkAreaLayer[];
  /** The box around every mark, or none without marks. */
  readonly bounds: Bounds | null;
}

/** A key that is the same for two styles exactly when they draw alike. */
function styleKey(style: MarkStyle): string {
  return JSON.stringify([style.color, style.width, style.dash ?? null, style.behind ?? 'hidden']);
}

/** The points of a polyline, packed `x, y, z`. */
function packed(points: readonly Vec3[]): number[] {
  return points.flat();
}

/**
 * The areas grouped by colour and behaviour behind faces, each group's corner records in one array.
 *
 * # Errors
 * Throws `ViewerBug` for an area whose mesh is inconsistent.
 *
 * # Cost
 * O(t) for t triangles: three records of `CORNER_STRIDE` floats per triangle, one array per area and one per group.
 */
function assembleAreas(areas: readonly MarkArea[], bounds: BoundsBuilder): MarkAreaLayer[] {
  const groups = new Map<string, { color: Rgba; behind: 'hidden' | 'faint'; parts: Float32Array[] }>();
  areas.forEach((area, index) => {
    const behind = area.behind ?? 'hidden';
    const key = JSON.stringify([area.color, behind]);
    let entry = groups.get(key);
    if (entry === undefined) {
      entry = { color: area.color, behind, parts: [] };
      groups.set(key, entry);
    }
    entry.parts.push(expandCorners({ ...area, sideNormals: null }, `area ${index}`));
    bounds.addPoints(Array.from(area.positions));
  });
  return [...groups.values()].map(({ color, behind, parts }) => {
    const corners = new Float32Array(parts.reduce((sum, part) => sum + part.length, 0));
    let offset = 0;
    for (const part of parts) {
      corners.set(part, offset);
      offset += part.length;
    }
    return { color, behind, corners, cornerCount: corners.length / CORNER_STRIDE };
  });
}

/**
 * The marks grouped by style: per style the segments of its lines and, as segments from a point to itself, its points;
 * the areas grouped by colour. A line of fewer than two points draws nothing.
 *
 * # Errors
 * Throws `ViewerBug` for an area whose mesh is inconsistent.
 *
 * # Cost
 * O(p + t) for p points of all lines and points and t triangles of all areas: 32 bytes per segment, one array per
 * style; three records of `CORNER_STRIDE` floats per triangle.
 */
export function assembleMarks(marks: AnalysisMarks): MarkGeometry {
  const groups = new Map<string, { style: MarkStyle; polylines: number[][] }>();
  const bounds = new BoundsBuilder();
  const group = (style: MarkStyle): number[][] => {
    const key = styleKey(style);
    let entry = groups.get(key);
    if (entry === undefined) {
      entry = { style, polylines: [] };
      groups.set(key, entry);
    }
    return entry.polylines;
  };
  for (const line of marks.lines) {
    group(line.style).push(packed(line.points));
    bounds.addPoints(packed(line.points));
  }
  for (const mark of marks.points) {
    group(mark.style).push(packed([mark.point, mark.point]));
    bounds.addPoint(...mark.point);
  }
  const layers = [...groups.values()].map(({ style, polylines }): MarkLayer => {
    const count = segmentCount(polylines.map((points) => ({ points })));
    const segments = new Float32Array(count * SEGMENT_VERTICES * SLOT_VERTEX_STRIDE);
    let vertex = 0;
    for (const points of polylines) {
      vertex = writeSegments(segments, vertex, points, 0);
    }
    return { style, segments, segmentCount: count };
  });
  const areas = assembleAreas(marks.areas ?? [], bounds);
  return { layers, areas, bounds: bounds.build() };
}
