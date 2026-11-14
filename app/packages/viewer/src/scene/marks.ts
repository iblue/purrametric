// The marks of the analyses assembled for drawing: their lines as segments and their points as segments without
// length (which the line shader draws as round dots), grouped by style, so that each style is one draw.
import type { AnalysisMarks, MarkStyle, Vec3 } from '../api';
import type { Bounds } from '../math/bounds';
import { BoundsBuilder } from '../math/bounds';
import { SEGMENT_VERTICES, segmentCount, SLOT_VERTEX_STRIDE, writeSegments } from './view-geometry';

/** The marks of one style, as segments of slot 0 (laid out as `ViewGeometry.edgeSegments`). */
export interface MarkLayer {
  readonly style: MarkStyle;
  readonly segments: Float32Array<ArrayBuffer>;
  readonly segmentCount: number;
}

/** The marks, assembled. Invariant: one layer per distinct style, in the order the styles first occur. */
export interface MarkGeometry {
  readonly layers: readonly MarkLayer[];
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
 * The marks grouped by style: per style the segments of its lines and, as segments from a point to itself, its points.
 * A line of fewer than two points draws nothing.
 *
 * # Cost
 * O(p) for p points of all marks: 32 bytes per segment, one array per style.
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
  return { layers, bounds: bounds.build() };
}
