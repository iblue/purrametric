import { describe, expect, it } from 'vitest';

import {
  CAGE_EDGE_BOUNDARY,
  CAGE_EDGE_CREASE,
  CAGE_EDGE_SEMI_SHARP,
  CAGE_IMAGE,
  CAGE_VERTEX_CORNER,
  CAGE_VERTEX_FROZEN,
  CAGE_VERTEX_ON_PLANE,
} from '../cage-flags';
import { CageModel } from '../scene/cage-model';
import { cubeCage, cubeEdge } from '../testing/cage-fixtures';
import {
  type CageColors,
  CAGE_DOT_RECORDS,
  CAGE_SEGMENT_FLOATS,
  FACE_CORNER_FLOATS,
  writeDotRecords,
  writeEdgeRecord,
  writeFaceCorners,
} from './cage-records';
import { STYLED_SEGMENT_COLOR, STYLED_SEGMENT_WIDTH } from './gpu-buffers';
import {
  CAGE_BOUNDARY,
  CAGE_CREASE,
  CAGE_DOT_WIDTH,
  CAGE_EDGE_WIDTH,
  CAGE_IMAGE_OPACITY,
  CAGE_INFLUENCE,
  CAGE_INFLUENCED_DOT_WIDTH,
  CAGE_INFLUENCED_EDGE_WIDTH,
  CAGE_SEMI_SHARP,
  CAGE_STRONG_EDGE_WIDTH,
  CAGE_VERTEX_MARKS,
  VIEW_COLORS,
} from './palette';

/** The colours the records are written in. */
const { light: COLORS, dark: DARK } = VIEW_COLORS;

/** The colour, alpha and width of a styled segment record. */
function styleOf(record: Float32Array, at = 0): { color: number[]; alpha: number; width: number } {
  return {
    color: [...record.subarray(at + STYLED_SEGMENT_COLOR, at + STYLED_SEGMENT_COLOR + 3)],
    alpha: record[at + STYLED_SEGMENT_COLOR + 3] ?? Number.NaN,
    width: record[at + STYLED_SEGMENT_WIDTH] ?? Number.NaN,
  };
}

const near = (values: readonly number[]) => values.map((v) => expect.closeTo(v, 5));

/**
 * The record of the edge between the vertices 0 and 1 of the cube cage, in slot 20 and in `colors`, after `change`
 * altered the cage.
 */
function edgeRecord(change: (model: CageModel, edge: number) => void, colors: CageColors = COLORS): Float32Array {
  const model = new CageModel(cubeCage());
  const edge = cubeEdge(0, 1);
  change(model, edge);
  const out = new Float32Array(CAGE_SEGMENT_FLOATS);
  writeEdgeRecord(model, edge, 20, colors, out, 0);
  return out;
}

/** The style of the edge 0–1 of the cube cage, a semi-sharp one of the given sharpness. */
function semiSharp(sharpness: number): ReturnType<typeof styleOf> {
  return styleOf(
    edgeRecord((m, e) => {
      m.edgeKinds[e] = CAGE_EDGE_SEMI_SHARP;
      m.edgeSharpness[e] = sharpness;
    }),
  );
}

describe('the record of an edge', () => {
  it('holds the segment between its vertices in its slot', () => {
    const out = edgeRecord(() => undefined);
    expect([...out.subarray(0, 3)]).toEqual([0, 0, 0]);
    expect(out[3]).toBe(20);
    expect([...out.subarray(4, 7)]).toEqual([10, 0, 0]);
  });

  it('gives every kind its own colour and width, a smooth edge the thinnest', () => {
    const smooth = styleOf(edgeRecord(() => undefined));
    expect(smooth.color).toEqual(near(COLORS.cageSmooth));
    expect(smooth.width).toBe(CAGE_EDGE_WIDTH);
    expect(smooth.alpha).toBe(1);
    const crease = styleOf(
      edgeRecord((m, e) => {
        m.edgeKinds[e] = CAGE_EDGE_CREASE;
      }),
    );
    expect(crease.color).toEqual(near(CAGE_CREASE));
    expect(crease.width).toBe(CAGE_STRONG_EDGE_WIDTH);
    const boundary = styleOf(
      edgeRecord((m, e) => {
        m.edgeKinds[e] = CAGE_EDGE_BOUNDARY;
      }),
    );
    expect(boundary.color).toEqual(near(CAGE_BOUNDARY));
    expect(boundary.width).toBe(CAGE_STRONG_EDGE_WIDTH);
    expect(CAGE_EDGE_WIDTH).toBeLessThan(CAGE_STRONG_EDGE_WIDTH);
  });

  it('tints a semi-sharp edge from the smooth colour at sharpness 0 to the semi-sharp colour at 1', () => {
    expect(semiSharp(0).color).toEqual(near(COLORS.cageSmooth));
    expect(semiSharp(1).color).toEqual(near(CAGE_SEMI_SHARP));
    expect(semiSharp(0.5).color).toEqual(
      near([0, 1, 2].map((i) => ((COLORS.cageSmooth[i] ?? 0) + (CAGE_SEMI_SHARP[i] ?? 0)) / 2)),
    );
    expect(semiSharp(0).width).toBeCloseTo(CAGE_EDGE_WIDTH, 5);
    expect(semiSharp(1).width).toBeCloseTo(CAGE_STRONG_EDGE_WIDTH, 5);
  });

  it('takes the colour of a smooth edge from the theme, and that of a crease from none', () => {
    expect(styleOf(edgeRecord(() => undefined, DARK)).color).toEqual(near(DARK.cageSmooth));
    const [dark, light] = [DARK, COLORS].map((colors) =>
      edgeRecord((m, e) => {
        m.edgeKinds[e] = CAGE_EDGE_CREASE;
      }, colors),
    );
    expect(dark).toEqual(light);
  });

  it('dims the image of a symmetry and no other edge', () => {
    const image = styleOf(
      edgeRecord((m, e) => {
        m.edgeFlags[e] = CAGE_IMAGE;
      }),
    );
    expect(image.alpha).toBeCloseTo(CAGE_IMAGE_OPACITY, 6);
    expect(image.color).toEqual(near(COLORS.cageSmooth));
  });
});

/** The dot records of vertex 3 of the cube cage with the given tags, in slot 3 and in `colors`. */
function dots(flags: number, colors: CageColors = COLORS): Float32Array {
  const model = new CageModel(cubeCage());
  model.vertexFlags[3] = flags;
  const out = new Float32Array(CAGE_DOT_RECORDS * CAGE_SEGMENT_FLOATS);
  writeDotRecords(model, 3, 3, colors, out, 0);
  return out;
}

/** The style of record `i` of a vertex's dot records. */
const record = (out: Float32Array, i: number) => styleOf(out, i * CAGE_SEGMENT_FLOATS);

describe('the records of a vertex', () => {
  it('has a ring for each tag and the plain dot last, each ring one step larger than the next', () => {
    expect(CAGE_DOT_RECORDS).toBe(CAGE_VERTEX_MARKS.length + 1);
    const widths = [...CAGE_VERTEX_MARKS.map((mark) => mark.width), CAGE_DOT_WIDTH];
    expect(widths).toEqual(widths.toSorted((a, b) => b - a));
    expect(new Set(widths).size).toBe(widths.length);
    // Rings of different tags are told apart by their colours.
    expect(new Set(CAGE_VERTEX_MARKS.map((mark) => mark.color.join())).size).toBe(CAGE_VERTEX_MARKS.length);
  });

  it('shows only the plain dot for a vertex without tags, at its position and slot', () => {
    const out = dots(0);
    for (let i = 0; i < CAGE_VERTEX_MARKS.length; i++) {
      expect(record(out, i).alpha).toBe(0);
    }
    const plain = record(out, CAGE_VERTEX_MARKS.length);
    expect(plain.alpha).toBe(1);
    expect(plain.color).toEqual(near(COLORS.cageDot));
    expect(plain.width).toBe(CAGE_DOT_WIDTH);
    const at = CAGE_VERTEX_MARKS.length * CAGE_SEGMENT_FLOATS;
    expect([...out.subarray(at, at + 3)]).toEqual([10, 10, 0]);
    expect([...out.subarray(at + 4, at + 7)]).toEqual([10, 10, 0]);
    expect(out[at + 3]).toBe(3);
  });

  it('takes the colour of the plain dot from the theme', () => {
    expect(record(dots(0, DARK), CAGE_VERTEX_MARKS.length).color).toEqual(near(DARK.cageDot));
  });

  it('shows the ring of every tag the vertex has, and no other, with all of them together', () => {
    for (const mark of CAGE_VERTEX_MARKS) {
      const out = dots(mark.flag);
      CAGE_VERTEX_MARKS.forEach((other, i) => {
        expect(record(out, i).alpha).toBe(other.flag === mark.flag ? 1 : 0);
      });
      const ring = record(out, CAGE_VERTEX_MARKS.indexOf(mark));
      expect(ring.color).toEqual(near(mark.color));
      expect(ring.width).toBe(mark.width);
    }
    const all = dots(CAGE_VERTEX_CORNER | CAGE_VERTEX_FROZEN | CAGE_VERTEX_ON_PLANE);
    for (let i = 0; i <= CAGE_VERTEX_MARKS.length; i++) {
      expect(record(all, i).alpha).toBe(1);
    }
  });

  it('dims the rings and the dot of the image of a symmetry', () => {
    const out = dots(CAGE_IMAGE | CAGE_VERTEX_CORNER);
    expect(record(out, CAGE_VERTEX_MARKS.length).alpha).toBeCloseTo(CAGE_IMAGE_OPACITY, 6);
    const corner = CAGE_VERTEX_MARKS.findIndex((mark) => mark.flag === CAGE_VERTEX_CORNER);
    expect(record(out, corner).alpha).toBeCloseTo(CAGE_IMAGE_OPACITY, 6);
  });
});

describe('the influence of the selection', () => {
  it('takes the dot of a vertex and the edges at it towards the selection, the edges by the mean of their ends', () => {
    const model = new CageModel(cubeCage());
    model.applyChanges({ influence: { indices: Uint32Array.from([3]), weights: Float32Array.from([1]) } });
    const dot = new Float32Array(CAGE_DOT_RECORDS * CAGE_SEGMENT_FLOATS);
    writeDotRecords(model, 3, 3, COLORS, dot, 0);
    const plain = record(dot, CAGE_VERTEX_MARKS.length);
    expect(plain.color).toEqual(near(CAGE_INFLUENCE));
    expect(plain.width).toBe(CAGE_INFLUENCED_DOT_WIDTH);
    const at = [...Array(model.edgeCount).keys()].find((edge) =>
      model.edgeVertices.subarray(2 * edge, 2 * edge + 2).includes(3),
    );
    const line = new Float32Array(CAGE_SEGMENT_FLOATS);
    writeEdgeRecord(model, at ?? -1, 0, COLORS, line, 0);
    // One end moves whole, the other not: halfway.
    expect(styleOf(line, 0).color).toEqual(near(COLORS.cageSmooth.map((c, i) => (c + (CAGE_INFLUENCE[i] ?? 0)) / 2)));
    expect(styleOf(line, 0).width).toBeCloseTo((CAGE_EDGE_WIDTH + CAGE_INFLUENCED_EDGE_WIDTH) / 2);
  });
});

describe('the corner records of a face', () => {
  it('has three corners per triangle, each with its position, the normal of the triangle and the slot', () => {
    const model = new CageModel(cubeCage());
    const top = 1;
    const out = new Float32Array(6 * FACE_CORNER_FLOATS);
    const corners = writeFaceCorners(model, top, 42, out, 0);
    expect(corners).toBe(6);
    for (let c = 0; c < corners; c++) {
      const corner = out.subarray(c * FACE_CORNER_FLOATS, (c + 1) * FACE_CORNER_FLOATS);
      expect(corner[2]).toBe(10);
      expect([...corner.subarray(3, 6)]).toEqual(near([0, 0, 1]));
      expect(corner[6]).toBe(42);
    }
  });

  it('shades a face that is not planar flat per triangle, each by its own normal', () => {
    const model = new CageModel(cubeCage());
    // Lift one corner of the top face (vertex 7): its two triangles lean differently.
    model.applyChanges({ moved: { indices: Uint32Array.from([7]), positions: Float32Array.from([10, 10, 14]) } });
    const out = new Float32Array(6 * FACE_CORNER_FLOATS);
    writeFaceCorners(model, 1, 0, out, 0);
    const normals = [0, 3].map((c) => Array.from(out.subarray(c * FACE_CORNER_FLOATS + 3, c * FACE_CORNER_FLOATS + 6)));
    expect(normals[0]).not.toEqual(normals[1]);
    for (const normal of normals) {
      expect(Math.hypot(...normal)).toBeCloseTo(1, 5);
      expect(normal[2] ?? 0).toBeGreaterThan(0);
    }
  });

  it('gives a triangle without area the normal of the face, and a face without area up', () => {
    const model = new CageModel(cubeCage());
    // Fold the top face onto a line: all four corners on x = y.
    model.applyChanges({
      moved: {
        indices: Uint32Array.from([4, 5, 7, 6]),
        positions: Float32Array.from([0, 0, 10, 1, 1, 10, 2, 2, 10, 3, 3, 10]),
      },
    });
    const out = new Float32Array(6 * FACE_CORNER_FLOATS);
    writeFaceCorners(model, 1, 0, out, 0);
    for (let c = 0; c < 6; c++) {
      expect([...out.subarray(c * FACE_CORNER_FLOATS + 3, c * FACE_CORNER_FLOATS + 6)]).toEqual(near([0, 0, 1]));
    }
  });

  it('writes from the given place on and returns the corners it wrote', () => {
    const model = new CageModel(cubeCage());
    const out = new Float32Array(10 * FACE_CORNER_FLOATS).fill(-1);
    writeFaceCorners(model, 0, 5, out, 2 * FACE_CORNER_FLOATS);
    expect(out[0]).toBe(-1);
    expect(out[2 * FACE_CORNER_FLOATS + 6]).toBe(5);
    expect(out[8 * FACE_CORNER_FLOATS]).toBe(-1);
  });
});
