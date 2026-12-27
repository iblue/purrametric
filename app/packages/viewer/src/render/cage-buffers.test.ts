import { describe, expect, it } from 'vitest';

import type { CageEmphasis } from '../api';
import { CAGE_EDGE_BOUNDARY, CAGE_IMAGE } from '../cage-flags';
import { EMPHASIS_FADED, EMPHASIS_HOVER, EMPHASIS_NONE, EMPHASIS_SELECTED } from '../emphasis';
import { CageModel } from '../scene/cage-model';
import { checkedPiece } from '../scene/subd-surface';
import {
  SLOT_BODY_SHIFT,
  SLOT_FLAG_EMPHASIZED_ONLY,
  SLOT_FLAG_SHEET,
  SLOT_STATE_COMPONENTS,
} from '../scene/view-geometry';
import { cubeCage, cubeEdge, edgeId, faceId, gridCage, quadMesh, stripMesh, vertexId } from '../testing/cage-fixtures';
import { fakeGl } from '../testing/fake-gl';
import { CageBuffers } from './cage-buffers';
import { CAGE_DOT_RECORDS, CAGE_SEGMENT_FLOATS, FACE_CORNER_FLOATS } from './cage-records';
import { SEGMENT_QUAD_CORNERS } from './gpu-buffers';
import { POOL_PLAIN_CORNER_FLOATS } from './triangle-pool';

const BYTES = Float32Array.BYTES_PER_ELEMENT;

/** The bytes a segment record of the cage takes in its buffer: one copy per corner of its quad. */
const SEGMENT_BYTES = SEGMENT_QUAD_CORNERS * CAGE_SEGMENT_FLOATS * BYTES;

/** The time a test of two million triangles may take, in milliseconds: about a second alone, more beside 100 other files. */
const HEAVY_TEST_MS = 30_000;

const NO_ELEMENTS = { vertices: new Set<number>(), edges: new Set<number>(), faces: new Set<number>() };

function emphasis(
  change: Partial<{ selected: Partial<typeof NO_ELEMENTS>; hovered: Partial<typeof NO_ELEMENTS> }>,
): CageEmphasis {
  return {
    selected: { ...NO_ELEMENTS, ...change.selected },
    hovered: { ...NO_ELEMENTS, ...change.hovered },
  };
}

function setup() {
  const fake = fakeGl({ parallel: true, complete: () => true });
  const buffers = new CageBuffers(fake.gl, 'light');
  const model = new CageModel(cubeCage());
  return { fake, buffers, model };
}

/** The slots of the cube cage: vertices 0–7, edges 8–19, faces 20–25. */
const EDGE_SLOT = (edge: number): number => 8 + edge;
const FACE_SLOT = (face: number): number => 20 + face;

describe('CageBuffers: the cage', () => {
  it('holds a segment per edge, four dots per vertex and the triangles of the faces, with one slot per element', () => {
    const { fake, buffers, model } = setup();
    fake.uploads.length = 0;
    buffers.loadCage(model);
    expect(buffers.edges.count).toBe(12);
    expect(buffers.dots.count).toBe(8 * CAGE_DOT_RECORDS);
    expect(buffers.faces.count).toBe(6 * 2 * 3);
    expect(buffers.faces.meshes).toBe(6);
    const sizes = fake.uploads.filter((u) => u.method === 'bufferData').map((u) => u.size);
    expect(sizes).toContain(12 * SEGMENT_BYTES);
    expect(sizes).toContain(8 * CAGE_DOT_RECORDS * SEGMENT_BYTES);
    expect(sizes).toContain(36 * FACE_CORNER_FLOATS * BYTES);
    expect(buffers.hasCage).toBe(true);
  });

  it('has no cage after it is cleared, and loads another in its place', () => {
    const { buffers, model } = setup();
    buffers.loadCage(model);
    buffers.clearCage();
    expect([buffers.hasCage, buffers.edges.count, buffers.dots.count, buffers.faces.count]).toEqual([false, 0, 0, 0]);
    expect(buffers.shaded).toEqual([]);
    buffers.loadCage(new CageModel(gridCage(2)));
    expect([buffers.edges.count, buffers.faces.meshes]).toEqual([12, 4]);
  });

  it('writes only the records a move touches: three edges, one vertex, three faces', () => {
    const { fake, buffers, model } = setup();
    buffers.loadCage(model);
    fake.uploads.length = 0;
    const delta = model.applyChanges({
      moved: { indices: Uint32Array.from([7]), positions: Float32Array.from([12, 12, 12]) },
    });
    buffers.updateCage(model, delta);
    expect(fake.uploads.every((u) => u.method === 'bufferSubData')).toBe(true);
    const written = fake.uploads.reduce((sum, u) => sum + u.size, 0);
    const edges = 3 * SEGMENT_BYTES;
    const dots = CAGE_DOT_RECORDS * SEGMENT_BYTES;
    const faces = 3 * 6 * FACE_CORNER_FLOATS * BYTES;
    expect(written).toBe(edges + dots + faces);
    // The vertex's dots are written where they lie: records 28 … 31.
    expect(fake.uploads).toContainEqual({
      method: 'bufferSubData',
      offset: 7 * CAGE_DOT_RECORDS * SEGMENT_BYTES,
      size: dots,
    });
    expect(buffers.faces.count).toBe(36);
  });

  it('writes consecutive edges of a change as one run', () => {
    const fake = fakeGl({ parallel: true, complete: () => true });
    const buffers = new CageBuffers(fake.gl, 'light');
    const model = new CageModel(gridCage(3));
    buffers.loadCage(model);
    fake.uploads.length = 0;
    // Edges 0 … 9 in a row change their tags.
    const indices = Uint32Array.from({ length: 10 }, (_, i) => i);
    const delta = model.applyChanges({
      edgeTags: {
        indices,
        kinds: new Uint8Array(10),
        sharpness: new Float32Array(10),
        flags: new Uint8Array(10).fill(CAGE_IMAGE),
      },
    });
    buffers.updateCage(model, delta);
    expect(fake.uploads).toEqual([{ method: 'bufferSubData', offset: 0, size: 10 * SEGMENT_BYTES }]);
  });

  it('writes the edges and dots again in the colours of another theme, and nothing for the one they have', () => {
    const { fake, buffers, model } = setup();
    buffers.setTheme('dark');
    buffers.loadCage(model);
    fake.uploads.length = 0;
    buffers.setTheme('dark');
    expect(fake.uploads).toEqual([]);
    buffers.setTheme('light');
    expect(fake.uploads).toEqual([
      { method: 'bufferData', offset: 0, size: 12 * SEGMENT_BYTES },
      { method: 'bufferData', offset: 0, size: 8 * CAGE_DOT_RECORDS * SEGMENT_BYTES },
    ]);
  });

  it('writes nothing for another theme without a cage', () => {
    const { fake, buffers } = setup();
    fake.uploads.length = 0;
    buffers.setTheme('dark');
    expect(fake.uploads).toEqual([]);
  });

  it('writes the states of faces whose tags changed, in one upload of a row', () => {
    const { fake, buffers, model } = setup();
    buffers.loadCage(model);
    fake.uploads.length = 0;
    buffers.updateCage(
      model,
      model.applyChanges({ faceFlags: { indices: Uint32Array.from([4]), flags: Uint8Array.from([CAGE_IMAGE]) } }),
    );
    expect(fake.uploads).toEqual([{ method: 'texSubImage2D', offset: 0, size: 1 }]);
    expect(buffers.states.state(FACE_SLOT(4))[0]).toBe(EMPHASIS_FADED);
    expect(buffers.states.state(FACE_SLOT(3))[0]).toBe(EMPHASIS_NONE);
  });

  it('refuses a change of a cage that is not the loaded one', () => {
    const { buffers, model } = setup();
    buffers.loadCage(model);
    const other = new CageModel(cubeCage());
    expect(() => {
      buffers.updateCage(other, other.applyChanges({}));
    }).toThrow(/not loaded/);
  });
});

/** A surface of one square piece in the plane z = 0 over the footprint of the cube. */
const surface = (): ReturnType<typeof checkedPiece>[] => [
  checkedPiece(
    quadMesh(
      1,
      [
        [0, 0, 0],
        [10, 0, 0],
        [10, 10, 0],
        [0, 10, 0],
      ],
      0,
    ),
  ),
];

/** A piece of the given id with a strip of `triangles` triangles. */
const piece = (id: number, triangles: number) => checkedPiece(stripMesh(id, triangles, 0));

describe('CageBuffers: the displays', () => {
  it('shades the cage faces in box, the surface in both and smooth, and nothing where there is none', () => {
    const { buffers, model } = setup();
    buffers.loadCage(model);
    buffers.setDisplay('box');
    expect(buffers.shaded.map((set) => set.faces.faces)).toEqual([buffers.faces]);
    expect(buffers.shaded[0]?.bounds).toEqual({ min: [0, 0, 0], max: [10, 10, 10] });
    buffers.setDisplay('both');
    expect(buffers.shaded).toEqual([]);
    buffers.loadSurface(surface(), { min: [0, 0, 0], max: [10, 10, 0] });
    expect(buffers.shaded.map((set) => set.faces.faces)).toEqual([buffers.surface]);
    buffers.setDisplay('smooth');
    expect(buffers.shaded.map((set) => set.faces.faces)).toEqual([buffers.surface]);
    buffers.setDisplay('box');
    expect(buffers.shaded.map((set) => set.faces.faces)).toEqual([buffers.faces]);
  });

  it('keeps the same sets until something that decides them changes', () => {
    const { buffers, model } = setup();
    buffers.loadCage(model);
    buffers.setDisplay('box');
    const sets = buffers.shaded;
    buffers.setEmphasis(emphasis({ selected: { vertices: new Set([vertexId(1)]) } }));
    buffers.setDisplay('box');
    expect(buffers.shaded).toBe(sets);
  });

  it('shows lines and dots only where they are emphasized in smooth', () => {
    const { buffers, model } = setup();
    buffers.loadCage(model);
    for (const slot of [0, 7, EDGE_SLOT(0), EDGE_SLOT(11)]) {
      expect((buffers.states.state(slot)[3] ?? 0) & SLOT_FLAG_EMPHASIZED_ONLY).toBe(0);
    }
    buffers.setDisplay('smooth');
    for (const slot of [0, 7, EDGE_SLOT(0), EDGE_SLOT(11)]) {
      expect((buffers.states.state(slot)[3] ?? 0) & SLOT_FLAG_EMPHASIZED_ONLY).not.toBe(0);
    }
    // The faces are not lines.
    expect((buffers.states.state(FACE_SLOT(0))[3] ?? 0) & SLOT_FLAG_EMPHASIZED_ONLY).toBe(0);
    buffers.setDisplay('both');
    expect((buffers.states.state(0)[3] ?? 0) & SLOT_FLAG_EMPHASIZED_ONLY).toBe(0);
  });

  it('fills emphasized faces where it does not draw them shaded, and only then', () => {
    const { buffers, model } = setup();
    buffers.loadCage(model);
    buffers.setEmphasis(emphasis({ hovered: { faces: new Set([faceId(2)]) } }));
    buffers.setDisplay('box');
    expect(buffers.fillsFaces).toBe(false);
    buffers.setDisplay('both');
    expect(buffers.fillsFaces).toBe(true);
    buffers.setEmphasis(emphasis({}));
    expect(buffers.fillsFaces).toBe(false);
    // Emphasized vertices and edges need no fill of faces.
    buffers.setEmphasis(emphasis({ selected: { vertices: new Set([vertexId(1)]), edges: new Set([edgeId(1)]) } }));
    expect(buffers.fillsFaces).toBe(false);
  });

  it('marks the surface as a sheet where the cage has a boundary and as a closed shell where it has none', () => {
    const { buffers, model } = setup();
    buffers.loadCage(model);
    buffers.loadSurface(surface(), null);
    expect(model.isOpen).toBe(false);
    // The state of the one slot of the surface is private to its texture, so look at what the faces of the cage got.
    expect((buffers.states.state(FACE_SLOT(0))[3] ?? 0) & SLOT_FLAG_SHEET).toBe(0);
    expect((buffers.states.state(FACE_SLOT(0))[3] ?? 0) >> SLOT_BODY_SHIFT).toBeGreaterThan(0);
    const edge = cubeEdge(0, 1);
    buffers.updateCage(
      model,
      model.applyChanges({
        edgeTags: {
          indices: Uint32Array.from([edge]),
          kinds: Uint8Array.from([CAGE_EDGE_BOUNDARY]),
          sharpness: new Float32Array(1),
          flags: new Uint8Array(1),
        },
      }),
    );
    buffers.setDisplay('smooth');
    buffers.setDisplay('both');
    expect((buffers.states.state(FACE_SLOT(0))[3] ?? 0) & SLOT_FLAG_SHEET).not.toBe(0);
  });
});

describe('CageBuffers: the dimmed surface', () => {
  it('writes the one state of the surface when it is dimmed or shown at full strength again, and only then', () => {
    const { fake, buffers, model } = setup();
    buffers.loadCage(model);
    buffers.loadSurface(surface(), null);
    const writes = () => fake.calls.filter((call) => call === 'texImage2D').length;
    const before = writes();
    buffers.setSurfaceDimmed(true);
    expect(writes()).toBe(before + 1);
    buffers.setSurfaceDimmed(true);
    expect(writes()).toBe(before + 1);
    buffers.setSurfaceDimmed(false);
    expect(writes()).toBe(before + 2);
  });
});

describe('CageBuffers: the emphasis', () => {
  it('gives the elements their codes by id, the hover over the selection, and others none', () => {
    const { buffers, model } = setup();
    buffers.loadCage(model);
    buffers.setEmphasis(
      emphasis({
        selected: {
          vertices: new Set([vertexId(2), vertexId(3)]),
          edges: new Set([edgeId(5)]),
          faces: new Set([faceId(1)]),
        },
        hovered: { vertices: new Set([vertexId(3)]), faces: new Set([faceId(4)]) },
      }),
    );
    const code = (slot: number): number => buffers.states.state(slot)[0] ?? Number.NaN;
    expect(code(2)).toBe(EMPHASIS_SELECTED);
    expect(code(3)).toBe(EMPHASIS_HOVER);
    expect(code(4)).toBe(EMPHASIS_NONE);
    expect(code(EDGE_SLOT(5))).toBe(EMPHASIS_SELECTED);
    expect(code(EDGE_SLOT(6))).toBe(EMPHASIS_NONE);
    expect(code(FACE_SLOT(1))).toBe(EMPHASIS_SELECTED);
    expect(code(FACE_SLOT(4))).toBe(EMPHASIS_HOVER);
  });

  it('takes back the emphasis of an earlier call, writing only the rows it touches', () => {
    const { fake, buffers, model } = setup();
    buffers.loadCage(model);
    buffers.setEmphasis(emphasis({ selected: { vertices: new Set([vertexId(2)]) } }));
    fake.uploads.length = 0;
    buffers.setEmphasis(emphasis({ hovered: { edges: new Set([edgeId(0)]) } }));
    expect(buffers.states.state(2)[0]).toBe(EMPHASIS_NONE);
    expect(buffers.states.state(EDGE_SLOT(0))[0]).toBe(EMPHASIS_HOVER);
    // All the slots of this cage lie in the first row: one upload of one row.
    expect(fake.uploads).toEqual([{ method: 'texSubImage2D', offset: 0, size: 1 }]);
  });

  it('writes nothing and tells no change for an emphasis that gives every element the one it shows', () => {
    const { fake, buffers, model } = setup();
    expect(buffers.setEmphasis(emphasis({ selected: { vertices: new Set([vertexId(2)]) } }))).toBe(false);
    buffers.loadCage(model);
    fake.uploads.length = 0;
    // Hovered and selected: shown as hovered either way; an id of no element changes nothing.
    const hovered = { vertices: new Set([vertexId(2)]) };
    expect(buffers.setEmphasis(emphasis({ hovered }))).toBe(true);
    expect(buffers.setEmphasis(emphasis({ hovered, selected: { vertices: new Set([vertexId(2), 999999]) } }))).toBe(
      false,
    );
    expect(fake.uploads).toHaveLength(1);
  });

  it('ignores ids that are no element of the cage, and keeps the emphasis for a cage set later', () => {
    const fake = fakeGl({ parallel: true, complete: () => true });
    const buffers = new CageBuffers(fake.gl, 'light');
    buffers.setEmphasis(
      emphasis({ selected: { vertices: new Set([vertexId(1), 999999]), faces: new Set([faceId(0)]) } }),
    );
    const model = new CageModel(cubeCage());
    buffers.loadCage(model);
    expect(buffers.states.state(1)[0]).toBe(EMPHASIS_SELECTED);
    expect(buffers.states.state(FACE_SLOT(0))[0]).toBe(EMPHASIS_SELECTED);
    // Another cage in which the id is no vertex: no emphasis there.
    buffers.loadCage(new CageModel(gridCage(1)));
    expect(buffers.states.state(1)[0]).toBe(EMPHASIS_SELECTED);
    buffers.setEmphasis(emphasis({ selected: { vertices: new Set([12345]) } }));
    for (let slot = 0; slot < 4 + 4 + 1; slot++) {
      expect(buffers.states.state(slot)[0]).toBe(EMPHASIS_NONE);
    }
  });

  it('dims the faces that are images of a symmetry unless something emphasizes them', () => {
    const { buffers } = setup();
    const cage = cubeCage();
    cage.faces.flags[2] = CAGE_IMAGE;
    cage.faces.flags[3] = CAGE_IMAGE;
    const model = new CageModel(cage);
    buffers.loadCage(model);
    buffers.setEmphasis(emphasis({ selected: { faces: new Set([faceId(3)]) } }));
    expect(buffers.states.state(FACE_SLOT(2))[0]).toBe(EMPHASIS_FADED);
    expect(buffers.states.state(FACE_SLOT(3))[0]).toBe(EMPHASIS_SELECTED);
    buffers.setEmphasis(emphasis({}));
    expect(buffers.states.state(FACE_SLOT(3))[0]).toBe(EMPHASIS_FADED);
    expect(buffers.states.state(FACE_SLOT(0))[0]).toBe(EMPHASIS_NONE);
  });

  it('writes a state in as many components as the shaders read', () => {
    const { buffers, model } = setup();
    buffers.loadCage(model);
    expect(buffers.states.state(0).length).toBe(SLOT_STATE_COMPONENTS);
  });
});

describe('CageBuffers: the surface', () => {
  it('holds the corners of every mesh, two vectors each, by the ids of the meshes', () => {
    const { fake, buffers } = setup();
    fake.uploads.length = 0;
    buffers.loadSurface([piece(5, 4), piece(9, 6)], null);
    expect(buffers.surface.meshes).toBe(2);
    expect(buffers.surface.count).toBe((4 + 6) * 3);
    expect(buffers.surface.firstCorner(5)).toBe(0);
    expect(buffers.surface.firstCorner(9)).toBe(12);
    const written = fake.uploads.filter((u) => u.method === 'bufferSubData').reduce((sum, u) => sum + u.size, 0);
    expect(written).toBe(10 * 3 * POOL_PLAIN_CORNER_FLOATS * BYTES);
  });

  it('overwrites a changed mesh of the same size in place, writing only its triangles', () => {
    const { fake, buffers } = setup();
    buffers.loadSurface([piece(1, 100), piece(2, 100), piece(3, 100)], null);
    fake.uploads.length = 0;
    buffers.updateSurface([piece(2, 100)], [], null);
    expect(fake.uploads).toEqual([
      {
        method: 'bufferSubData',
        offset: 300 * POOL_PLAIN_CORNER_FLOATS * BYTES,
        size: 300 * POOL_PLAIN_CORNER_FLOATS * BYTES,
      },
    ]);
    expect(buffers.surface.count).toBe(900);
  });

  it('adds and removes meshes without touching the others', () => {
    const { fake, buffers } = setup();
    buffers.loadSurface([piece(1, 10), piece(2, 10)], null);
    fake.uploads.length = 0;
    buffers.updateSurface([piece(3, 10)], [1], null);
    expect(buffers.surface.has(1)).toBe(false);
    expect([buffers.surface.firstCorner(2), buffers.surface.firstCorner(3)]).toEqual([30, 60]);
    // The removed mesh is zeroed, the new one written at the end: nothing else.
    expect(fake.uploads.map((u) => u.method)).toEqual(['bufferSubData', 'bufferSubData']);
  });

  it('clears the surface', () => {
    const { buffers } = setup();
    buffers.loadSurface([piece(1, 10)], { min: [0, 0, 0], max: [1, 1, 0] });
    buffers.clearSurface();
    expect(buffers.surface.count).toBe(0);
    expect(buffers.shaded).toEqual([]);
  });

  it(
    'takes a surface of two million triangles as 10⁴ meshes without a copy of it on the CPU',
    () => {
      const { fake, buffers } = setup();
      // The pieces share their arrays: what matters here is the number of triangles, not their positions.
      const template = piece(0, 200);
      const pieces = Array.from({ length: 10_000 }, (_, i) => ({ ...template, id: i }));
      fake.uploads.length = 0;
      buffers.loadSurface(pieces, null);
      expect(buffers.surface.count).toBe(2_000_000 * 3);
      // One allocation on the GPU for all, then one write per mesh: nothing is copied to make room.
      expect(fake.uploads.filter((u) => u.method === 'bufferData')).toHaveLength(1);
      expect(fake.uploads.filter((u) => u.method === 'copyBufferSubData')).toEqual([]);
      expect(fake.uploads.filter((u) => u.method === 'bufferSubData')).toHaveLength(10_000);
    },
    HEAVY_TEST_MS,
  );
});
