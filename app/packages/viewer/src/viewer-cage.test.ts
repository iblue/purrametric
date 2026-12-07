import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest';

import type { CageData, CameraState, ScreenPoint, Vec3, Viewer } from './api';
import { ViewerBug } from './bug';
import { standardOrientation } from './camera/camera';
import { silentContext } from './testing/context';
import { cubeCage, edgeId, faceId, gridCage, quadMesh, stripMesh, vertexId } from './testing/cage-fixtures';
import type { FakeGl } from './testing/fake-gl';
import { fakeGl } from './testing/fake-gl';
import { createViewer } from './viewer';

/** The time a test of two million triangles may take, in milliseconds: about a second alone, more beside 100 other files. */
const HEAVY_TEST_MS = 30_000;

/** A view from above on the cube cage, 40 mm high: ten pixels are 0.4 mm. */
const FROM_ABOVE: CameraState = {
  orientation: [...standardOrientation('top')],
  target: [5.013, 5.017, 5],
  height: 40,
};

/** A viewer on fake canvases and a fake WebGL context, and a way to run the frames it asked for. */
function viewerOnFakes(): { viewer: Viewer; fake: FakeGl; frames: () => void } {
  const fake = fakeGl({ parallel: true, complete: () => true });
  const sized = { clientWidth: 1000, clientHeight: 1000, width: 1000, height: 1000 };
  const model = { ...sized, getContext: () => fake.gl };
  const overlay = { ...sized, getContext: () => silentContext() };
  const viewer = createViewer({
    // The fakes have what the viewer asks of a canvas.
    // oxlint-disable-next-line typescript/no-unsafe-type-assertion
    model: model as unknown as HTMLCanvasElement,
    // oxlint-disable-next-line typescript/no-unsafe-type-assertion
    overlay: overlay as unknown as HTMLCanvasElement,
  });
  return { viewer, fake, frames: runFrames };
}

let pending: (() => void) | null = null;
function runFrames(): void {
  const frame = pending;
  pending = null;
  frame?.();
}

beforeEach(() => {
  pending = null;
  vi.stubGlobal('window', { devicePixelRatio: 1 });
  vi.stubGlobal('requestAnimationFrame', (callback: () => void) => {
    pending = callback;
    return 1;
  });
  vi.stubGlobal('cancelAnimationFrame', () => {
    pending = null;
  });
});

afterEach(() => {
  vi.unstubAllGlobals();
});

/** The elements of a cage with the given vertices. */
const only = (ids: number[]) => ({ vertices: new Set(ids), edges: new Set<number>(), faces: new Set<number>() });

describe('the cage layer of the viewer', () => {
  it('finds the vertex, edge and face of a cage by their ids where they are drawn', () => {
    const { viewer } = viewerOnFakes();
    viewer.setCamera(FROM_ABOVE);
    viewer.setCage(cubeCage());
    const at = (p: Vec3): ScreenPoint => viewer.project(p) ?? { x: Number.NaN, y: Number.NaN };
    const vertex = viewer.pickCage(at([10, 10, 10]), ['cageVertex', 'cageEdge', 'cageFace']);
    expect(vertex).toEqual({ kind: 'cageVertex', id: vertexId(7), point: [10, 10, 10] });
    const edge = viewer.pickCage(at([5, 10, 10]), ['cageVertex', 'cageEdge', 'cageFace']);
    expect([edge?.kind, edge?.id]).toEqual(['cageEdge', edgeId(11)]);
    const face = viewer.pickCage(at([3, 3, 10]), ['cageVertex', 'cageEdge', 'cageFace']);
    expect([face?.kind, face?.id]).toEqual(['cageFace', faceId(1)]);
    expect(viewer.pickCage(at([3, 3, 10]), [])).toBeNull();
    expect(viewer.pickCage({ x: 5, y: 5 }, ['cageVertex', 'cageEdge', 'cageFace'])).toBeNull();
  });

  it('finds nothing without a cage, and again nothing when the cage is removed', () => {
    const { viewer } = viewerOnFakes();
    viewer.setCamera(FROM_ABOVE);
    expect(viewer.pickCage({ x: 500, y: 500 }, ['cageFace'])).toBeNull();
    expect(viewer.pickCageBox({ left: 0, top: 0, right: 1000, bottom: 1000 }, ['cageVertex'], false)).toEqual({
      vertices: [],
      edges: [],
      faces: [],
    });
    viewer.setCage(cubeCage());
    expect(viewer.pickCage({ x: 500, y: 500 }, ['cageFace'])?.id).toBe(faceId(1));
    viewer.setCage(null);
    expect(viewer.pickCage({ x: 500, y: 500 }, ['cageFace'])).toBeNull();
  });

  it('follows a move of a vertex: the old place finds nothing, the new one the vertex', () => {
    const { viewer } = viewerOnFakes();
    viewer.setCamera(FROM_ABOVE);
    viewer.setCage(cubeCage());
    viewer.updateCage({ moved: { indices: Uint32Array.from([7]), positions: Float32Array.from([14, 12, 10]) } });
    const near = viewer.pickCage(viewer.project([14, 12, 10]) ?? { x: 0, y: 0 }, ['cageVertex']);
    expect(near?.id).toBe(vertexId(7));
    expect(near?.point).toEqual([14, 12, 10]);
    expect(viewer.pickCage(viewer.project([10, 10, 10]) ?? { x: 0, y: 0 }, ['cageVertex'])?.id).not.toBe(vertexId(7));
  });

  it('picks the cage face of the surface triangle in smooth, and takes the surface into the view', () => {
    const { viewer } = viewerOnFakes();
    viewer.setCamera(FROM_ABOVE);
    viewer.setCage(cubeCage());
    viewer.setCageDisplay('smooth');
    viewer.setSubdSurface([
      quadMesh(
        1,
        [
          [0, 0, 6],
          [5, 0, 6],
          [5, 10, 6],
          [0, 10, 6],
        ],
        4,
      ),
      quadMesh(
        2,
        [
          [5, 0, 6],
          [10, 0, 6],
          [10, 10, 6],
          [5, 10, 6],
        ],
        5,
      ),
    ]);
    const at = (p: Vec3): ScreenPoint => viewer.project(p) ?? { x: Number.NaN, y: Number.NaN };
    expect(viewer.pickCage(at([2, 5, 6]), ['cageFace'])?.id).toBe(faceId(4));
    expect(viewer.pickCage(at([8, 5, 6]), ['cageFace'])?.id).toBe(faceId(5));
    viewer.updateSubdSurface(
      [
        quadMesh(
          1,
          [
            [0, 0, 6],
            [5, 0, 6],
            [5, 10, 6],
            [0, 10, 6],
          ],
          2,
        ),
      ],
      [2],
    );
    expect(viewer.pickCage(at([2, 5, 6]), ['cageFace'])?.id).toBe(faceId(2));
    expect(viewer.pickCage(at([8, 5, 6]), ['cageFace'])).toBeNull();
    viewer.setSubdSurface(null);
    expect(viewer.pickCage(at([2, 5, 6]), ['cageFace'])).toBeNull();
  });

  it('takes the cage into the fit of the camera', () => {
    const { viewer } = viewerOnFakes();
    viewer.setCage(cubeCage());
    viewer.fit();
    const { target } = viewer.camera();
    expect(target.map((x) => Math.round(x))).toEqual([5, 5, 5]);
  });

  it('refuses an inconsistent cage or mesh with a ViewerBug and keeps what it had', () => {
    const { viewer } = viewerOnFakes();
    viewer.setCamera(FROM_ABOVE);
    viewer.setCage(cubeCage());
    const broken: CageData = { ...cubeCage(), vertices: { ...cubeCage().vertices, flags: new Uint8Array(3) } };
    expect(() => {
      viewer.setCage(broken);
    }).toThrow(ViewerBug);
    expect(viewer.pickCage({ x: 500, y: 500 }, ['cageFace'])?.id).toBe(faceId(1));
    expect(() => {
      viewer.updateSubdSurface([], [77]);
    }).toThrow(ViewerBug);
    expect(() => {
      viewer.updateCage({
        edgeTags: {
          indices: Uint32Array.from([99]),
          kinds: new Uint8Array(1),
          sharpness: new Float32Array(1),
          flags: new Uint8Array(1),
        },
      });
    }).toThrow(ViewerBug);
    viewer.setCage(null);
    expect(() => {
      viewer.updateCage({});
    }).toThrow(ViewerBug);
  });

  it('keeps the emphasis and the display it was given before the cage', () => {
    const { viewer, frames } = viewerOnFakes();
    viewer.setCageDisplay('box');
    viewer.setCageEmphasis({ selected: only([vertexId(1)]), hovered: only([]) });
    viewer.setCage(cubeCage());
    frames();
    viewer.setCageEmphasis({ selected: only([]), hovered: only([vertexId(2)]) });
    frames();
    expect(viewer.pickCage({ x: 0, y: 0 }, [])).toBeNull();
  });
});

describe('a cage of 2 · 10⁴ edges', () => {
  /** The calls that make a buffer, a texture or a vertex array, or give them new storage. */
  const ALLOCATES = new Set([
    'createBuffer',
    'createTexture',
    'createVertexArray',
    'bufferData',
    'texImage2D',
    'texStorage2D',
  ]);

  it('draws frame after frame without making a buffer or uploading anything', () => {
    const { viewer, fake, frames } = viewerOnFakes();
    const cage = gridCage(100);
    expect(cage.edges.ids.length).toBe(20_200);
    viewer.setCamera({ ...FROM_ABOVE, target: [50, 50, 0], height: 120 });
    viewer.setCage(cage);
    viewer.setCageEmphasis({
      selected: { vertices: new Set([vertexId(50)]), edges: new Set([edgeId(7)]), faces: new Set([faceId(3)]) },
      hovered: { vertices: new Set(), edges: new Set(), faces: new Set() },
    });
    // The first frames compile the programs, then the frame is steady.
    for (let i = 0; i < 4; i++) {
      viewer.requestRender();
      frames();
    }
    fake.calls.length = 0;
    fake.uploads.length = 0;
    for (let i = 0; i < 3; i++) {
      viewer.requestRender();
      frames();
    }
    expect(fake.calls.filter((call) => ALLOCATES.has(call))).toEqual([]);
    expect(fake.uploads).toEqual([]);
    expect(fake.drawn.length).toBeGreaterThan(0);
  });

  it('writes a drag of a hundred vertices as a few records, not as the cage', () => {
    const { viewer, fake } = viewerOnFakes();
    const cage = gridCage(100);
    viewer.setCage(cage);
    const full = fake.uploads.filter((u) => u.method === 'bufferData').reduce((sum, u) => sum + u.size, 0);
    fake.uploads.length = 0;
    // A row of a hundred vertices in the middle of the grid, lifted.
    const indices = Uint32Array.from({ length: 100 }, (_, i) => 50 * 101 + i);
    const positions = new Float32Array(300);
    indices.forEach((vertex, k) => {
      positions.set([cage.vertices.positions[vertex * 3] ?? 0, 50, 3], k * 3);
    });
    viewer.updateCage({ moved: { indices, positions } });
    expect(fake.uploads.every((u) => u.method === 'bufferSubData')).toBe(true);
    const written = fake.uploads.reduce((sum, u) => sum + u.size, 0);
    expect(written).toBeGreaterThan(0);
    expect(written).toBeLessThan(full / 10);
  });

  it('picks a vertex, an edge and a face, and the elements in a rectangle, of the whole cage', () => {
    const { viewer } = viewerOnFakes();
    viewer.setCamera({ ...FROM_ABOVE, target: [50.01, 50.01, 0], height: 120 });
    viewer.setCage(gridCage(100));
    const at = (p: Vec3): ScreenPoint => viewer.project(p) ?? { x: Number.NaN, y: Number.NaN };
    expect(viewer.pickCage(at([30, 40, 0]), ['cageVertex'])?.id).toBe(vertexId(40 * 101 + 30));
    expect(viewer.pickCage(at([30.5, 40, 0]), ['cageEdge'])?.kind).toBe('cageEdge');
    expect(viewer.pickCage(at([30.5, 40.5, 0]), ['cageFace'])?.id).toBe(faceId(40 * 100 + 30));
    const box = viewer.pickCageBox(
      {
        left: at([9.5, 9.5, 0]).x,
        right: at([20.5, 20.5, 0]).x,
        top: at([20.5, 20.5, 0]).y,
        bottom: at([9.5, 9.5, 0]).y,
      },
      ['cageVertex', 'cageEdge', 'cageFace'],
      true,
    );
    expect(box.vertices.length).toBe(11 * 11);
    expect(box.faces.length).toBe(10 * 10);
    expect(box.edges.length).toBe(2 * 10 * 11);
  });

  it(
    'builds the buffers of 2 · 10⁶ triangles of surface in 10⁴ meshes with one allocation of the GPU and one write each',
    () => {
      const { viewer, fake } = viewerOnFakes();
      // The meshes share their arrays: what matters here is the number of triangles, not their positions.
      const template = stripMesh(0, 200, 0);
      const meshes = Array.from({ length: 10_000 }, (_, i) => ({ ...template, id: i }));
      fake.uploads.length = 0;
      viewer.setSubdSurface(meshes);
      expect(fake.uploads.filter((u) => u.method === 'bufferData')).toHaveLength(1);
      expect(fake.uploads.filter((u) => u.method === 'bufferSubData')).toHaveLength(10_000);
      // A drag changes a few of them, of the same size: written in place, nothing else.
      fake.uploads.length = 0;
      viewer.updateSubdSurface(
        [3, 77, 4000].map((id) => stripMesh(id, 200, 1, 2)),
        [],
      );
      expect(fake.uploads.map((u) => u.method)).toEqual(['bufferSubData', 'bufferSubData', 'bufferSubData']);
    },
    HEAVY_TEST_MS,
  );
});
