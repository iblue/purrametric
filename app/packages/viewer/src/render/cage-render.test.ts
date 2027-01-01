import { describe, expect, it } from 'vitest';

import type { CageDisplay, CageEmphasis, DisplayStyle, FaceAnalysis } from '../api';
import { CageModel } from '../scene/cage-model';
import { checkedPiece } from '../scene/subd-surface';
import { cubeCage, faceId, quadMesh } from '../testing/cage-fixtures';
import type { FakeDraw } from '../testing/fake-gl';
import { fakeGl } from '../testing/fake-gl';
import { cubeFrame, drawFrame } from '../testing/frames';
import { CageBuffers } from './cage-buffers';
import { CAGE_DOT_RECORDS } from './cage-records';
import { QUAD_TRIANGLE_CORNERS } from './gpu-buffers';
import { analysisFragment } from './shaders/analysis';
import { FLAT_FRAGMENT } from './shaders/flat';
import { LINE_FRAGMENT } from './shaders/line';
import { SURFACE_FRAGMENT } from './shaders/surface';
import type { FrameInput } from './renderer';
import { Renderer } from './renderer';

/** The vertices a line draw of the cage's 12 edges draws: one quad of two triangles per edge. */
const EDGES = 12 * QUAD_TRIANGLE_CORNERS.length;
/** The vertices a line draw of the dots of the cage's 8 vertices draws. */
const DOTS = 8 * CAGE_DOT_RECORDS * QUAD_TRIANGLE_CORNERS.length;
/** The corners of the 6 faces of the cube, two triangles each. */
const FACE_CORNERS = 6 * 2 * 3;
/** The corners of the one quad of surface, two triangles. */
const SURFACE_CORNERS = 6;

const NO_ELEMENTS = { vertices: new Set<number>(), edges: new Set<number>(), faces: new Set<number>() };
const NO_EMPHASIS: CageEmphasis = { selected: NO_ELEMENTS, hovered: NO_ELEMENTS };

/** A renderer whose programs are all linked, and a frame without a model that shows the cage in the given display. */
function cageFrame(
  display: CageDisplay,
  options: { surface?: boolean; style?: DisplayStyle; emphasis?: CageEmphasis } = {},
) {
  const fake = fakeGl({ parallel: true, complete: () => true });
  const renderer = new Renderer(fake.gl, 'full', 'light');
  const buffers = new CageBuffers(fake.gl, 'light');
  buffers.setDisplay(display);
  buffers.loadCage(new CageModel(cubeCage()));
  if (options.surface === true) {
    buffers.loadSurface(
      [
        checkedPiece(
          quadMesh(
            1,
            [
              [0, 0, 5],
              [10, 0, 5],
              [10, 10, 5],
              [0, 10, 5],
            ],
            0,
          ),
        ),
      ],
      { min: [0, 0, 5], max: [10, 10, 5] },
    );
  }
  buffers.setEmphasis(options.emphasis ?? NO_EMPHASIS);
  const frame: FrameInput = {
    ...cubeFrame(fake.gl),
    active: null,
    style: options.style ?? 'shadedWithEdges',
    cage: buffers,
  };
  // The first frames find the programs compiled; the last one is the frame under test.
  drawFrame(renderer, frame);
  drawFrame(renderer, frame);
  fake.drawn.length = 0;
  drawFrame(renderer, frame);
  return { fake, renderer, buffers, frame };
}

/** The sizes of the draws of a program, in order. */
const countsOf = (draws: readonly FakeDraw[], fragment: string): number[] =>
  draws.filter((draw) => draw.fragment === fragment).map((draw) => draw.count);

describe('the frame of a cage', () => {
  it('shades the faces of the cage in box, and draws its edges and dots fainter behind the faces first, then in full', () => {
    const { fake } = cageFrame('box');
    expect(countsOf(fake.drawn, SURFACE_FRAGMENT)).toEqual([FACE_CORNERS]);
    // Each group of lines twice: the faint pass over everything and the full one.
    const lines = countsOf(fake.drawn, LINE_FRAGMENT);
    expect(lines.filter((n) => n === EDGES)).toHaveLength(2);
    expect(lines.filter((n) => n === DOTS)).toHaveLength(2);
    expect(countsOf(fake.drawn, FLAT_FRAGMENT)).toEqual([]);
  });

  it('shades the surface in both and smooth, not the faces of the cage', () => {
    for (const display of ['both', 'smooth'] as const) {
      const { fake } = cageFrame(display, { surface: true });
      expect(countsOf(fake.drawn, SURFACE_FRAGMENT)).toEqual([SURFACE_CORNERS]);
      const lines = countsOf(fake.drawn, LINE_FRAGMENT);
      expect(lines.filter((n) => n === EDGES)).toHaveLength(2);
    }
  });

  it('draws nothing shaded in both without a surface', () => {
    const { fake } = cageFrame('both');
    expect(countsOf(fake.drawn, SURFACE_FRAGMENT)).toEqual([]);
  });

  it('fills an emphasized face where the faces are not drawn shaded, and does not in box', () => {
    const emphasis = { selected: NO_ELEMENTS, hovered: { ...NO_ELEMENTS, faces: new Set([faceId(0)]) } };
    expect(countsOf(cageFrame('both', { surface: true, emphasis }).fake.drawn, FLAT_FRAGMENT)).toEqual([FACE_CORNERS]);
    expect(countsOf(cageFrame('box', { emphasis }).fake.drawn, FLAT_FRAGMENT)).toEqual([]);
    expect(countsOf(cageFrame('both', { surface: true }).fake.drawn, FLAT_FRAGMENT)).toEqual([]);
  });

  it('draws the lines once over everything in a wireframe, which has no faces', () => {
    const { fake } = cageFrame('box', { style: 'wireframe' });
    expect(countsOf(fake.drawn, SURFACE_FRAGMENT)).toEqual([]);
    const lines = countsOf(fake.drawn, LINE_FRAGMENT);
    expect(lines.filter((n) => n === EDGES)).toHaveLength(1);
    expect(lines.filter((n) => n === DOTS)).toHaveLength(1);
  });

  it('colours the surface in a zebra analysis as it colours the faces of the model, in a curvature map not', () => {
    const zebra: FaceAnalysis = {
      kind: 'zebra',
      mode: 'view',
      light: [0, 0, 1],
      stripes: 8,
      width: 0.5,
      turned: false,
      normals: new Map(),
    };
    const fake = fakeGl({ parallel: true, complete: () => true });
    const renderer = new Renderer(fake.gl, 'full', 'light');
    const buffers = new CageBuffers(fake.gl, 'light');
    buffers.loadCage(new CageModel(cubeCage()));
    buffers.loadSurface(
      [
        checkedPiece(
          quadMesh(
            1,
            [
              [0, 0, 5],
              [10, 0, 5],
              [10, 10, 5],
              [0, 10, 5],
            ],
            0,
          ),
        ),
      ],
      {
        min: [0, 0, 5],
        max: [10, 10, 5],
      },
    );
    const frame: FrameInput = { ...cubeFrame(fake.gl), active: null, cage: buffers, analysis: zebra };
    for (let i = 0; i < 3; i++) {
      fake.drawn.length = 0;
      drawFrame(renderer, frame);
    }
    expect(countsOf(fake.drawn, analysisFragment('zebra'))).toEqual([SURFACE_CORNERS]);
    expect(countsOf(fake.drawn, SURFACE_FRAGMENT)).toEqual([]);
    const curvature: FrameInput = {
      ...frame,
      analysis: {
        kind: 'curvature',
        quantity: 'mean',
        range: { min: -1, max: 1 },
        bands: 0,
        values: new Map(),
      },
    };
    for (let i = 0; i < 3; i++) {
      fake.drawn.length = 0;
      drawFrame(renderer, curvature);
    }
    expect(countsOf(fake.drawn, SURFACE_FRAGMENT)).toEqual([SURFACE_CORNERS]);
  });

  it('draws a frame without a cage as before, and a loaded cage that is removed draws no more', () => {
    const { fake, renderer, buffers, frame } = cageFrame('box');
    buffers.clearCage();
    fake.drawn.length = 0;
    drawFrame(renderer, frame);
    const lines = countsOf(fake.drawn, LINE_FRAGMENT);
    expect(lines.filter((n) => n === EDGES || n === DOTS)).toEqual([]);
    expect(countsOf(fake.drawn, SURFACE_FRAGMENT)).toEqual([]);
  });
});
