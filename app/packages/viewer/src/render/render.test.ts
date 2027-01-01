import { describe, expect, it } from 'vitest';

import { look } from '../testing/looks';

import { near } from '../testing/matchers';
import type { FaceAnalysis, Theme, Vec3 } from '../api';
import { cameraBasis, INITIAL_POSE } from '../camera/camera';
import { transformPoint } from '../math/mat4';
import { dot, length, scale, X_AXIS, Y_AXIS, Z_AXIS } from '../math/vec3';
import { occlusionKernel } from './ambient-occlusion';
import {
  clampedLighting,
  DEFAULT_LIGHTING,
  EXPOSURE,
  exposureFactor,
  KEY_COLOR,
  KEY_DIRECTION,
  keyColor,
  keyDirection,
  keyLightWorld,
  LIGHTING_RANGES,
  shadowProjection,
} from './lighting';
import { linearColor, normalReflectance, rgb, srgbToLinear } from './materials';
import {
  cssColor,
  cssHexColor,
  DEBUG_COLORS,
  debugColor,
  EDGE_FULL_WIDTH_SHARE,
  EDGE_MIN_WIDTH_SCALE,
  DEBUG_ON_MODEL_STROKE_WIDTH,
  EDGE_WIDTHS,
  edgeWidths,
  edgeWidthScale,
  opaque,
  parseCssHexColor,
  TRIANGLE_SIDE_COLOR,
  TRIANGLE_SIDE_WIDTH,
  VIEW_COLORS,
} from './palette';
import type { FrameInput } from './renderer';
import { drawsTriangleSides, FRAMES_IN_FLIGHT, Renderer } from './renderer';
import {
  IRRADIANCE_FRAGMENT,
  PREFILTER_FRAGMENT,
  REFLECTANCE_TABLE_FRAGMENT,
  RESAMPLE_FRAGMENT,
  STUDIO_FRAGMENT,
} from './shaders/environment';
import { BACKGROUND_FRAGMENT } from './shaders/flat';
import { LINE_FRAGMENT } from './shaders/line';
import { BLUR_FRAGMENT, OCCLUSION_FRAGMENT, OCCLUSION_SAMPLES } from './shaders/occlusion';
import {
  DEPTH_FRAGMENT,
  FACE_DEPTH_FRAGMENT,
  SECTION_DEPTH_FRAGMENT,
  PLAIN_FRAGMENT,
  SURFACE_FRAGMENT,
  surfaceFragment,
} from './shaders/surface';
import { GLASS_LAYERS, transmits } from './face-shading';
import { LookTable } from './looks';
import {
  CornerValueBuffer,
  FloatTableTexture,
  QUAD_TRIANGLE_CORNERS,
  SEGMENT_QUAD_CORNERS,
  SegmentBuffer,
  STYLED_SEGMENT_STRIDE,
  VertexBuffer,
} from './gpu-buffers';
import { CORNER_VALUES } from '../scene/corner-values';
import { MarkBuffers } from './mark-buffers';
import { assembleMarks } from '../scene/marks';
import { ViewerBug } from '../bug';
import type { FakeDraw, FakeGl } from '../testing/fake-gl';
import { FAKE_MAX_SAMPLES, fakeGl } from '../testing/fake-gl';
import { cubeFrame, drawFrame, sheetOnCubeFrame } from '../testing/frames';
import { BODY_NUMBERS, SEGMENT_VERTICES, SLOT_VERTEX_STRIDE } from '../scene/view-geometry';
import { analysisFragment } from './shaders/analysis';
import { CAP_NUMBER, FACE_OVERLAP, NO_BODIES, OVERLAP_SHADE, OVERLAP_STRIPE_PIXELS } from './shaders/overlap';
import { OVERLAP_BODIES_FRAGMENT, OVERLAP_NEAREST_FRAGMENT } from './shaders/overlap-passes';

const PRECISION = 6;

describe('materials', () => {
  it('reads packed colours', () => {
    expect(rgb(0xff8000)).toEqual(near([1, 128 / 255, 0], PRECISION));
  });

  it('converts sRGB to linear at both ends and on both pieces of the curve', () => {
    expect(srgbToLinear(0)).toBe(0);
    expect(srgbToLinear(1)).toBeCloseTo(1, PRECISION);
    expect(srgbToLinear(0.04)).toBeCloseTo(0.04 / 12.92, PRECISION);
    expect(srgbToLinear(0.5)).toBeCloseTo(0.214041, 5);
    expect(linearColor([0, 1, 0.5])).toEqual(near([0, 1, srgbToLinear(0.5)], PRECISION));
  });

  it('gives a dielectric of index 1.5 four percent reflectance', () => {
    expect(normalReflectance(1.5)).toBeCloseTo(0.04, PRECISION);
    expect(normalReflectance(1)).toBe(0);
  });
});

describe('palette', () => {
  it('gives each debug value its colour, in turn', () => {
    expect(debugColor(0)).toBe(DEBUG_COLORS[0]);
    expect(debugColor(1)).toBe(DEBUG_COLORS[1]);
    expect(debugColor(DEBUG_COLORS.length)).toBe(DEBUG_COLORS[0]);
  });

  it('draws the plain edges in every display style but the shaded one, and the emphasized ones in all', () => {
    expect(edgeWidths('shadedWithEdges')).toEqual(EDGE_WIDTHS);
    expect(edgeWidths('wireframe')).toEqual(EDGE_WIDTHS);
    expect(edgeWidths('shadedWithEdgesAndTriangles')).toEqual(EDGE_WIDTHS);
    // Shaded, a plain edge and a faded one are not drawn; the emphasized ones are, as wide as in the other styles.
    const [plain, faded, ...emphasized] = edgeWidths('shaded');
    expect([plain, faded]).toEqual([0, 0]);
    expect(emphasized).toEqual(EDGE_WIDTHS.slice(2));
    expect(EDGE_WIDTHS[1]).toBe(EDGE_WIDTHS[0]);
  });

  it('draws the sides of the triangles only shaded with edges and triangles, thinner than edges and translucent', () => {
    expect(drawsTriangleSides('shadedWithEdgesAndTriangles')).toBe(true);
    for (const style of ['shadedWithEdges', 'shaded', 'wireframe'] as const) {
      expect(drawsTriangleSides(style)).toBe(false);
    }
    expect(TRIANGLE_SIDE_WIDTH).toBeLessThan(EDGE_WIDTHS[0]);
    expect(TRIANGLE_SIDE_WIDTH).toBeLessThan(DEBUG_ON_MODEL_STROKE_WIDTH);
    expect(TRIANGLE_SIDE_COLOR[3]).toBeLessThan(1);
  });

  it('writes CSS colours', () => {
    expect(cssColor([1, 0.5, 0])).toBe('rgb(255 128 0)');
  });

  it('makes every colour of a table opaque and keeps its components', () => {
    expect(
      opaque([
        [0, 0, 0],
        [0.5, 0.5, 0.5],
        [1, 1, 0],
        [1, 0, 0],
        [0, 1, 0],
        [0, 0, 1],
      ]),
    ).toEqual([
      [0, 0, 0, 1],
      [0.5, 0.5, 0.5, 1],
      [1, 1, 0, 1],
      [1, 0, 0, 1],
      [0, 1, 0, 1],
      [0, 0, 1, 1],
    ]);
  });

  it('writes and reads CSS hex colours of packed colours', () => {
    expect(cssHexColor(0x0a0b0c)).toBe('#0a0b0c');
    expect(parseCssHexColor('#0A0b0C')).toBe(0x0a0b0c);
    expect(parseCssHexColor(cssHexColor(0xb8bfcc))).toBe(0xb8bfcc);
    expect(parseCssHexColor('#fff')).toBeNull();
    expect(parseCssHexColor('red')).toBeNull();
  });

  it('writes CSS colours with an opacity, and an opaque one as without', () => {
    expect(cssColor([0, 0, 1], 0.45)).toBe('rgb(0 0 255 / 0.45)');
    expect(cssColor([0, 0, 1], 1)).toBe(cssColor([0, 0, 1]));
  });
});

describe('lighting', () => {
  it('lights as calibrated by default: the key light in its direction, at full strength and exposure', () => {
    expect(keyDirection(DEFAULT_LIGHTING)).toEqual(near(KEY_DIRECTION, PRECISION));
    expect(keyColor(DEFAULT_LIGHTING)).toEqual(KEY_COLOR);
    expect(exposureFactor(DEFAULT_LIGHTING)).toBe(EXPOSURE);
    expect(clampedLighting(DEFAULT_LIGHTING)).toEqual(DEFAULT_LIGHTING);
  });

  it('turns the key light to the right by its azimuth and up by its elevation, of unit length', () => {
    const right = keyDirection({ ...DEFAULT_LIGHTING, keyAzimuth: Math.PI / 2, keyElevation: 0 });
    expect(right).toEqual(near([1, 0, 0], PRECISION));
    const above = keyDirection({ ...DEFAULT_LIGHTING, keyElevation: Math.PI / 2 });
    expect(above[1]).toBeCloseTo(1, PRECISION);
    const behind = keyDirection({ ...DEFAULT_LIGHTING, keyAzimuth: Math.PI, keyElevation: 0.3 });
    expect(behind[2]).toBeLessThan(0);
    expect(length(behind)).toBeCloseTo(1, PRECISION);
  });

  it('scales the key light and doubles the exposure per stop', () => {
    expect(keyColor({ ...DEFAULT_LIGHTING, keyStrength: 0.5 })).toEqual(near(scale(KEY_COLOR, 0.5), PRECISION));
    expect(exposureFactor({ ...DEFAULT_LIGHTING, exposure: 1 })).toBeCloseTo(2 * EXPOSURE, PRECISION);
    expect(exposureFactor({ ...DEFAULT_LIGHTING, exposure: -1 })).toBeCloseTo(EXPOSURE / 2, PRECISION);
  });

  it('clamps every setting to its range and takes the default for one that is not finite', () => {
    const wild = clampedLighting({
      exposure: 100,
      keyAzimuth: Number.NaN,
      keyElevation: -10,
      keyStrength: -1,
      environment: Number.POSITIVE_INFINITY,
      shadows: false,
      ambientOcclusion: false,
    });
    expect(wild.exposure).toBe(LIGHTING_RANGES.exposure.max);
    expect(wild.keyAzimuth).toBe(DEFAULT_LIGHTING.keyAzimuth);
    expect(wild.keyElevation).toBe(LIGHTING_RANGES.keyElevation.min);
    expect(wild.keyStrength).toBe(LIGHTING_RANGES.keyStrength.min);
    expect(wild.environment).toBe(DEFAULT_LIGHTING.environment);
    expect(wild.shadows).toBe(false);
    expect(wild.ambientOcclusion).toBe(false);
    for (const range of Object.values(LIGHTING_RANGES)) {
      expect(range.min).toBeLessThan(range.max);
    }
  });

  it('turns the key light with the camera', () => {
    const identity = { right: X_AXIS, up: Y_AXIS, back: Z_AXIS };
    expect(keyLightWorld(identity, KEY_DIRECTION)).toEqual(near(KEY_DIRECTION, PRECISION));
    const basis = cameraBasis(INITIAL_POSE);
    const light = keyLightWorld(basis, KEY_DIRECTION);
    expect(dot(light, basis.back)).toBeCloseTo(KEY_DIRECTION[2], PRECISION);
    expect(length(light)).toBeCloseTo(1, PRECISION);
  });

  it('projects the scene into the shadow map with its centre in the middle', () => {
    const scene = { min: [0, 0, 0] as Vec3, max: [10, 20, 30] as Vec3 };
    const light: Vec3 = [0, 0, 1];
    const shadow = shadowProjection(light, scene, 1000);
    expect(transformPoint(shadow.textureMatrix, [5, 10, 15])).toEqual(near([0.5, 0.5, 0.5], PRECISION));
    // Points nearer to the light have smaller depth.
    const nearLight = transformPoint(shadow.textureMatrix, [5, 10, 30]);
    expect(nearLight[2]).toBeLessThan(0.5);
    // Every corner lies inside the map.
    for (const x of [0, 10]) {
      for (const y of [0, 20]) {
        for (const z of [0, 30]) {
          const p = transformPoint(shadow.textureMatrix, [x, y, z]);
          for (const c of p) {
            expect(c).toBeGreaterThanOrEqual(0);
            expect(c).toBeLessThanOrEqual(1);
          }
        }
      }
    }
    expect(shadow.texel).toBeGreaterThan(Math.hypot(10, 20, 30) / 1000);
  });
});

describe('occlusionKernel', () => {
  it('lies in the upper hemisphere, from near the centre out to the radius, the same every time', () => {
    const kernel = occlusionKernel();
    expect(kernel).toHaveLength(OCCLUSION_SAMPLES * 3);
    let last = 0;
    for (let i = 0; i < OCCLUSION_SAMPLES; i++) {
      const v: Vec3 = [kernel[i * 3] ?? 0, kernel[i * 3 + 1] ?? 0, kernel[i * 3 + 2] ?? 0];
      expect(v[2]).toBeGreaterThanOrEqual(0);
      const l = length(v);
      expect(l).toBeGreaterThan(last);
      expect(l).toBeLessThanOrEqual(1 + 1e-6);
      last = l;
    }
    expect(Array.from(occlusionKernel())).toEqual(Array.from(kernel));
  });
});

describe('edgeWidthScale', () => {
  const HEIGHT = 100;

  it('keeps the full widths for a model that fills the view, and for one zoomed in further', () => {
    expect(edgeWidthScale(EDGE_FULL_WIDTH_SHARE * HEIGHT, HEIGHT)).toBe(1);
    expect(edgeWidthScale(3 * HEIGHT, HEIGHT)).toBe(1);
  });

  it('thins the edges in proportion to the size of a smaller model', () => {
    expect(edgeWidthScale(0.75 * EDGE_FULL_WIDTH_SHARE * HEIGHT, HEIGHT)).toBeCloseTo(0.75, PRECISION);
  });

  it('thins them no further than the smallest factor, also for a model of no size', () => {
    expect(edgeWidthScale(0.01 * HEIGHT, HEIGHT)).toBe(EDGE_MIN_WIDTH_SCALE);
    expect(edgeWidthScale(0, HEIGHT)).toBe(EDGE_MIN_WIDTH_SCALE);
  });
});

/** How many times the fake context was called by a name. */
const count = (calls: readonly string[], name: string): number => calls.filter((call) => call === name).length;

/** Whether a fragment source is that of a program. */
const isOf = (fragment: string) => (source: string) => source === fragment;

/** Whether a draw call of the fake context was made with the program of a fragment source. */
const isDrawnBy = (fragment: string) => (draw: FakeDraw) => draw.fragment === fragment;

describe('Renderer', () => {
  it('asks for no status of a program in the first frame, and draws nothing but the cleared buffer then', () => {
    const fake = fakeGl({ parallel: true, complete: () => true });
    const renderer = new Renderer(fake.gl, 'full', 'light');
    const frame = cubeFrame(fake.gl);
    fake.calls.length = 0;
    drawFrame(renderer, frame);
    expect(fake.calls).not.toContain('getProgramParameter');
    expect(fake.calls).not.toContain('getShaderParameter');
    expect(fake.used).toEqual([]);
    expect(renderer.pending).toBe(true);
  });

  it('advances without drawing: the programs are asked and their delivery is told, the default framebuffer is left', () => {
    const fake = fakeGl({ parallel: true, complete: () => true });
    const renderer = new Renderer(fake.gl, 'full', 'light');
    const frame = cubeFrame(fake.gl);
    // The first draw falls back from every program: they are asked for.
    drawFrame(renderer, frame);
    fake.calls.length = 0;
    fake.drawn.length = 0;
    expect(renderer.advance()).toBe(true);
    expect(fake.calls).not.toContain('clear');
    expect(fake.calls).not.toContain('bindFramebuffer');
    expect(fake.drawn).toEqual([]);
    expect(renderer.advance()).toBe(false);
  });

  it('takes no draw while the GPU has not finished two frames, and takes one again when it has', () => {
    const fake = fakeGl({ parallel: true, complete: () => true });
    const renderer = new Renderer(fake.gl, 'full', 'light');
    const frame = cubeFrame(fake.gl);
    fake.holdFences = true;
    expect(renderer.acceptsFrame).toBe(true);
    for (let i = 0; i < FRAMES_IN_FLIGHT; i++) {
      drawFrame(renderer, frame);
    }
    expect(renderer.acceptsFrame).toBe(false);
    // A frame is finished when its fence has passed, and only then is it told so.
    renderer.advance();
    expect(renderer.acceptsFrame).toBe(false);
    fake.finishFences();
    expect(renderer.acceptsFrame).toBe(false);
    renderer.advance();
    expect(renderer.acceptsFrame).toBe(true);
    expect(fake.calls.filter((call) => call === 'deleteSync')).toHaveLength(FRAMES_IN_FLIGHT);
  });

  it('draws the background and the plain faces while the physically based shading is being compiled', () => {
    const ready = new Set([BACKGROUND_FRAGMENT, PLAIN_FRAGMENT, LINE_FRAGMENT]);
    const fake = fakeGl({ parallel: true, complete: (fragment) => ready.has(fragment) });
    const renderer = new Renderer(fake.gl, 'full', 'light');
    const frame = cubeFrame(fake.gl);
    drawFrame(renderer, frame);
    drawFrame(renderer, frame);
    expect(fake.used.some(isOf(BACKGROUND_FRAGMENT))).toBe(true);
    expect(fake.used.some(isOf(PLAIN_FRAGMENT))).toBe(true);
    expect(fake.used.some(isOf(SURFACE_FRAGMENT))).toBe(false);
    expect(renderer.pending).toBe(true);
  });

  it('shades the faces physically once the shading and the studio light are ready, with shadow and occlusion', () => {
    const fake = fakeGl({ parallel: true, complete: () => true });
    const renderer = new Renderer(fake.gl, 'full', 'light');
    const frame = cubeFrame(fake.gl);
    drawFrame(renderer, frame);
    fake.used.length = 0;
    drawFrame(renderer, frame);
    expect(fake.used.some(isOf(SURFACE_FRAGMENT))).toBe(true);
    expect(fake.used.some(isOf(PLAIN_FRAGMENT))).toBe(false);
    expect(fake.used.some(isOf(DEPTH_FRAGMENT))).toBe(true);
    expect(fake.used.some(isOf(OCCLUSION_FRAGMENT))).toBe(true);
    expect(renderer.pending).toBe(false);
  });

  it('draws the faces at the size of the frame in the frame that prefilters the studio light', () => {
    const fake = fakeGl({ parallel: true, complete: () => true });
    const renderer = new Renderer(fake.gl, 'full', 'light');
    const frame = cubeFrame(fake.gl);
    drawFrame(renderer, frame);
    fake.drawn.length = 0;
    drawFrame(renderer, frame);
    // The studio light was prefiltered in this frame, at the sizes of its own targets.
    expect(fake.drawn.some(isDrawnBy(REFLECTANCE_TABLE_FRAGMENT))).toBe(true);
    const faces = fake.drawn.filter(isDrawnBy(SURFACE_FRAGMENT));
    expect(faces.length).toBeGreaterThan(0);
    expect(faces.every((draw) => draw.viewport?.[0] === frame.width && draw.viewport[1] === frame.height)).toBe(true);
    // The frame after it, with the studio light kept, draws the faces the same way.
    fake.drawn.length = 0;
    drawFrame(renderer, frame);
    expect(fake.drawn.some(isDrawnBy(REFLECTANCE_TABLE_FRAGMENT))).toBe(false);
    expect(fake.drawn.filter(isDrawnBy(SURFACE_FRAGMENT))).toEqual(faces);
  });

  it('shades physically without the shadow while the shadow pass is being compiled', () => {
    const fake = fakeGl({ parallel: true, complete: (fragment) => fragment !== DEPTH_FRAGMENT });
    const renderer = new Renderer(fake.gl, 'full', 'light');
    const frame = cubeFrame(fake.gl);
    drawFrame(renderer, frame);
    drawFrame(renderer, frame);
    expect(fake.used.some(isOf(SURFACE_FRAGMENT))).toBe(true);
    expect(fake.used.some(isOf(DEPTH_FRAGMENT))).toBe(false);
    expect(renderer.pending).toBe(true);
  });
});

/** The programs of the studio shading: the base variant, the studio light, the shadow and the occlusion. */
const STUDIO_PROGRAMS = [
  SURFACE_FRAGMENT,
  STUDIO_FRAGMENT,
  PREFILTER_FRAGMENT,
  IRRADIANCE_FRAGMENT,
  REFLECTANCE_TABLE_FRAGMENT,
  RESAMPLE_FRAGMENT,
  DEPTH_FRAGMENT,
  OCCLUSION_FRAGMENT,
  BLUR_FRAGMENT,
];

/** How many frames a test of the rendering draws: more than the studio shading needs to be ready (two). */
const FRAMES = 4;

/**
 * A renderer of `rendering` whose programs are all compiled at once, the fragments of the programs the renderer asked
 * the status of, and its frame of the cube.
 */
function renderingRenderer(rendering: 'full' | 'basic') {
  const asked = new Set<string>();
  const fake = fakeGl({
    parallel: true,
    complete: (fragment) => {
      asked.add(fragment);
      return true;
    },
  });
  const renderer = new Renderer(fake.gl, rendering, 'light');
  return { fake, renderer, asked, frame: cubeFrame(fake.gl) };
}

describe('the rendering of the faces', () => {
  it('basic shades the faces plain and asks for no program of the studio shading, where full shades them physically', () => {
    const full = renderingRenderer('full');
    const basic = renderingRenderer('basic');
    for (let i = 0; i < FRAMES; i++) {
      drawFrame(full.renderer, full.frame);
      drawFrame(basic.renderer, basic.frame);
    }
    expect(STUDIO_PROGRAMS.every((fragment) => full.asked.has(fragment))).toBe(true);
    expect(STUDIO_PROGRAMS.some((fragment) => basic.asked.has(fragment))).toBe(false);
    expect(full.fake.used.some(isOf(SURFACE_FRAGMENT))).toBe(true);
    expect(basic.fake.used.some(isOf(PLAIN_FRAGMENT))).toBe(true);
    expect(basic.fake.used.some(isOf(SURFACE_FRAGMENT))).toBe(false);
    expect(basic.renderer.pending).toBe(false);
  });

  it('basic never prefilters the studio light, full prefilters it once', () => {
    const full = renderingRenderer('full');
    const basic = renderingRenderer('basic');
    for (let i = 0; i < FRAMES; i++) {
      drawFrame(full.renderer, full.frame);
      drawFrame(basic.renderer, basic.frame);
    }
    expect(full.fake.drawn.filter(isDrawnBy(REFLECTANCE_TABLE_FRAGMENT))).toHaveLength(1);
    for (const fragment of [STUDIO_FRAGMENT, PREFILTER_FRAGMENT, IRRADIANCE_FRAGMENT, REFLECTANCE_TABLE_FRAGMENT]) {
      expect(basic.fake.drawn.some(isDrawnBy(fragment))).toBe(false);
    }
  });

  it('releases the studio shading when it becomes basic, and prefilters the light once again when it is full again', () => {
    const { fake, renderer, frame } = renderingRenderer('full');
    for (let i = 0; i < FRAMES; i++) {
      drawFrame(renderer, frame);
    }
    fake.calls.length = 0;
    renderer.setRendering('basic');
    // The prefiltered light (three textures), the shadow map; the programs not yet released after the prefiltering.
    expect(count(fake.calls, 'deleteTexture')).toBeGreaterThanOrEqual(4);
    expect(count(fake.calls, 'deleteProgram')).toBeGreaterThan(0);
    fake.used.length = 0;
    drawFrame(renderer, frame);
    expect(fake.used.some(isOf(PLAIN_FRAGMENT))).toBe(true);
    expect(fake.used.some(isOf(SURFACE_FRAGMENT))).toBe(false);
    fake.drawn.length = 0;
    fake.used.length = 0;
    renderer.setRendering('full');
    for (let i = 0; i < FRAMES; i++) {
      drawFrame(renderer, frame);
    }
    expect(fake.drawn.filter(isDrawnBy(REFLECTANCE_TABLE_FRAGMENT))).toHaveLength(1);
    expect(fake.used.some(isOf(SURFACE_FRAGMENT))).toBe(true);
  });

  it('full draws the frame multisampled and resolves it onto the canvas, basic draws onto the canvas, one sample a pixel', () => {
    const full = renderingRenderer('full');
    const basic = renderingRenderer('basic');
    drawFrame(full.renderer, full.frame);
    drawFrame(basic.renderer, basic.frame);
    const { width, height } = full.frame;
    expect(full.fake.renderbuffers).toEqual([
      { samples: FAKE_MAX_SAMPLES, width, height },
      { samples: FAKE_MAX_SAMPLES, width, height },
      { samples: 0, width, height },
    ]);
    // The resolve and the copy onto the canvas.
    expect(count(full.fake.calls, 'blitFramebuffer')).toBe(2);
    expect(basic.fake.renderbuffers).toEqual([]);
    expect(count(basic.fake.calls, 'createRenderbuffer')).toBe(0);
    expect(count(basic.fake.calls, 'blitFramebuffer')).toBe(0);
  });

  it('releases the multisampled target when it becomes basic, and makes it again when it is full again', () => {
    const { fake, renderer, frame } = renderingRenderer('full');
    drawFrame(renderer, frame);
    fake.calls.length = 0;
    renderer.setRendering('basic');
    expect(count(fake.calls, 'deleteRenderbuffer')).toBe(3);
    expect(count(fake.calls, 'deleteFramebuffer')).toBeGreaterThanOrEqual(2);
    fake.calls.length = 0;
    drawFrame(renderer, frame);
    expect(count(fake.calls, 'createRenderbuffer')).toBe(0);
    expect(count(fake.calls, 'blitFramebuffer')).toBe(0);
    fake.renderbuffers.length = 0;
    renderer.setRendering('full');
    drawFrame(renderer, frame);
    expect(fake.renderbuffers.map((storage) => storage.samples)).toEqual([FAKE_MAX_SAMPLES, FAKE_MAX_SAMPLES, 0]);
  });

  it('keeps the multisampled target while the frame keeps its size, and makes it anew at a new size', () => {
    const { fake, renderer, frame } = renderingRenderer('full');
    drawFrame(renderer, frame);
    drawFrame(renderer, frame);
    expect(fake.renderbuffers).toHaveLength(3);
    fake.calls.length = 0;
    drawFrame(renderer, { ...frame, width: frame.width * 2 });
    expect(count(fake.calls, 'deleteRenderbuffer')).toBe(3);
    expect(fake.renderbuffers.slice(3).map((storage) => storage.width)).toEqual([
      frame.width * 2,
      frame.width * 2,
      frame.width * 2,
    ]);
  });

  it('basic shows the faces of two bodies that lie on each other in stripes, as full does', () => {
    const basic = renderingRenderer('basic');
    const frame = sheetOnCubeFrame(basic.fake.gl);
    drawFrame(basic.renderer, frame);
    basic.fake.used.length = 0;
    drawFrame(basic.renderer, frame);
    const bodies = basic.fake.used.indexOf(OVERLAP_BODIES_FRAGMENT);
    expect(bodies).toBeGreaterThanOrEqual(0);
    expect(basic.fake.used.indexOf(PLAIN_FRAGMENT)).toBeGreaterThan(bodies);
    expect(PLAIN_FRAGMENT).toContain(FACE_OVERLAP);
  });

  it('basic clears the frame to the plain background and never compiles the gradient, which full draws over it', () => {
    const full = renderingRenderer('full');
    const basic = renderingRenderer('basic');
    for (let i = 0; i < FRAMES; i++) {
      drawFrame(full.renderer, full.frame);
      drawFrame(basic.renderer, basic.frame);
    }
    const plain = [...VIEW_COLORS.light.backgroundPlain, 1];
    expect(basic.asked.has(BACKGROUND_FRAGMENT)).toBe(false);
    expect(basic.fake.drawn.some(isDrawnBy(BACKGROUND_FRAGMENT))).toBe(false);
    expect(basic.fake.clearColors).toEqual(Array.from({ length: FRAMES }, () => plain));
    // Full clears to the same colour, then draws the gradient over it in every frame once it is compiled.
    expect(full.fake.clearColors).toContainEqual(plain);
    const gradients = full.fake.drawn.filter(isDrawnBy(BACKGROUND_FRAGMENT));
    expect(gradients.length).toBeGreaterThan(0);
    expect(gradients.every((draw) => draw.viewport?.[0] === full.frame.width)).toBe(true);
  });

  it('releases the gradient when it becomes basic, and draws it again when it is full again', () => {
    const { fake, renderer, frame } = renderingRenderer('full');
    for (let i = 0; i < FRAMES; i++) {
      drawFrame(renderer, frame);
    }
    fake.calls.length = 0;
    fake.drawn.length = 0;
    renderer.setRendering('basic');
    expect(count(fake.calls, 'deleteProgram')).toBeGreaterThan(0);
    drawFrame(renderer, frame);
    expect(fake.drawn.some(isDrawnBy(BACKGROUND_FRAGMENT))).toBe(false);
    renderer.setRendering('full');
    for (let i = 0; i < FRAMES; i++) {
      drawFrame(renderer, frame);
    }
    expect(fake.drawn.some(isDrawnBy(BACKGROUND_FRAGMENT))).toBe(true);
  });
});

/**
 * The colours of a frame `renderer` draws in `theme` once its programs are ready: what it clears to first, the ends of
 * the background, the tints of the faces and the edges.
 */
function themedFrame(fake: FakeGl, renderer: Renderer, frame: FrameInput, theme: Theme) {
  for (let i = 0; i < FRAMES; i++) {
    drawFrame(renderer, frame);
  }
  renderer.setTheme(theme);
  fake.uniforms.length = 0;
  const cleared = fake.clearColors.length;
  drawFrame(renderer, frame);
  const last = (fragment: string, name: string) =>
    fake.uniforms.findLast((uniform) => uniform.name === name && uniform.fragment === fragment)?.values;
  return {
    cleared: fake.clearColors.slice(cleared),
    top: last(BACKGROUND_FRAGMENT, 'uTop'),
    bottom: last(BACKGROUND_FRAGMENT, 'uBottom'),
    tints: last(SURFACE_FRAGMENT, 'uTint'),
    edges: last(LINE_FRAGMENT, 'uColors'),
  };
}

/** `values` as the GPU holds them, in single precision. */
const single = (values: readonly (readonly number[])[]) => Array.from(new Float32Array(values.flat()));

describe('the theme of a renderer', () => {
  it.each(['light', 'dark'] as const)('%s: draws the background, the tints and the edges in its colours', (theme) => {
    const { fake, renderer, frame } = renderingRenderer('full');
    const colors = VIEW_COLORS[theme];
    const { cleared, ...drawn } = themedFrame(fake, renderer, frame, theme);
    expect(cleared).toContainEqual([...colors.backgroundPlain, 1]);
    expect(drawn).toEqual({
      top: colors.backgroundTop,
      bottom: colors.backgroundBottom,
      tints: single(colors.faceTint),
      edges: single(colors.edges),
    });
  });

  it('draws the edges of a wireframe in the colours of edges on the background', () => {
    const { fake, renderer, frame } = renderingRenderer('full');
    const { edges } = themedFrame(fake, renderer, { ...frame, style: 'wireframe' }, 'dark');
    expect(edges).toEqual(single(VIEW_COLORS.dark.bareEdges));
  });

  it('tells whether the theme changed', () => {
    const { renderer } = renderingRenderer('basic');
    expect(renderer.setTheme('light')).toBe(false);
    expect(renderer.setTheme('dark')).toBe(true);
    expect(renderer.setTheme('dark')).toBe(false);
  });
});

describe('FloatTableTexture', () => {
  it('uploads whole rows of records and rejects data of the wrong length', () => {
    const fake = fakeGl({ parallel: true, complete: () => true });
    const table = new FloatTableTexture(fake.gl, 3);
    fake.calls.length = 0;
    table.upload(new Float32Array(2 * 3 * 4), 2);
    expect(fake.calls).toContain('texImage2D');
    expect(() => {
      table.upload(new Float32Array(5), 2);
    }).toThrow(ViewerBug);
  });
});

describe('the marks of a renderer', () => {
  it('draws each style of marks once, and those that show behind the faces twice', () => {
    const fake = fakeGl({ parallel: true, complete: () => true });
    const renderer = new Renderer(fake.gl, 'full', 'light');
    const marks = new MarkBuffers(fake.gl);
    marks.upload(
      assembleMarks({
        lines: [
          {
            points: [
              [0, 0, 0],
              [1, 0, 0],
            ],
            style: { color: [0, 0, 1, 1], width: 1 },
          },
          {
            points: [
              [0, 0, 0],
              [0, 1, 0],
            ],
            style: { color: [1, 0, 0, 1], width: 1, behind: 'faint' },
          },
        ],
        points: [],
      }),
    );
    const frame = { ...cubeFrame(fake.gl), style: 'shaded' as const };
    const lineDraws = (draw: () => void): number => {
      fake.calls.length = 0;
      draw();
      return fake.calls.filter((name) => name === 'drawElements').length;
    };
    drawFrame(renderer, frame);
    const without = lineDraws(() => {
      drawFrame(renderer, frame);
    });
    const withMarks = lineDraws(() => {
      drawFrame(renderer, { ...frame, marks });
    });
    expect(withMarks - without).toBe(3);
  });
});

describe('CornerValueBuffer', () => {
  it('draws its corners with their values, and rejects values of the wrong length', () => {
    const fake = fakeGl({ parallel: true, complete: () => true });
    const faces = new VertexBuffer(fake.gl, 'corners');
    const values = new CornerValueBuffer(fake.gl, faces);
    fake.calls.length = 0;
    values.draw();
    expect(fake.calls).not.toContain('drawArrays');
    values.upload(new Float32Array(3 * CORNER_VALUES), 3);
    expect(values.count).toBe(3);
    values.draw();
    expect(fake.calls).toContain('drawArrays');
    expect(() => {
      values.upload(new Float32Array(4), 3);
    }).toThrow(ViewerBug);
  });
});

/** A write of data into a buffer, as the fake context was given it: the target, the first byte and a copy of the data. */
interface BufferWrite {
  readonly target: number;
  readonly offset: number;
  readonly data: number[];
}

/** A copy of the numbers of a float or index array given to the context; nothing for other data. */
function copyOfData(data: ArrayBufferView): number[] {
  return data instanceof Float32Array || data instanceof Uint32Array ? Array.from(data) : [];
}

/** A fake context that also keeps a copy of the data of every `bufferData` and `bufferSubData` it is given. */
function recordingGl(): { fake: ReturnType<typeof fakeGl>; gl: WebGL2RenderingContext; writes: BufferWrite[] } {
  const fake = fakeGl({ parallel: true, complete: () => true });
  const writes: BufferWrite[] = [];
  const gl = new Proxy(fake.gl, {
    get: (target, key, receiver): unknown => {
      if (key === 'bufferData') {
        return (bufferTarget: number, data: ArrayBufferView, usage: number) => {
          writes.push({ target: bufferTarget, offset: 0, data: copyOfData(data) });
          target.bufferData(bufferTarget, data, usage);
        };
      }
      if (key === 'bufferSubData') {
        return (bufferTarget: number, offset: number, data: ArrayBufferView) => {
          writes.push({ target: bufferTarget, offset, data: copyOfData(data) });
          target.bufferSubData(bufferTarget, offset, data);
        };
      }
      return Reflect.get(target, key, receiver) as unknown;
    },
  });
  return { fake, gl, writes };
}

/** Records of `segments` segments of `stride` floats, every float its own place: no two floats are equal. */
function numberedSegments(segments: number, stride: number): Float32Array<ArrayBuffer> {
  return Float32Array.from({ length: segments * stride }, (_, i) => i);
}

describe('SegmentBuffer', () => {
  const PLAIN_STRIDE = SEGMENT_VERTICES * SLOT_VERTEX_STRIDE;

  it('draws every segment as the two triangles of a quad whose four corners read its record', () => {
    const { fake, gl, writes } = recordingGl();
    const segments = new SegmentBuffer(gl);
    segments.upload(numberedSegments(3, PLAIN_STRIDE), 3);
    const vertices = writes.find((w) => w.target === gl.ARRAY_BUFFER)?.data ?? [];
    const indices = writes.find((w) => w.target === gl.ELEMENT_ARRAY_BUFFER)?.data ?? [];
    expect(vertices).toHaveLength(3 * SEGMENT_QUAD_CORNERS * PLAIN_STRIDE);
    const perSegment = QUAD_TRIANGLE_CORNERS.length;
    expect(indices).toHaveLength(3 * perSegment);
    // Each index names a vertex that holds the record of its segment, as corner `index & 3` of its quad.
    indices.forEach((index, k) => {
      const segment = Math.floor(k / perSegment);
      expect(Math.floor(index / SEGMENT_QUAD_CORNERS)).toBe(segment);
      expect(vertices.slice(index * PLAIN_STRIDE, (index + 1) * PLAIN_STRIDE)).toEqual(
        Array.from(numberedSegments(3, PLAIN_STRIDE).subarray(segment * PLAIN_STRIDE, (segment + 1) * PLAIN_STRIDE)),
      );
    });
    // The two triangles of every quad: corners 0–1–2 and 2–1–3 (bit 0 at the end, bit 1 on the left), which share the
    // diagonal from corner 1 to corner 2 and together cover the quad.
    const corners = indices.map((index) => index % SEGMENT_QUAD_CORNERS);
    expect(corners).toEqual([0, 1, 2].flatMap(() => [0, 1, 2, 2, 1, 3]));
    fake.drawn.length = 0;
    segments.draw();
    expect(fake.drawn.map((draw) => draw.count)).toEqual([3 * perSegment]);
  });

  it('draws nothing without segments', () => {
    const { fake, gl } = recordingGl();
    const segments = new SegmentBuffer(gl);
    segments.draw();
    segments.upload(new Float32Array(0), 0);
    segments.draw();
    expect(fake.drawn).toEqual([]);
  });

  it('writes a patch into every copy of the records it changes, and only there', () => {
    const { gl, writes } = recordingGl();
    const stride = STYLED_SEGMENT_STRIDE;
    const segments = new SegmentBuffer(gl, 'styled');
    segments.upload(numberedSegments(5, stride), 5);
    writes.length = 0;
    // Negative: unlike every float uploaded before.
    const changed = numberedSegments(2, stride).map((value) => -1 - value);
    segments.patch(2, changed);
    expect(writes).toHaveLength(1);
    const [write] = writes;
    expect(write?.offset).toBe(2 * SEGMENT_QUAD_CORNERS * stride * Float32Array.BYTES_PER_ELEMENT);
    const expected = [0, 1].flatMap((segment) =>
      Array.from({ length: SEGMENT_QUAD_CORNERS }, () =>
        Array.from(changed.subarray(segment * stride, (segment + 1) * stride)),
      ).flat(),
    );
    expect(write?.data).toEqual(expected);
    expect(() => {
      segments.patch(4, changed);
    }).toThrow(ViewerBug);
  });

  it('writes its indices again only for more segments than it has held', () => {
    const { gl, writes } = recordingGl();
    const segments = new SegmentBuffer(gl);
    const indexWrites = (): number => writes.filter((w) => w.target === gl.ELEMENT_ARRAY_BUFFER).length;
    segments.upload(numberedSegments(4, PLAIN_STRIDE), 4);
    segments.upload(numberedSegments(2, PLAIN_STRIDE), 2);
    segments.upload(numberedSegments(4, PLAIN_STRIDE), 4);
    expect(indexWrites()).toBe(1);
    segments.upload(numberedSegments(5, PLAIN_STRIDE), 5);
    expect(indexWrites()).toBe(2);
    expect(segments.count).toBe(5);
  });
});

/**
 * The fake context of a renderer that drew a cube in the looks of `table` until every program was ready, but for those
 * of the fragment sources `pending`, which stay in compilation; and the renderer with the frame, the calls of the fake
 * cleared.
 */
function readyRenderer(
  table: LookTable,
  pending: readonly string[] = [],
): {
  fake: ReturnType<typeof fakeGl>;
  renderer: Renderer;
  frame: FrameInput;
} {
  const fake = fakeGl({ parallel: true, complete: (fragment) => !pending.includes(fragment) });
  const renderer = new Renderer(fake.gl, 'full', 'light');
  const frame = { ...cubeFrame(fake.gl), looks: table };
  for (let i = 0; i < 3; i++) {
    drawFrame(renderer, frame);
  }
  fake.calls.length = 0;
  fake.used.length = 0;
  return { fake, renderer, frame };
}

describe('glass', () => {
  it('needs its own pass only in variants with transmission', () => {
    expect(transmits('anisotropy,transmission')).toBe(true);
    expect(transmits('anisotropy')).toBe(false);
    expect(transmits('')).toBe(false);
  });

  it('peels its layers from the back over a copy of the opaque image, then draws the nearest glass', () => {
    const { fake, renderer, frame } = readyRenderer(new LookTable([look('glass')]));
    drawFrame(renderer, frame);
    expect(fake.used).toContain(surfaceFragment('transmission'));
    expect(fake.used).toContain(FACE_DEPTH_FRAGMENT);
    expect(count(fake.calls, 'copyTexSubImage2D')).toBe(1);
    // Each peeled layer starts from a copy of the image behind it; the multisampled frame is resolved once for the copy
    // of the opaque image and twice onto the canvas at its end.
    expect(count(fake.calls, 'blitFramebuffer')).toBe(GLASS_LAYERS + 3);
    // The opaque image is copied from the resolved frame: a multisampled framebuffer cannot be copied from.
    expect(fake.calls.indexOf('blitFramebuffer')).toBeLessThan(fake.calls.indexOf('copyTexSubImage2D'));
    // A clear glass reads the image behind sharp: no mip levels are made.
    expect(count(fake.calls, 'generateMipmap')).toBe(0);
  });

  it('makes the mip levels of the image behind a rough glass for every layer', () => {
    const { fake, renderer, frame } = readyRenderer(new LookTable([look('glassFrosted')]));
    drawFrame(renderer, frame);
    expect(count(fake.calls, 'generateMipmap')).toBe(GLASS_LAYERS + 1);
  });

  it('is not drawn in passes of its own without a look that transmits light', () => {
    const { fake, renderer, frame } = readyRenderer(new LookTable([]));
    drawFrame(renderer, frame);
    // Only the two copies that resolve the multisampled frame onto the canvas.
    expect(count(fake.calls, 'blitFramebuffer')).toBe(2);
    expect(fake.calls).not.toContain('copyTexSubImage2D');
  });
});

describe('faces of different bodies that lie on each other', () => {
  const zebra: FaceAnalysis = {
    kind: 'zebra',
    mode: 'view',
    light: [0, 0, 1],
    stripes: 8,
    width: 0.5,
    turned: false,
    normals: new Map(),
  };

  it('are not looked for among the faces of one body', () => {
    const { fake, renderer, frame } = readyRenderer(new LookTable([]));
    drawFrame(renderer, frame);
    expect(fake.used).toContain(SURFACE_FRAGMENT);
    expect(fake.used).not.toContain(OVERLAP_NEAREST_FRAGMENT);
    expect(fake.used).not.toContain(OVERLAP_BODIES_FRAGMENT);
    expect(fake.calls).not.toContain('blendEquation');
  });

  it('are found in two passes before the faces of two bodies are shaded, at the size of the frame', () => {
    const { fake, renderer } = readyRenderer(new LookTable([]));
    const frame = sheetOnCubeFrame(fake.gl);
    fake.drawn.length = 0;
    drawFrame(renderer, frame);
    const nearest = fake.used.indexOf(OVERLAP_NEAREST_FRAGMENT);
    const bodies = fake.used.indexOf(OVERLAP_BODIES_FRAGMENT);
    expect(nearest).toBeGreaterThanOrEqual(0);
    expect(bodies).toBeGreaterThan(nearest);
    expect(fake.used.indexOf(SURFACE_FRAGMENT)).toBeGreaterThan(bodies);
    // The pass of the bodies keeps the largest number and the largest negative by blending, and switches it back.
    expect(count(fake.calls, 'blendEquation')).toBe(2);
    for (const fragment of [OVERLAP_NEAREST_FRAGMENT, OVERLAP_BODIES_FRAGMENT]) {
      const draws = fake.drawn.filter(isDrawnBy(fragment));
      expect(draws).toHaveLength(1);
      expect(draws[0]?.viewport).toEqual([frame.width, frame.height]);
    }
  });

  it('are found for an analysis too', () => {
    const { fake, renderer } = readyRenderer(new LookTable([]));
    const frame = { ...sheetOnCubeFrame(fake.gl), analysis: zebra };
    // The variant of the analysis is compiled when it is first shown.
    for (let i = 0; i < 3; i++) {
      drawFrame(renderer, frame);
    }
    fake.used.length = 0;
    drawFrame(renderer, frame);
    expect(fake.used).toContain(analysisFragment('zebra'));
    expect(fake.used).toContain(OVERLAP_NEAREST_FRAGMENT);
    expect(fake.used).toContain(OVERLAP_BODIES_FRAGMENT);
    expect(fake.used).not.toContain(SURFACE_FRAGMENT);
  });

  it('are drawn as the depth test leaves them while a pass is being compiled', () => {
    const { fake, renderer } = readyRenderer(new LookTable([]), [OVERLAP_BODIES_FRAGMENT]);
    drawFrame(renderer, sheetOnCubeFrame(fake.gl));
    expect(fake.used).toContain(SURFACE_FRAGMENT);
    expect(fake.used).not.toContain(OVERLAP_NEAREST_FRAGMENT);
    expect(fake.calls).not.toContain('blendEquation');
    expect(renderer.pending).toBe(true);
  });

  it('take the place of glass in no pass: the glass of two bodies is peeled as that of one', () => {
    const { fake, renderer, frame } = readyRenderer(new LookTable([look('glass')]));
    drawFrame(renderer, { ...sheetOnCubeFrame(fake.gl), looks: frame.looks });
    expect(fake.used).toContain(OVERLAP_NEAREST_FRAGMENT);
    // The layers of one glass, the resolve for the copy of the opaque image and the two at the end of the frame.
    expect(count(fake.calls, 'blitFramebuffer')).toBe(GLASS_LAYERS + 3);
  });

  it('show both bodies in stripes of whole device pixels', () => {
    expect(FACE_OVERLAP).toContain(`const float OVERLAP_SHADE = ${OVERLAP_SHADE};`);
    expect(OVERLAP_SHADE).toBeGreaterThan(0);
    expect(OVERLAP_SHADE).toBeLessThan(1);
    expect(Number.isInteger(OVERLAP_STRIPE_PIXELS)).toBe(true);
    // Below every number of a body and below the negative of every one, exactly in a 16-bit float.
    expect(NO_BODIES[0]).toBeLessThan(CAP_NUMBER);
    expect(NO_BODIES[1]).toBe(-(BODY_NUMBERS + 1));
    expect(Math.log2(-NO_BODIES[1]) % 1).toBe(0);
  });
});

describe('the caps of a section', () => {
  const section = { normal: [1, 0, 0] as const, offset: 5 };

  it('are moved to the plane of the section, marked in the stencil, shaded or in an analysis', () => {
    const fake = fakeGl({ parallel: true, complete: () => true });
    const renderer = new Renderer(fake.gl, 'full', 'light');
    const frame = cubeFrame(fake.gl);
    for (let i = 0; i < 3; i++) {
      drawFrame(renderer, frame);
    }
    fake.used.length = 0;
    fake.calls.length = 0;
    drawFrame(renderer, frame);
    expect(fake.used).not.toContain(SECTION_DEPTH_FRAGMENT);
    expect(fake.calls).not.toContain('stencilFunc');
    drawFrame(renderer, { ...frame, section });
    expect(fake.used).toContain(SECTION_DEPTH_FRAGMENT);
    expect(fake.used).toContain(FACE_DEPTH_FRAGMENT);
    expect(fake.calls).toContain('stencilFunc');
    const zebra: FaceAnalysis = {
      kind: 'zebra',
      mode: 'view',
      light: [0, 0, 1],
      stripes: 8,
      width: 0.5,
      turned: false,
      normals: new Map(),
    };
    drawFrame(renderer, { ...frame, section, analysis: zebra });
    fake.used.length = 0;
    drawFrame(renderer, { ...frame, section, analysis: zebra });
    expect(fake.used).toContain(SECTION_DEPTH_FRAGMENT);
  });
});

describe('the lighting of a renderer', () => {
  it('leaves out the shadow and the occlusion when they are off, and compiles nothing for any setting', () => {
    const fake = fakeGl({ parallel: true, complete: () => true });
    const renderer = new Renderer(fake.gl, 'full', 'light');
    const frame = cubeFrame(fake.gl);
    for (let i = 0; i < 3; i++) {
      drawFrame(renderer, frame);
    }
    fake.calls.length = 0;
    fake.used.length = 0;
    const dark = {
      ...DEFAULT_LIGHTING,
      exposure: -1,
      keyAzimuth: 1,
      keyElevation: 0.2,
      keyStrength: 0.5,
      environment: 0.3,
      shadows: false,
      ambientOcclusion: false,
    };
    drawFrame(renderer, { ...frame, lighting: dark });
    expect(fake.used).toContain(SURFACE_FRAGMENT);
    expect(fake.used).not.toContain(DEPTH_FRAGMENT);
    expect(fake.used).not.toContain(OCCLUSION_FRAGMENT);
    expect(fake.calls).not.toContain('createProgram');
    expect(fake.calls).not.toContain('compileShader');
    drawFrame(renderer, frame);
    expect(fake.used).toContain(DEPTH_FRAGMENT);
    expect(fake.used).toContain(OCCLUSION_FRAGMENT);
  });
});

describe('the looks of a renderer', () => {
  it('uploads only the look table when a continuous setting of a look changes, and compiles nothing', () => {
    const fake = fakeGl({ parallel: true, complete: () => true });
    const renderer = new Renderer(fake.gl, 'full', 'light');
    const frame = { ...cubeFrame(fake.gl), looks: new LookTable([look('aluBrushed', { roughness: 0.2 })]) };
    for (let i = 0; i < 3; i++) {
      drawFrame(renderer, frame);
    }
    fake.calls.length = 0;
    drawFrame(renderer, { ...frame, looks: new LookTable([look('aluBrushed', { roughness: 0.6, scale: 2 })]) });
    expect(count(fake.calls, 'texImage2D')).toBe(1);
    expect(fake.calls).not.toContain('createProgram');
    expect(fake.calls).not.toContain('compileShader');
  });
});
