import { describe, expect, it } from 'vitest';

import { look } from '../testing/looks';

import { near } from '../testing/matchers';
import type { Vec3 } from '../api';
import { cameraBasis, INITIAL_POSE } from '../camera/camera';
import { transformPoint } from '../testing/transform';
import { dot, length, X_AXIS, Y_AXIS, Z_AXIS } from '../math/vec3';
import { occlusionKernel } from './ambient-occlusion';
import { KEY_DIRECTION, keyLightWorld, shadowProjection } from './lighting';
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
} from './palette';
import { drawsTriangleSides, Renderer } from './renderer';
import { BACKGROUND_FRAGMENT } from './shaders/flat';
import { LINE_FRAGMENT } from './shaders/line';
import { OCCLUSION_FRAGMENT, OCCLUSION_SAMPLES } from './shaders/occlusion';
import {
  DEPTH_FRAGMENT,
  GLASS_DEPTH_FRAGMENT,
  PLAIN_FRAGMENT,
  SURFACE_FRAGMENT,
  surfaceFragment,
} from './shaders/surface';
import { transmits } from './face-shading';
import { LookTable } from './looks';
import { CornerValueBuffer, FloatTableTexture, VertexBuffer } from './gpu-buffers';
import { CORNER_VALUES } from '../scene/corner-values';
import { MarkBuffers } from './mark-buffers';
import { assembleMarks } from '../scene/marks';
import { ViewerBug } from '../bug';
import { fakeGl } from '../testing/fake-gl';
import { cubeFrame } from '../testing/frames';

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
    const [plain, ...emphasized] = edgeWidths('shaded');
    expect(plain).toBe(0);
    expect(emphasized).toEqual(EDGE_WIDTHS.slice(1));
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
        [1, 0, 0],
        [0, 1, 0],
        [0, 0, 1],
      ]),
    ).toEqual([
      [0, 0, 0, 1],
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
  it('turns the key light with the camera', () => {
    const identity = { right: X_AXIS, up: Y_AXIS, back: Z_AXIS };
    expect(keyLightWorld(identity)).toEqual(near(KEY_DIRECTION, PRECISION));
    const basis = cameraBasis(INITIAL_POSE);
    const light = keyLightWorld(basis);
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

/** Whether a fragment source is that of a program. */
const isOf = (fragment: string) => (source: string) => source === fragment;

describe('Renderer', () => {
  it('asks for no status of a program in the first frame, and draws nothing but the cleared buffer then', () => {
    const fake = fakeGl({ parallel: true, complete: () => true });
    const renderer = new Renderer(fake.gl);
    const frame = cubeFrame(fake.gl);
    fake.calls.length = 0;
    renderer.draw(frame);
    expect(fake.calls).not.toContain('getProgramParameter');
    expect(fake.calls).not.toContain('getShaderParameter');
    expect(fake.used).toEqual([]);
    expect(renderer.pending).toBe(true);
  });

  it('draws the background and the plain faces while the physically based shading is being compiled', () => {
    const ready = new Set([BACKGROUND_FRAGMENT, PLAIN_FRAGMENT, LINE_FRAGMENT]);
    const fake = fakeGl({ parallel: true, complete: (fragment) => ready.has(fragment) });
    const renderer = new Renderer(fake.gl);
    const frame = cubeFrame(fake.gl);
    renderer.draw(frame);
    renderer.draw(frame);
    expect(fake.used.some(isOf(BACKGROUND_FRAGMENT))).toBe(true);
    expect(fake.used.some(isOf(PLAIN_FRAGMENT))).toBe(true);
    expect(fake.used.some(isOf(SURFACE_FRAGMENT))).toBe(false);
    expect(renderer.pending).toBe(true);
  });

  it('shades the faces physically once the shading and the studio light are ready, with shadow and occlusion', () => {
    const fake = fakeGl({ parallel: true, complete: () => true });
    const renderer = new Renderer(fake.gl);
    const frame = cubeFrame(fake.gl);
    renderer.draw(frame);
    fake.used.length = 0;
    renderer.draw(frame);
    expect(fake.used.some(isOf(SURFACE_FRAGMENT))).toBe(true);
    expect(fake.used.some(isOf(PLAIN_FRAGMENT))).toBe(false);
    expect(fake.used.some(isOf(DEPTH_FRAGMENT))).toBe(true);
    expect(fake.used.some(isOf(OCCLUSION_FRAGMENT))).toBe(true);
    expect(renderer.pending).toBe(false);
  });

  it('shades physically without the shadow while the shadow pass is being compiled', () => {
    const fake = fakeGl({ parallel: true, complete: (fragment) => fragment !== DEPTH_FRAGMENT });
    const renderer = new Renderer(fake.gl);
    const frame = cubeFrame(fake.gl);
    renderer.draw(frame);
    renderer.draw(frame);
    expect(fake.used.some(isOf(SURFACE_FRAGMENT))).toBe(true);
    expect(fake.used.some(isOf(DEPTH_FRAGMENT))).toBe(false);
    expect(renderer.pending).toBe(true);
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
    const renderer = new Renderer(fake.gl);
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
      return fake.calls.filter((name) => name === 'drawArraysInstanced').length;
    };
    renderer.draw(frame);
    const without = lineDraws(() => {
      renderer.draw(frame);
    });
    const withMarks = lineDraws(() => {
      renderer.draw({ ...frame, marks });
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

describe('glass', () => {
  it('needs its own pass only in variants with transmission', () => {
    expect(transmits('anisotropy,transmission')).toBe(true);
    expect(transmits('anisotropy')).toBe(false);
    expect(transmits('')).toBe(false);
  });

  it('is drawn over a copy of the opaque image once the variant with transmission is ready', () => {
    const fake = fakeGl({ parallel: true, complete: () => true });
    const renderer = new Renderer(fake.gl);
    const frame = { ...cubeFrame(fake.gl), looks: new LookTable([look('glass')]) };
    for (let i = 0; i < 3; i++) {
      renderer.draw(frame);
    }
    fake.calls.length = 0;
    fake.used.length = 0;
    renderer.draw(frame);
    expect(fake.used).toContain(surfaceFragment('transmission'));
    expect(fake.used).toContain(GLASS_DEPTH_FRAGMENT);
    expect(fake.calls).toContain('copyTexSubImage2D');
  });
});
