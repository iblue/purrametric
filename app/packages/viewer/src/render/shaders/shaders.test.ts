import { describe, expect, it } from 'vitest';

import { analysisFragment, analysisVertex } from './analysis';
import { glslColor, glslRamp } from './common';
import { featureDefines } from './looks';
import { LINE_VERTEX, lineVertex, STYLED_LINE_VERTEX } from './line';
import { faceVertex, surfaceFragment, SURFACE_FRAGMENT, SURFACE_VERTEX } from './surface';

describe('featureDefines', () => {
  it('defines one name per feature of a key, and nothing for the base variant', () => {
    expect(featureDefines('clearcoat,grain')).toBe('#define LOOK_CLEARCOAT\n#define LOOK_GRAIN\n');
    expect(featureDefines('')).toBe('');
  });
});

describe('surfaceFragment', () => {
  it('compiles the features of its key into the variant, after the version line', () => {
    const variant = surfaceFragment('brushed,transmission');
    expect(variant.startsWith('#version 300 es\n')).toBe(true);
    expect(variant).toContain('#define LOOK_BRUSHED\n');
    expect(variant).toContain('#define LOOK_TRANSMISSION\n');
    expect(SURFACE_FRAGMENT).not.toContain('#define LOOK_');
  });
});

describe('faceVertex', () => {
  it('hands on the values of a face analysis only where asked', () => {
    expect(faceVertex(true)).toContain('in vec3 aValues');
    expect(SURFACE_VERTEX).not.toContain('aValues');
    expect(SURFACE_VERTEX).toContain('invariant gl_Position');
  });
});

describe('glslColor and glslRamp', () => {
  it('write a colour and a ramp of colours with a step between each two', () => {
    expect(glslColor([0, 0.5, 1])).toBe('vec3(0.0000, 0.5000, 1.0000)');
    const ramp = glslRamp('heat', [
      [0, 0, 0],
      [1, 0, 0],
      [1, 1, 1],
    ]);
    expect(ramp).toContain('vec3 heat(float t)');
    expect(ramp).toContain('const vec3 STOPS[3]');
    expect(ramp).toContain('* 2.0;');
    expect(ramp).toContain('min(int(s), 1)');
  });
});

describe('the shaders of the analyses', () => {
  it('draw contour lines over the look or bands, and the sides without a setting', () => {
    const contours = analysisFragment('contours');
    expect(contours).toContain('pulseCover');
    expect(contours).toContain('averageFloor');
    expect(contours).toContain('uLeastRise');
    expect(analysisFragment('zebra')).toContain('pulseCover');
    expect(analysisFragment('sides')).not.toContain('pulseCover');
    expect(analysisVertex('contours')).not.toContain('aValues');
    expect(analysisVertex('sides')).not.toContain('aValues');
  });

  it('give each kind its colouring, and only curvature maps and the strain tint the values of the corners', () => {
    expect(analysisVertex('curvature')).toContain('aValues');
    expect(analysisVertex('zebra')).not.toContain('aValues');
    expect(analysisFragment('zebra')).toContain('uStripes');
    expect(analysisFragment('draft')).toContain('uPull');
    expect(analysisFragment('curvature')).toContain('in vec3 vValues');
    expect(analysisFragment('draft')).not.toContain('uStripes');
    expect(analysisVertex('strain')).toContain('aValues');
    expect(analysisFragment('strain')).toContain('uLargest');
    expect(analysisFragment('strain')).toContain('in vec3 vValues');
  });
});

describe('lineVertex', () => {
  it('takes the colour and the width of a segment from its record only in the variant with an own style', () => {
    expect(lineVertex(true)).toBe(STYLED_LINE_VERTEX);
    expect(STYLED_LINE_VERTEX).toContain('in vec4 aColor');
    expect(STYLED_LINE_VERTEX).toContain('in float aWidth');
    expect(LINE_VERTEX).not.toContain('aColor');
    expect(LINE_VERTEX).not.toContain('aWidth');
    expect(LINE_VERTEX).toContain('float width = uWidths[code] * uPixelRatio;');
  });

  it('draws a segment of its own style without alpha nowhere, and scales the style of all of them', () => {
    expect(STYLED_LINE_VERTEX).toContain('aColor.a <= 0.0');
    expect(STYLED_LINE_VERTEX).toContain('uStyleScale.x');
    expect(STYLED_LINE_VERTEX).toContain('uStyleScale.y');
  });
});
