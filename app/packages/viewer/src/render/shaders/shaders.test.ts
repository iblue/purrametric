import { describe, expect, it } from 'vitest';

import { analysisFragment, analysisVertex } from './analysis';
import { featureDefines } from './looks';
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

describe('the shaders of the analyses', () => {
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
