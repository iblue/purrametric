// Tests of the extrusion of the regions of a Surface Sketch: it goes along the normals of the Faces by a depth, so its
// parameters hold nothing that needs the plane of a sketch, whether it starts on such regions or they are picked.
import { describe, expect, it } from 'vitest';

import { newExtrude, onFaces, onSurfaceSketch } from './extrude-feature';
import { FEATURES } from './registry';
import { PLANAR_REGION, stateWithSketches, SURFACE_REGION } from './testing';

describe('the extrusion of the regions of a Surface Sketch', () => {
  it('is one whose profile holds a region of a Surface Sketch', () => {
    const state = stateWithSketches([]);
    const spec = newExtrude(state, 'solid');
    expect(onSurfaceSketch({ ...spec, profile: [SURFACE_REGION] }, state)).toBe(true);
    expect(onSurfaceSketch({ ...spec, profile: [PLANAR_REGION] }, state)).toBe(false);
    expect(onSurfaceSketch({ ...spec, profile: [] }, state)).toBe(false);
  });

  it('goes one side by the length it has, from the sketch, without drafts and a direction, as a solid', () => {
    const state = stateWithSketches([]);
    const planar = newExtrude(state, 'surface');
    const elaborate = {
      ...planar,
      profile: [SURFACE_REGION],
      extent: {
        type: 'twoSides' as const,
        first: { type: 'blind' as const, length: 3 },
        second: { type: 'blind' as const, length: 4 },
      },
      start: { type: 'offset' as const, distance: 2 },
      draft: { angle: 0.1, outward: true },
      secondDraft: { angle: 0.1, outward: true },
      direction: { type: 'on' as const, reference: 5 },
    };
    const along = onFaces(elaborate, state);
    expect(along.extent).toEqual({ type: 'oneSide', end: { type: 'blind', length: 3 } });
    expect(along.start).toEqual(newExtrude(state, 'solid').start);
    expect([along.draft, along.secondDraft, along.direction]).toEqual([null, null, null]);
    expect(along.result.type).toBe('solid');
    expect(along.profile).toEqual([SURFACE_REGION]);
  });

  it('starts so on a selected region of a Surface Sketch, and becomes so when one is picked', () => {
    const selected = newExtrude(stateWithSketches([SURFACE_REGION]), 'surface');
    expect(selected.profile).toEqual([SURFACE_REGION]);
    expect(selected.result.type).toBe('solid');
    const state = stateWithSketches([]);
    const drafted = { ...newExtrude(state, 'solid'), draft: { angle: 0.1, outward: true } };
    const [profile] = FEATURES.extrude.fields(drafted);
    const picked = profile?.pick(drafted, { kind: 'region', name: SURFACE_REGION }, state);
    expect(picked?.draft).toBeNull();
    expect(picked?.profile).toEqual([SURFACE_REGION]);
    // A region of a sketch in a plane keeps the options.
    const planar = profile?.pick(drafted, { kind: 'region', name: PLANAR_REGION }, state);
    expect(planar?.draft).toEqual({ angle: 0.1, outward: true });
  });
});
