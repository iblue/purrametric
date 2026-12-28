// Tests of the helix page: what its field takes, when a helix is complete, how a new one starts, where it is placed,
// how the page shows its size and its taper, and its names.
import { composeView, EMPTY_VIEW, type HelixSize } from '@purrametric/protocol';
import { change, mesh } from '@purrametric/protocol/testing';
import { type AppState, createApp, memoryFonts, memoryLibrary } from '@purrametric/store';
import { ScriptedTransport } from '@purrametric/kernel-client/testing';
import { describe, expect, it } from 'vitest';

import {
  DEFAULT_HELIX_PITCH,
  DEFAULT_HELIX_REVOLUTIONS,
  DEFAULT_HELIX_START_ANGLE,
  DEFAULT_HELIX_TAPER_ANGLE,
  HELIX_FEATURE,
  helixComplete,
  isCircle,
  newHelix,
  taperOf,
  withSizeType,
  withTaper,
} from './helix-feature';
import { FEATURES, placementCommands, SPEC_NAMES, SPEC_NUMBERS } from './registry';

const FACE = 1;
const BODY = 9;
const LINE_EDGE = 4;
const CIRCLE_EDGE = 5;
const LINE = 7;
const CIRCLE = 8;
const SKETCH = 20;

/**
 * The state of an app whose main view has a face with a straight edge and a circular one, and a sketch with a line and
 * a circle.
 */
function stateWithCircles(): AppState {
  const initial = createApp({
    transport: new ScriptedTransport(() => ({ kind: 'transport', failure: 'unreachable' })),
    storage: null,
    library: memoryLibrary(() => 0),
    fonts: memoryFonts(),
    now: () => 0,
    specNames: SPEC_NAMES,
    specNumbers: SPEC_NUMBERS,
    earlier: null,
  }).store.getState();
  const empty = new Float32Array(0);
  const face = mesh(FACE, BODY, [LINE_EDGE, CIRCLE_EDGE]);
  const edges = face.edges.map((edge) => (edge.edge === CIRCLE_EDGE ? { ...edge, curve: 'circle' as const } : edge));
  const frame = { origin: [0, 0, 0], x: [1, 0, 0], y: [0, 1, 0], z: [0, 0, 1] } as const;
  const main = composeView(
    EMPTY_VIEW,
    change({
      reset: true,
      bodies: [{ name: BODY, solid: true, faces: [FACE] }],
      faces: [{ ...face, edges }],
      sketches: [
        {
          feature: SKETCH,
          regionGaps: [],
          pieces: [],
          frame,
          points: [],
          curves: [
            { entity: LINE, curve: 'line', polylines: [empty], middle: [0, 0, 0] },
            { entity: CIRCLE, curve: 'circle', polylines: [empty], middle: [0, 0, 0] },
          ],
          regions: [],
        },
      ],
    }),
  );
  return { ...initial, views: { ...initial.views, Main: main } };
}

const STATE = stateWithCircles();

/** The one field of a helix's page. */
function circleField() {
  const [field] = HELIX_FEATURE.fields(newHelix());
  if (field === undefined) {
    throw new Error('a helix has the field of its circle');
  }
  return field;
}

describe('newHelix', () => {
  it('starts by its pitch and revolutions, right-handed, from the x axis, along the normal and without a taper', () => {
    expect(newHelix()).toEqual({
      type: 'helix',
      circle: null,
      size: { type: 'pitchRevolutions', pitch: DEFAULT_HELIX_PITCH, revolutions: DEFAULT_HELIX_REVOLUTIONS },
      taper: 0,
      leftHanded: false,
      startAngle: DEFAULT_HELIX_START_ANGLE,
      reverse: false,
    });
  });

  it('starts on the curve of a sketch or the edge it is placed on, else awaits its circle', () => {
    expect(newHelix({ kind: 'sketchCurve', name: CIRCLE }).circle).toBe(CIRCLE);
    expect(newHelix({ kind: 'edge', name: CIRCLE_EDGE }).circle).toBe(CIRCLE_EDGE);
    expect(newHelix({ kind: 'face', name: FACE }).circle).toBeNull();
    expect(newHelix({ kind: 'origin' }).circle).toBeNull();
  });
});

describe('helixComplete', () => {
  it('is complete once its circle is picked', () => {
    expect(helixComplete(newHelix())).toBe(false);
    expect(helixComplete(newHelix({ kind: 'edge', name: CIRCLE_EDGE }))).toBe(true);
  });
});

describe('the field of the circle', () => {
  it('takes a curve of a sketch or an edge, replaces it with the next and refuses anything else', () => {
    const field = circleField();
    expect(field.kinds).toEqual(['sketchCurve', 'edge']);
    const picked = field.pick(newHelix(), { kind: 'sketchCurve', name: CIRCLE }, STATE);
    expect(picked?.circle).toBe(CIRCLE);
    // Whether the object is a circle is the kernel's decision: a line is taken too.
    expect(picked === null ? null : field.pick(picked, { kind: 'edge', name: LINE_EDGE }, STATE)?.circle).toBe(
      LINE_EDGE,
    );
    expect(field.pick(newHelix(), { kind: 'face', name: FACE }, STATE)).toBeNull();
    expect(field.pick(newHelix(), { kind: 'curve', name: 30 }, STATE)).toBeNull();
    expect(picked === null ? [] : field.items(picked)).toEqual([{ kind: 'name', name: CIRCLE }]);
  });

  it('lets go of its circle when it is removed or picked again', () => {
    const field = circleField();
    const picked = newHelix({ kind: 'sketchCurve', name: CIRCLE });
    expect(field.remove(picked, { kind: 'name', name: CIRCLE }).circle).toBeNull();
    expect(field.pick(picked, { kind: 'sketchCurve', name: CIRCLE }, STATE)?.circle).toBeNull();
    expect(field.items(newHelix())).toEqual([]);
  });

  it('renames its circle, and is unchanged without one', () => {
    const field = circleField();
    expect(field.renamed(newHelix({ kind: 'edge', name: CIRCLE_EDGE }), (name) => name + 100).circle).toBe(
      CIRCLE_EDGE + 100,
    );
    expect(field.renamed(newHelix(), (name) => name + 100)).toEqual(newHelix());
    expect(SPEC_NAMES.names(newHelix({ kind: 'edge', name: CIRCLE_EDGE }))).toEqual([CIRCLE_EDGE]);
  });
});

describe('placement', () => {
  it('places a helix on the circle of a sketch or the circular edge the context menu was opened on, only there', () => {
    expect(isCircle(STATE, CIRCLE)).toBe(true);
    expect(isCircle(STATE, LINE)).toBe(false);
    expect(HELIX_FEATURE.placement?.spec(STATE, { kind: 'sketchCurve', name: CIRCLE })?.circle).toBe(CIRCLE);
    expect(HELIX_FEATURE.placement?.spec(STATE, { kind: 'edge', name: CIRCLE_EDGE })?.circle).toBe(CIRCLE_EDGE);
    expect(HELIX_FEATURE.placement?.spec(STATE, { kind: 'sketchCurve', name: LINE })).toBeNull();
    expect(HELIX_FEATURE.placement?.spec(STATE, { kind: 'edge', name: LINE_EDGE })).toBeNull();
    expect(HELIX_FEATURE.placement?.spec(STATE, { kind: 'face', name: FACE })).toBeNull();
    expect(placementCommands(STATE, { kind: 'sketchCurve', name: CIRCLE })).toContain('helix');
    expect(placementCommands(STATE, { kind: 'sketchCurve', name: LINE })).not.toContain('helix');
  });
});

describe('the taper', () => {
  it('is none for no angle, outward for a positive one and inward for a negative one', () => {
    expect(taperOf(newHelix())).toBeNull();
    expect(taperOf({ ...newHelix(), taper: 0.2 })).toEqual({ angle: 0.2, outward: true });
    expect(taperOf({ ...newHelix(), taper: -0.2 })).toEqual({ angle: 0.2, outward: false });
  });

  it('goes on the wire signed: positive outward, negative inward, 0 for none', () => {
    expect(withTaper(newHelix(), { angle: 0.2, outward: true }).taper).toBe(0.2);
    expect(withTaper(newHelix(), { angle: 0.2, outward: false }).taper).toBe(-0.2);
    expect(withTaper({ ...newHelix(), taper: 0.2 }, null).taper).toBe(0);
    for (const taper of [0.3, -0.3]) {
      const spec = { ...newHelix(), taper };
      expect(withTaper(spec, taperOf(spec))).toEqual(spec);
    }
  });

  it('starts outward at its default angle, a positive acute angle', () => {
    expect(DEFAULT_HELIX_TAPER_ANGLE).toBeGreaterThan(0);
    expect(DEFAULT_HELIX_TAPER_ANGLE).toBeLessThan(Math.PI / 2);
  });
});

describe('withSizeType', () => {
  it('keeps the helix when the way of sizing it changes: the third value follows from the two', () => {
    const byPitch: HelixSize = { type: 'pitchRevolutions', pitch: 4, revolutions: 2.5 };
    const byHeight = withSizeType(byPitch, 'heightRevolutions');
    expect(byHeight).toEqual({ type: 'heightRevolutions', height: 10, revolutions: 2.5 });
    const byHeightAndPitch = withSizeType(byHeight, 'heightPitch');
    expect(byHeightAndPitch).toEqual({ type: 'heightPitch', height: 10, pitch: 4 });
    expect(withSizeType(byHeightAndPitch, 'pitchRevolutions')).toEqual(byPitch);
    expect(withSizeType(byPitch, 'pitchRevolutions')).toEqual(byPitch);
  });
});

describe('the registry', () => {
  it('holds the helix with its commands to make, hide and show one', () => {
    expect(FEATURES.helix).toBe(HELIX_FEATURE);
    expect(HELIX_FEATURE.commands.map((command) => command.id)).toEqual(['helix', 'hideCurve', 'showCurve']);
    expect(HELIX_FEATURE.treeMenu).toEqual(['hideCurve', 'showCurve']);
  });
});
