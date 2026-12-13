// Tests of the hole page: the parameters of a new hole, its head, end and thread as their kinds change, when it is
// complete, its lengths for the marks of the 3D view, its fields, and the faces its thread lies on in the preview.
import { ScriptedTransport } from '@purrametric/kernel-client/testing';
import { composeView, EMPTY_VIEW, type FeatureParameter } from '@purrametric/protocol';
import { change, mesh } from '@purrametric/protocol/testing';
import { type AppState, createApp, memoryFonts, memoryLibrary } from '@purrametric/store';
import { describe, expect, it } from 'vitest';

import type { PickedObject, SpecOf } from './feature-module';
import {
  complete,
  COUNTERBORE_DEPTH_PER_BORE,
  COUNTERBORE_DIAMETER_PER_BORE,
  COUNTERSINK_DIAMETER_PER_BORE,
  DEFAULT_COUNTERSINK_ANGLE,
  DEFAULT_HOLE_DEPTH,
  DEFAULT_HOLE_DIAMETER,
  DEFAULT_TIP_ANGLE,
  endOfKind,
  HOLE_FEATURE,
  HOLE_MEASURES,
  headOfKind,
  newHole,
  newThread,
  previewedThreadFaces,
  threadExtentOfKind,
  withThreadNumbers,
} from './hole-feature';
import { FEATURE_COMMANDS, SPEC_NAMES, SPEC_NUMBERS } from './registry';

type HoleSpec = SpecOf<'hole'>;

const POINT = 3;
const OTHER_POINT = 4;
const FACE = 13;
const BODY = 14;
const HOLE = 20;

/** A blind plain hole at a point into body 14, without a thread. */
const HOLE_SPEC: HoleSpec = {
  type: 'hole',
  locations: [POINT],
  shape: { diameter: 5, head: { type: 'plain' }, tipAngle: DEFAULT_TIP_ANGLE },
  start: 'part',
  end: { type: 'blind', depth: 10 },
  flip: false,
  scope: [BODY],
  thread: null,
};

/** An M6 thread over the full length. */
const M6 = { majorDiameter: 6, pitch: 1, extent: { type: 'full' }, designation: null } as const;

/** The state of an app whose main view has body 14 with face 13. */
function stateWithBody(): AppState {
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
  const main = composeView(
    EMPTY_VIEW,
    change({ reset: true, bodies: [{ name: BODY, solid: true, faces: [FACE] }], faces: [mesh(FACE, BODY)] }),
  );
  return { ...initial, views: { ...initial.views, Main: main } };
}

/** The parameters after `hit` was picked into the field `id`, or none if the field refuses it. */
function picked(spec: HoleSpec, id: string, hit: PickedObject): HoleSpec | null {
  const field = HOLE_FEATURE.fields(spec).find((candidate) => candidate.id === id);
  if (field === undefined) {
    throw new Error(`the hole has no field ${id}`);
  }
  return field.pick(spec, hit, stateWithBody());
}

const plus = (id: number) => id + 100;

describe('newHole', () => {
  it('waits for points and drills a plain blind hole with the standard drill point into every body', () => {
    expect(newHole(stateWithBody())).toEqual({
      type: 'hole',
      locations: [],
      shape: { diameter: DEFAULT_HOLE_DIAMETER, head: { type: 'plain' }, tipAngle: DEFAULT_TIP_ANGLE },
      start: 'part',
      end: { type: 'blind', depth: DEFAULT_HOLE_DEPTH },
      flip: false,
      scope: [BODY],
      thread: null,
    });
    expect(DEFAULT_TIP_ANGLE).toBeCloseTo((118 * Math.PI) / 180);
  });

  it('is started by its command on the Features tab', () => {
    const hole = FEATURE_COMMANDS.find((command) => command.id === 'hole');
    expect(hole?.label).toBe('token.Hole');
    expect(HOLE_FEATURE.toolbar).toEqual(['hole']);
  });
});

describe('the head of a hole', () => {
  it('of a new kind takes the measures of the bore', () => {
    expect(headOfKind({ type: 'plain' }, 'counterbore', 6)).toEqual({
      type: 'counterbore',
      diameter: 6 * COUNTERBORE_DIAMETER_PER_BORE,
      depth: 6 * COUNTERBORE_DEPTH_PER_BORE,
    });
    expect(headOfKind({ type: 'plain' }, 'countersink', 6)).toEqual({
      type: 'countersink',
      diameter: 6 * COUNTERSINK_DIAMETER_PER_BORE,
      angle: DEFAULT_COUNTERSINK_ANGLE,
    });
  });

  it('keeps its diameter between a counterbore and a countersink, and has none when plain', () => {
    const counterbore = { type: 'counterbore', diameter: 11, depth: 6.5 } as const;
    expect(headOfKind(counterbore, 'countersink', 6)).toEqual({
      type: 'countersink',
      diameter: 11,
      angle: DEFAULT_COUNTERSINK_ANGLE,
    });
    expect(headOfKind({ type: 'countersink', diameter: 12, angle: 1 }, 'counterbore', 6)).toMatchObject({
      diameter: 12,
    });
    expect(headOfKind(counterbore, 'plain', 6)).toEqual({ type: 'plain' });
  });
});

describe('the end of a hole', () => {
  it('keeps the depth of a blind end, and a blind end after through all takes the default depth', () => {
    expect(endOfKind({ type: 'blind', depth: 7 }, 'blind')).toEqual({ type: 'blind', depth: 7 });
    const through = endOfKind({ type: 'blind', depth: 7 }, 'throughAll');
    expect(through).toEqual({ type: 'throughAll' });
    expect(endOfKind(through, 'blind')).toEqual({ type: 'blind', depth: DEFAULT_HOLE_DEPTH });
  });
});

describe('the thread of a hole', () => {
  it('starts as the coarse metric thread of its tap drill: an M6 × 1 for 5 mm', () => {
    expect(newThread(5)).toEqual(M6);
    const m4 = newThread(3.3);
    expect(m4.majorDiameter - m4.pitch).toBeCloseTo(3.3);
  });

  it('is no standard thread once its major diameter or pitch changes', () => {
    const designated = { ...M6, designation: { standard: 'Iso', size: 'M6', engagement: null } } as const;
    expect(withThreadNumbers(designated, { pitch: 0.75 })).toEqual({ ...M6, pitch: 0.75 });
    expect(withThreadNumbers(designated, { majorDiameter: 6.5 })).toEqual({ ...M6, majorDiameter: 6.5 });
  });

  it('runs to the depth of a blind hole when it gets a depth, else to the default depth', () => {
    expect(threadExtentOfKind('depth', { type: 'blind', depth: 8 })).toEqual({ type: 'depth', depth: 8 });
    expect(threadExtentOfKind('depth', { type: 'throughAll' })).toEqual({ type: 'depth', depth: DEFAULT_HOLE_DEPTH });
    expect(threadExtentOfKind('full', { type: 'blind', depth: 8 })).toEqual({ type: 'full' });
  });
});

describe('a hole', () => {
  it('is complete with points, bodies and valid measures', () => {
    expect(complete(HOLE_SPEC)).toBe(true);
    expect(complete({ ...HOLE_SPEC, locations: [] })).toBe(false);
    expect(complete({ ...HOLE_SPEC, scope: [] })).toBe(false);
    expect(complete({ ...HOLE_SPEC, shape: { ...HOLE_SPEC.shape, diameter: 0 } })).toBe(false);
    expect(complete({ ...HOLE_SPEC, shape: { ...HOLE_SPEC.shape, tipAngle: Math.PI } })).toBe(true);
    expect(complete({ ...HOLE_SPEC, shape: { ...HOLE_SPEC.shape, tipAngle: 1.5 * Math.PI } })).toBe(false);
    expect(complete({ ...HOLE_SPEC, end: { type: 'blind', depth: 0 } })).toBe(false);
  });

  it('through all needs no depth', () => {
    expect(complete({ ...HOLE_SPEC, end: { type: 'throughAll' } })).toBe(true);
  });

  it('is complete with a head and a thread of valid numbers, whose fit to the bore the kernel decides', () => {
    const head = (h: HoleSpec['shape']['head']) => ({ ...HOLE_SPEC, shape: { ...HOLE_SPEC.shape, head: h } });
    expect(complete(head({ type: 'counterbore', diameter: 3, depth: 20 }))).toBe(true);
    expect(complete(head({ type: 'counterbore', diameter: 9, depth: 0 }))).toBe(false);
    expect(complete(head({ type: 'countersink', diameter: 10, angle: DEFAULT_COUNTERSINK_ANGLE }))).toBe(true);
    expect(complete(head({ type: 'countersink', diameter: 10, angle: Math.PI }))).toBe(false);
    expect(complete({ ...HOLE_SPEC, thread: M6 })).toBe(true);
    expect(complete({ ...HOLE_SPEC, thread: { ...M6, majorDiameter: 4 } })).toBe(true);
    expect(complete({ ...HOLE_SPEC, thread: { ...M6, pitch: 0 } })).toBe(false);
    expect(complete({ ...HOLE_SPEC, thread: { ...M6, extent: { type: 'depth', depth: 0 } } })).toBe(false);
  });
});

describe('the lengths of a hole', () => {
  const diameter: FeatureParameter = { type: 'holeDiameter' };
  const depth: FeatureParameter = { type: 'holeDepth' };
  const headDiameter: FeatureParameter = { type: 'headDiameter' };
  const headDepth: FeatureParameter = { type: 'headDepth' };
  const counterbore: HoleSpec = {
    ...HOLE_SPEC,
    shape: { ...HOLE_SPEC.shape, head: { type: 'counterbore', diameter: 9, depth: 4 } },
  };

  it('are the diameter, the depth of a blind hole and the measures of a counterbore, all positive lengths', () => {
    expect(HOLE_MEASURES.unit(headDepth)).toBe('length');
    expect(HOLE_MEASURES.range(diameter)).toBe('positive');
    expect(HOLE_MEASURES.value(counterbore, diameter)).toBe(5);
    expect(HOLE_MEASURES.value(counterbore, depth)).toBe(10);
    expect(HOLE_MEASURES.value(counterbore, headDiameter)).toBe(9);
    expect(HOLE_MEASURES.value(counterbore, headDepth)).toBe(4);
    expect(HOLE_MEASURES.withValue(counterbore, diameter, 6).shape.diameter).toBe(6);
    expect(HOLE_MEASURES.withValue(counterbore, depth, 12).end).toEqual({ type: 'blind', depth: 12 });
    expect(HOLE_MEASURES.withValue(counterbore, headDiameter, 10).shape.head).toEqual({
      type: 'counterbore',
      diameter: 10,
      depth: 4,
    });
    expect(HOLE_MEASURES.withValue(counterbore, headDepth, 3).shape.head).toEqual({
      type: 'counterbore',
      diameter: 9,
      depth: 3,
    });
  });

  it('are none a hole does not have: the depth through all, a plain head, the depth of a countersink', () => {
    const through: HoleSpec = { ...HOLE_SPEC, end: { type: 'throughAll' } };
    expect(HOLE_MEASURES.value(through, depth)).toBeNull();
    expect(HOLE_MEASURES.withValue(through, depth, 3)).toBe(through);
    expect(HOLE_MEASURES.value(HOLE_SPEC, headDiameter)).toBeNull();
    expect(HOLE_MEASURES.withValue(HOLE_SPEC, headDiameter, 3)).toBe(HOLE_SPEC);
    const countersink: HoleSpec = {
      ...HOLE_SPEC,
      shape: { ...HOLE_SPEC.shape, head: { type: 'countersink', diameter: 10, angle: 1 } },
    };
    expect(HOLE_MEASURES.value(countersink, headDiameter)).toBe(10);
    expect(HOLE_MEASURES.value(countersink, headDepth)).toBeNull();
    expect(HOLE_MEASURES.value(HOLE_SPEC, { type: 'extent' })).toBeNull();
  });
});

describe('the fields of a hole', () => {
  it('take points of sketches as locations, toggled, and nothing else', () => {
    expect(picked(HOLE_SPEC, 'locations', { kind: 'sketchPoint', name: OTHER_POINT })?.locations).toEqual([
      POINT,
      OTHER_POINT,
    ]);
    expect(picked(HOLE_SPEC, 'locations', { kind: 'sketchPoint', name: POINT })?.locations).toEqual([]);
    expect(picked(HOLE_SPEC, 'locations', { kind: 'vertex', name: 8 })).toBeNull();
  });

  it('take the bodies of picked faces as the scope', () => {
    expect(picked({ ...HOLE_SPEC, scope: [] }, 'scope', { kind: 'face', name: FACE })?.scope).toEqual([BODY]);
    expect(picked(HOLE_SPEC, 'scope', { kind: 'face', name: FACE })?.scope).toEqual([]);
    expect(picked(HOLE_SPEC, 'scope', { kind: 'edge', name: 5 })).toBeNull();
  });

  it('read and replace the names of the points and the bodies', () => {
    expect(SPEC_NAMES.names(HOLE_SPEC)).toEqual([POINT, BODY]);
    expect(SPEC_NAMES.renamed(HOLE_SPEC, plus)).toEqual({ ...HOLE_SPEC, locations: [103], scope: [114] });
  });
});

/** The state of a page of Hole 20 whose preview has a thread of it on faces 30 and 31, and one of another feature. */
function previewing(shown: boolean): AppState {
  const state = stateWithBody();
  const preview = composeView(
    EMPTY_VIEW,
    change({
      kind: 'Preview',
      reset: true,
      threads: [
        { feature: 21, thread: M6, faces: [40], holes: [] },
        { feature: HOLE, thread: M6, faces: [30, 31], holes: [] },
      ],
    }),
  );
  const feature = {
    name: HOLE,
    spec: HOLE_SPEC,
    suppressed: false,
    hidden: false,
    consumedBy: null,
    drivers: [],
    status: { type: 'ok' as const },
    warnings: [],
  };
  return {
    ...state,
    views: { ...state.views, Preview: preview },
    mode: {
      kind: 'editFeature',
      draft: {
        target: null,
        spec: HOLE_SPEC,
        awaiting: [],
        previewable: true,
        expressions: [],
        accepted: null,
        previewMode: 'ghost',
        reference: 'Main',
        preview: shown
          ? {
              status: 'shown',
              changedObjects: [],
              feature,
              parameters: [],
              connectors: null,
              instances: [],
              seedParameters: [],
              fillet: null,
              curve: null,
              freeform: null,
              manipulator: null,
            }
          : { status: 'pending', previous: null },
      },
    },
  };
}

describe('previewedThreadFaces', () => {
  it('are the faces of the threads the previewed hole makes', () => {
    expect(previewedThreadFaces(previewing(true))).toEqual([30, 31]);
  });

  it('are none before the kernel previewed the hole, and none in the model', () => {
    expect(previewedThreadFaces(previewing(false))).toEqual([]);
    expect(previewedThreadFaces(stateWithBody())).toEqual([]);
  });
});
