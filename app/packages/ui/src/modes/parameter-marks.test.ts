import type { FrameView, ParameterView, Revived } from '@purrametric/protocol';
import type { Mode } from '@purrametric/store';
import type { ScreenPoint, Vec3 } from '@purrametric/viewer/api';
import { describe, expect, it } from 'vitest';

import { FULL_TURN, RADIANS_PER_DEGREE } from '../features/expression';
import { translate } from '../i18n/i18n';
import { KNOB_HIT_PX } from './knob';
import {
  directionMark,
  draggedValue,
  markAt,
  markPoint,
  markText,
  type MarkView,
  pageMarks,
  type ParameterMark,
  withMarkValue,
} from './parameter-marks';

/** A point of a frame in the world. */
function inWorld(point: Vec3, frame: Revived<FrameView>): Vec3 {
  const [a, b, c] = point;
  const axis = (i: 0 | 1 | 2) => frame.origin[i] + a * frame.x[i] + b * frame.y[i] + c * frame.z[i];
  return [axis(0), axis(1), axis(2)];
}

/**
 * The view from above, one pixel per millimetre: the world's x to the right, its y up the screen. The pointer meets a
 * frame's plane along a ray straight down.
 */
const TOP_VIEW: MarkView = {
  project(point, frame) {
    const [x, y] = frame ? inWorld(point, frame) : point;
    return { x, y: -y };
  },
  pointInFrame(at: ScreenPoint, frame: Revived<FrameView>) {
    const [ox, oy, oz] = frame.origin;
    const [nx, ny, nz] = frame.z;
    if (nz === 0) {
      return null;
    }
    // The point (at.x, −at.y, z) of the ray in the plane: (p − origin) · normal = 0.
    const z = oz - (nx * (at.x - ox) + ny * (-at.y - oy)) / nz;
    const d: Vec3 = [at.x - ox, -at.y - oy, z - oz];
    const dot = (axis: Vec3) => d[0] * axis[0] + d[1] * axis[1] + d[2] * axis[2];
    return [dot(frame.x), dot(frame.y), 0];
  },
};

/** A frame at `origin` with the axes x, y and z. */
function frameAt(origin: Vec3, x: Vec3, y: Vec3, z: Vec3): Revived<FrameView> {
  return { origin, x, y, z };
}

/** Where the pointer is on the circle of `aboutZ` at `degrees`. */
function onCircle(degrees: number): ScreenPoint {
  return { x: 20 * Math.cos(degrees * RADIANS_PER_DEGREE), y: -20 * Math.sin(degrees * RADIANS_PER_DEGREE) };
}

/** A length along the world's x axis from (10, 0, 0), at `rate`. */
function alongX(value: number, rate = 1): ParameterMark {
  const geometry = { type: 'linear' as const, frame: frameAt([10, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1]), rate };
  return { parameter: { type: 'extent' }, geometry, unit: 'length', range: 'positive', value, driven: false };
}

/** An angle about the world's z axis through the origin from the x axis, radius 20. */
function aboutZ(value: number): ParameterMark {
  const geometry = {
    type: 'angular' as const,
    frame: frameAt([0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1]),
    radius: 20,
    rate: 1,
  };
  return { parameter: { type: 'first' }, geometry, unit: 'angle', range: 'positive', value, driven: false };
}

describe('markPoint', () => {
  it('lies along the line at the rate, or on the circle turned by the rate', () => {
    expect(markPoint(alongX(6, 0.5).geometry, 6)).toEqual([3, 0, 0]);
    const [x, y] = markPoint(aboutZ(0).geometry, Math.PI / 2);
    expect(x).toBeCloseTo(0);
    expect(y).toBeCloseTo(20);
  });
});

describe('draggedValue', () => {
  it('moves a length with the pointer along its line from where it was grabbed, on whole millimetres', () => {
    const mark = alongX(5);
    const drag = { parameter: mark.parameter, grab: { x: 15.5, y: 1 }, grabValue: 5 };
    expect(draggedValue(TOP_VIEW, mark, drag, { x: 22.9, y: 7 })).toBe(12);
    expect(draggedValue(TOP_VIEW, mark, drag, { x: 0, y: 0 })).toBe(1);
  });

  it('moves a total that spreads to both sides twice as fast as the knob', () => {
    const mark = alongX(10, 0.5);
    const drag = { parameter: mark.parameter, grab: { x: 15, y: 0 }, grabValue: 10 };
    expect(draggedValue(TOP_VIEW, mark, drag, { x: 18, y: 0 })).toBe(16);
  });

  it('gives no value along a line seen end on', () => {
    const geometry = { type: 'linear' as const, frame: frameAt([0, 0, 0], [0, 0, 1], [1, 0, 0], [0, 1, 0]), rate: 1 };
    const mark: ParameterMark = {
      parameter: { type: 'extent' },
      geometry,
      unit: 'length',
      range: 'positive',
      value: 5,
      driven: false,
    };
    const drag = { parameter: mark.parameter, grab: { x: 0, y: 0 }, grabValue: 5 };
    expect(draggedValue(TOP_VIEW, mark, drag, { x: 3, y: 3 })).toBeNull();
  });

  it('turns an angle to the direction of the pointer, past a full turn of the circle without jumping back', () => {
    const quarter = aboutZ(Math.PI / 2);
    const drag = { parameter: quarter.parameter, grab: { x: 0, y: -20 }, grabValue: Math.PI / 2 };
    expect((draggedValue(TOP_VIEW, quarter, drag, onCircle(120.3)) ?? 0) / RADIANS_PER_DEGREE).toBeCloseTo(120);
    const nearlyFull = aboutZ(350 * RADIANS_PER_DEGREE);
    expect((draggedValue(TOP_VIEW, nearlyFull, drag, onCircle(-20)) ?? 0) / RADIANS_PER_DEGREE).toBeCloseTo(340);
    expect(draggedValue(TOP_VIEW, nearlyFull, drag, onCircle(5))).toBe(FULL_TURN);
  });

  it('gives no angle in the plane of a circle seen edge on', () => {
    const geometry = {
      type: 'angular' as const,
      frame: frameAt([0, 0, 0], [1, 0, 0], [0, 0, 1], [0, -1, 0]),
      radius: 20,
      rate: 1,
    };
    const mark: ParameterMark = {
      parameter: { type: 'extent' },
      geometry,
      unit: 'angle',
      range: 'positive',
      value: 1,
      driven: false,
    };
    const drag = { parameter: mark.parameter, grab: { x: 0, y: 0 }, grabValue: 1 };
    expect(draggedValue(TOP_VIEW, mark, drag, { x: 5, y: 5 })).toBeNull();
  });
});

describe('markAt', () => {
  it('finds the knob under the pointer, the nearest of several', () => {
    const near = alongX(5);
    const other = { ...aboutZ(0), value: 0 };
    expect(markAt(TOP_VIEW, [near, other], { x: 16, y: 1 })).toBe(near);
    expect(markAt(TOP_VIEW, [near, other], { x: 20, y: 0 })).toBe(other);
    expect(markAt(TOP_VIEW, [near], { x: 15 + KNOB_HIT_PX + 1, y: 0 })).toBeNull();
  });

  it('takes the first of several knobs at the same place', () => {
    const first = alongX(5);
    const second = { ...first };
    expect(markAt(TOP_VIEW, [first, second], { x: 16, y: 0 })).toBe(first);
    expect(markAt(TOP_VIEW, [second, first], { x: 16, y: 0 })).toBe(second);
  });
});

describe('the marks of the open page', () => {
  const linear: Revived<ParameterView> = { parameter: { type: 'extent' }, geometry: alongX(0).geometry };
  const second: Revived<ParameterView> = { parameter: { type: 'second' }, geometry: alongX(0).geometry };
  const spec = {
    type: 'extrude' as const,
    profile: [5],
    extent: { type: 'oneSide' as const, end: { type: 'blind' as const, length: 7 } },
    flip: false,
    start: { type: 'sketch' as const },
    draft: null,
    secondDraft: null,
    direction: null,
    result: { type: 'solid' as const, operation: { type: 'newBody' as const } },
  };
  const editing = (parameters: readonly Revived<ParameterView>[]): Mode => ({
    kind: 'editFeature',
    draft: {
      target: null,
      spec,
      awaiting: [],
      previewable: true,
      expressions: [],
      accepted: null,
      previewMode: 'ghost',
      reference: 'Main',
      preview: {
        status: 'shown',
        feature: null,
        parameters,
        connectors: null,
        instances: [],
        seedParameters: [],
        fillet: null,
        curve: null,
        freeform: null,
        manipulator: null,
        changedObjects: [],
      },
    },
  });

  it('shows a direction without exposing a knob, including when viewed end on', () => {
    const frame = alongX(0).geometry.frame;
    const direction: Revived<ParameterView> = { parameter: { type: 'extent' }, geometry: { type: 'direction', frame } };
    expect(pageMarks({ mode: editing([direction]) })).toEqual([]);
    const overlay = { project: TOP_VIEW.project, pixel: 1 };
    const arrow = directionMark(overlay, frame);
    if (arrow?.type !== 'arrow') throw new Error('an arrow along x');
    expect(arrow.tip.x).toBeGreaterThan(arrow.origin.x);
    expect(arrow.tip.y).toBeCloseTo(arrow.origin.y);
    for (const sign of [-1, 1]) {
      const end = frameAt([0, 0, 0], [0, 0, sign], [1, 0, 0], [0, sign, 0]);
      expect(directionMark(overlay, end)?.type).toBe(sign === 1 ? 'towards' : 'away');
    }
    expect(directionMark({ project: () => null, pixel: 1 }, frame)).toBeNull();
  });

  it('are the numbers the kernel located that the draft has, at the values of the draft', () => {
    const marks = pageMarks({ mode: editing([linear, second]) });
    expect(marks.map((m) => [m.parameter.type, m.value, m.unit])).toEqual([['extent', 7, 'length']]);
    expect(withMarkValue(spec, { type: 'extent' }, 9)).toMatchObject({
      extent: { type: 'oneSide', end: { type: 'blind', length: 9 } },
    });
  });

  it('are none in the model or without a preview', () => {
    expect(pageMarks({ mode: { kind: 'model' } })).toEqual([]);
    const pending: Mode = {
      kind: 'editFeature',
      draft: {
        target: null,
        spec,
        awaiting: [],
        previewable: true,
        expressions: [],
        accepted: null,
        previewMode: 'ghost',
        reference: 'Main',
        preview: { status: 'none' },
      },
    };
    expect(pageMarks({ mode: pending })).toEqual([]);
  });

  it('show their value with its unit', () => {
    expect(markText('de', alongX(12.5))).toBe(translate('de', 'parameterMark.length', { value: 12.5 }));
    expect(markText('en', aboutZ(Math.PI))).toBe(translate('en', 'dimension.angle', { value: 180 }));
  });
});
