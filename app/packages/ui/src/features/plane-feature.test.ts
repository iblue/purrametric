// Tests of the plane page: the fields of each way to make a plane, what they take, and when the plane is complete.
import type { Revived, PlaneDefinition } from '@purrametric/protocol';
import { createApp, memoryFonts, memoryLibrary } from '@purrametric/store';
import { ScriptedTransport } from '@purrametric/kernel-client/testing';
import { describe, expect, it } from 'vitest';

import type { PickedObject } from './feature-module';
import { DEFAULT_POINT_CHOICE, pickedPoint } from './plane-choice';
import {
  DEFAULT_PLANE_ANGLE,
  PLANE_FEATURE,
  PLANE_MEASURES,
  planeComplete,
  type PlaneKind,
  withMiddleKind,
  withPlaneKind,
} from './plane-feature';
import { SPEC_NAMES, SPEC_NUMBERS } from './registry';

type Definition = Revived<PlaneDefinition>;

const LINE = 7;
const VERTEX = 8;
const POINT = 9;
const PLANE = 30;
const ON_VERTEX = { type: 'on', reference: VERTEX } as const;
const ON_POINT = { type: 'on', reference: POINT } as const;

const RIGHT = { type: 'base', plane: 'Right' } as const;
const OFFSET: Definition = { type: 'offset', base: RIGHT, distance: 4, reverse: true };

/** The parameters of a plane made as `definition`. */
const specOf = (definition: Definition) => ({ type: 'plane' as const, definition, flip: false });

/** The state a field's pick takes; the plane fields decide by the kind of the hit alone. */
const STATE = createApp({
  transport: new ScriptedTransport(() => ({ kind: 'transport', failure: 'unreachable' })),
  storage: null,
  library: memoryLibrary(() => 0),
  fonts: memoryFonts(),
  now: () => 0,
  specNames: SPEC_NAMES,
  specNumbers: SPEC_NUMBERS,
  earlier: null,
}).store.getState();

/** The parameters after `hit` was picked into the field `id` of `definition`. */
function picked(definition: Definition, id: string, hit: PickedObject) {
  const spec = specOf(definition);
  const field = PLANE_FEATURE.fields(spec).find((candidate) => candidate.id === id);
  if (field === undefined) {
    throw new Error(`the plane made as ${definition.type} has no field ${id}`);
  }
  return field.pick(spec, hit, STATE);
}

const fieldIds = (definition: Definition) => PLANE_FEATURE.fields(specOf(definition)).map((field) => field.id);

const plus = (id: number) => id + 100;

describe('withPlaneKind', () => {
  it('starts every way to make a plane with its own fields', () => {
    const kinds: readonly [PlaneKind, readonly string[]][] = [
      ['offset', ['base']],
      ['throughPoint', ['throughBase', 'throughPoint']],
      ['threePoints', ['point0', 'point1', 'point2']],
      ['normalToLine', ['normalLine', 'normalLinePoint']],
      ['normalToCurve', ['normalCurve', 'normalCurvePoint']],
      ['middle', ['middleFirstPlane', 'middleSecondPlane']],
      ['atAngle', ['angleLine', 'angleFrom']],
    ];
    for (const [kind, ids] of kinds) {
      const definition = withPlaneKind(OFFSET, kind);
      expect(definition.type).toBe(kind);
      expect(fieldIds(definition)).toEqual(ids);
    }
  });

  it('keeps the plane and the line both ways have in common', () => {
    expect(withPlaneKind(OFFSET, 'throughPoint')).toEqual({
      type: 'throughPoint',
      base: RIGHT,
      point: DEFAULT_POINT_CHOICE,
    });
    const onLine: Definition = { type: 'normalToLine', line: LINE, point: ON_POINT };
    expect(withPlaneKind(onLine, 'atAngle')).toEqual({
      type: 'atAngle',
      line: { type: 'on', reference: LINE },
      from: null,
      angle: DEFAULT_PLANE_ANGLE,
      reverse: false,
    });
    expect(withPlaneKind(onLine, 'normalToCurve')).toMatchObject({ curve: LINE });
    expect(withPlaneKind({ type: 'normalToCurve', curve: LINE, point: ON_POINT }, 'normalToLine')).toMatchObject({
      line: LINE,
    });
  });

  it('keeps no axis of the world for a line that must be picked', () => {
    const aboutX: Definition = {
      type: 'atAngle',
      line: { type: 'base', axis: 'X' },
      from: null,
      angle: 1,
      reverse: false,
    };
    expect(withPlaneKind(aboutX, 'normalToLine')).toMatchObject({ line: null });
    expect(planeComplete(specOf(aboutX))).toBe(true);
  });
});

describe('planeComplete', () => {
  it('waits for a line or a curve', () => {
    expect(planeComplete(specOf(withPlaneKind(OFFSET, 'normalToLine')))).toBe(false);
    expect(planeComplete(specOf(withPlaneKind(OFFSET, 'normalToCurve')))).toBe(false);
    expect(planeComplete(specOf(withPlaneKind(OFFSET, 'atAngle')))).toBe(false);
    expect(planeComplete(specOf({ type: 'normalToLine', line: LINE, point: DEFAULT_POINT_CHOICE }))).toBe(true);
    expect(planeComplete(specOf({ type: 'normalToCurve', curve: LINE, point: DEFAULT_POINT_CHOICE }))).toBe(true);
  });

  it('waits for different points', () => {
    expect(planeComplete(specOf(withPlaneKind(OFFSET, 'threePoints')))).toBe(false);
    const points = [DEFAULT_POINT_CHOICE, ON_VERTEX, ON_POINT] as const;
    expect(planeComplete(specOf({ type: 'threePoints', points: [...points] }))).toBe(true);
    expect(planeComplete(specOf({ type: 'threePoints', points: [ON_VERTEX, ON_VERTEX, ON_POINT] }))).toBe(false);
    const between = { type: 'middle', of: withMiddleKind('points') } as const;
    expect(planeComplete(specOf(between))).toBe(false);
    const of = { type: 'points', first: ON_VERTEX, second: DEFAULT_POINT_CHOICE } as const;
    expect(planeComplete(specOf({ type: 'middle', of }))).toBe(true);
  });

  it('takes a plane at a distance, through a point and between two base planes at once', () => {
    expect(planeComplete(specOf(OFFSET))).toBe(true);
    expect(planeComplete(specOf(withPlaneKind(OFFSET, 'throughPoint')))).toBe(true);
    expect(planeComplete(specOf(withPlaneKind(OFFSET, 'middle')))).toBe(true);
  });

  it('waits for the line of a plane in the middle of one', () => {
    expect(planeComplete(specOf({ type: 'middle', of: withMiddleKind('line') }))).toBe(false);
    expect(planeComplete(specOf({ type: 'middle', of: { type: 'line', line: LINE } }))).toBe(true);
  });
});

describe('the fields of a plane', () => {
  it('take a vertex, a point of a sketch or the origin as a point', () => {
    const definition = withPlaneKind(OFFSET, 'threePoints');
    expect(picked(definition, 'point1', { kind: 'vertex', name: VERTEX })?.definition).toEqual({
      type: 'threePoints',
      points: [DEFAULT_POINT_CHOICE, ON_VERTEX, DEFAULT_POINT_CHOICE],
    });
    expect(picked(definition, 'point2', { kind: 'sketchPoint', name: POINT })?.definition).toEqual({
      type: 'threePoints',
      points: [DEFAULT_POINT_CHOICE, DEFAULT_POINT_CHOICE, ON_POINT],
    });
    expect(pickedPoint({ kind: 'origin' })).toEqual(DEFAULT_POINT_CHOICE);
    expect(picked(definition, 'point0', { kind: 'edge', name: LINE })).toBeNull();
  });

  it('fall back to the origin when a point is removed', () => {
    const spec = specOf({ type: 'normalToLine', line: LINE, point: ON_POINT });
    const field = PLANE_FEATURE.fields(spec)[1];
    expect(field?.items(spec)).toEqual([{ kind: 'name', name: POINT }]);
    expect(field?.remove(spec, { kind: 'name', name: POINT }).definition).toMatchObject({
      point: DEFAULT_POINT_CHOICE,
    });
    expect(field?.items(specOf(withPlaneKind(OFFSET, 'throughPoint')))).toEqual([{ kind: 'origin' }]);
  });

  it('takes a construction curve for a normal plane and excludes it from line fields', () => {
    const helix = { kind: 'curve', name: LINE } as const;
    const normal = withPlaneKind(OFFSET, 'normalToCurve');
    const chosen = picked(normal, 'normalCurve', helix);
    expect(chosen?.definition).toEqual({ type: 'normalToCurve', curve: LINE, point: DEFAULT_POINT_CHOICE });
    expect(chosen && picked(chosen.definition, 'normalCurve', helix)?.definition).toEqual(normal);
    expect(picked(withPlaneKind(OFFSET, 'normalToLine'), 'normalLine', helix)).toBeNull();
    expect(picked({ type: 'middle', of: withMiddleKind('line') }, 'middleLine', helix)).toBeNull();
  });

  it('take an edge or a curve of a sketch as a line, and only those', () => {
    const definition = withPlaneKind(OFFSET, 'normalToLine');
    expect(picked(definition, 'normalLine', { kind: 'edge', name: LINE })?.definition).toMatchObject({ line: LINE });
    expect(picked(definition, 'normalLine', { kind: 'sketchCurve', name: LINE })?.definition).toMatchObject({
      line: LINE,
    });
    expect(picked(definition, 'normalLine', { kind: 'vertex', name: VERTEX })).toBeNull();
  });

  it('take the line of a plane at an angle as a picked object, and show none for an axis of the world', () => {
    const definition = withPlaneKind(OFFSET, 'atAngle');
    expect(picked(definition, 'angleLine', { kind: 'edge', name: LINE })?.definition).toMatchObject({
      line: { type: 'on', reference: LINE },
    });
    expect(picked(definition, 'angleLine', { kind: 'vertex', name: VERTEX })).toBeNull();
    const aboutY = specOf({ type: 'atAngle', line: { type: 'base', axis: 'Y' }, from: null, angle: 1, reverse: false });
    expect(PLANE_FEATURE.fields(aboutY)[0]?.items(aboutY)).toEqual([]);
  });

  it('tell by the picked object what an angle is measured from', () => {
    const definition = withPlaneKind(OFFSET, 'atAngle');
    const from = (hit: PickedObject) => picked(definition, 'angleFrom', hit)?.definition;
    expect(from({ kind: 'basePlane', plane: 'Front' })).toMatchObject({
      from: { type: 'plane', plane: { type: 'base', plane: 'Front' } },
    });
    expect(from({ kind: 'plane', name: PLANE })).toMatchObject({
      from: { type: 'plane', plane: { type: 'on', reference: PLANE } },
    });
    expect(from({ kind: 'vertex', name: VERTEX })).toMatchObject({ from: { type: 'point', point: ON_VERTEX } });
    expect(from({ kind: 'origin' })).toMatchObject({ from: { type: 'point', point: DEFAULT_POINT_CHOICE } });
    expect(from({ kind: 'edge', name: LINE })).toMatchObject({ from: { type: 'line', line: LINE } });
    expect(from({ kind: 'region', name: LINE })).toBeUndefined();
  });

  it('leave what an angle is measured from empty, and show it as its object', () => {
    const line = { type: 'line', line: LINE } as const;
    const spec = specOf({
      type: 'atAngle',
      line: { type: 'on', reference: LINE },
      from: line,
      angle: 1,
      reverse: false,
    });
    const field = PLANE_FEATURE.fields(spec)[1];
    expect(field?.items(spec)).toEqual([{ kind: 'name', name: LINE }]);
    expect(field?.remove(spec, { kind: 'name', name: LINE }).definition).toMatchObject({ from: null });
    expect(field?.items(specOf(withPlaneKind(OFFSET, 'atAngle')))).toEqual([]);
  });

  it('rename every name of a definition', () => {
    const definitions: readonly [Definition, Definition][] = [
      [
        { type: 'threePoints', points: [ON_VERTEX, ON_POINT, DEFAULT_POINT_CHOICE] },
        {
          type: 'threePoints',
          points: [
            { type: 'on', reference: VERTEX + 100 },
            { type: 'on', reference: POINT + 100 },
            DEFAULT_POINT_CHOICE,
          ],
        },
      ],
      [
        {
          type: 'atAngle',
          line: { type: 'on', reference: LINE },
          from: { type: 'point', point: ON_POINT },
          angle: 1,
          reverse: false,
        },
        {
          type: 'atAngle',
          line: { type: 'on', reference: LINE + 100 },
          from: { type: 'point', point: { type: 'on', reference: POINT + 100 } },
          angle: 1,
          reverse: false,
        },
      ],
      [
        { type: 'middle', of: { type: 'line', line: LINE } },
        { type: 'middle', of: { type: 'line', line: LINE + 100 } },
      ],
    ];
    for (const [definition, renamed] of definitions) {
      expect(SPEC_NAMES.renamed(specOf(definition), plus)).toEqual(specOf(renamed));
    }
  });
});

describe('PLANE_MEASURES', () => {
  it('measures the angle of a plane about its line, as an angle', () => {
    const spec = specOf({
      type: 'atAngle',
      line: { type: 'on', reference: LINE },
      from: null,
      angle: 1,
      reverse: false,
    });
    expect(PLANE_MEASURES.unit({ type: 'angle' })).toBe('angle');
    expect(PLANE_MEASURES.value(spec, { type: 'angle' })).toBe(1);
    expect(PLANE_MEASURES.value(spec, { type: 'distance' })).toBeNull();
    expect(PLANE_MEASURES.withValue(spec, { type: 'angle' }, 2).definition).toMatchObject({ angle: 2 });
    expect(PLANE_MEASURES.withValue(spec, { type: 'distance' }, 2)).toBe(spec);
  });

  it('takes 0 for the distance and the angle, the plane they are measured from', () => {
    const offset = specOf({ type: 'offset', base: { type: 'base', plane: 'Top' }, distance: 10, reverse: false });
    expect(PLANE_MEASURES.range({ type: 'distance' })).toBe('nonNegative');
    expect(PLANE_MEASURES.range({ type: 'angle' })).toBe('nonNegative');
    expect(PLANE_MEASURES.withValue(offset, { type: 'distance' }, 0).definition).toMatchObject({ distance: 0 });
  });
});
