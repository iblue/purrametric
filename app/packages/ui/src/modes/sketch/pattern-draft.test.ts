import type { Revived, SketchPatternView } from '@purrametric/protocol';
import { named } from '@purrametric/store';
import { describe, expect, it } from 'vitest';

import { FULL_TURN } from '../../features/expression';
import {
  changedPattern,
  type CircularDraft,
  type CurveDraft,
  type DirectionDraft,
  existingPattern,
  firstField,
  instanceMarks,
  newPattern,
  type PatternDraft,
  patternField,
  patternOps,
  patternPicks,
  patternsOf,
  revisedPattern,
  turnKind,
  withCurve,
  withDirection,
  withoutClick,
  withSecond,
  withSpacing,
  withTurnKind,
} from './pattern-draft';
import { lookupSketch } from './sketch-model';
import { LINE_1, MODEL, MODEL_LOOKUP, PATTERN, PATTERN_SKETCH, TEST_LOOKUP, TEST_SKETCH } from './sketch.fixture';
import type { SketchHit } from './snap';
import type { ToolInput } from './tools';

/** The second line, the circle with its centre and the origin of the test sketch. */
const LINE_2 = 4;
const CIRCLE = 6;
const CENTER = 7;
const ORIGIN = 50;

const PATTERN_LOOKUP = lookupSketch(PATTERN_SKETCH);

/** The test sketch as a 3D sketch. */
const SPACE_LOOKUP = lookupSketch({ ...TEST_SKETCH, space: 'spatial' });

/** The pointer on a hit. */
function over(hit: SketchHit | null): ToolInput {
  return { snap: null, position: [1, 2, 0], hit, screen: { x: 0, y: 0 }, toggle: false };
}

function curve(name: number, turn = 0): SketchHit {
  return { kind: 'curve', name, turn, position: [1, 2, 0] };
}

/** The circular layout of a draft. */
function circular({ layout }: PatternDraft): CircularDraft {
  if (layout.kind !== 'circular') {
    throw new Error('the draft is circular');
  }
  return layout;
}

/** The first direction of a draft. */
function firstOf({ layout }: PatternDraft): DirectionDraft {
  if (layout.kind !== 'linear') {
    throw new Error('the draft is linear');
  }
  return layout.first;
}

/** The pattern of the test sketch. */
function existing(): PatternDraft {
  return existingPattern(PATTERN.view, PATTERN_LOOKUP);
}

/** The draft with an object picked into its field `id`. */
function picked(draft: PatternDraft, id: string, hit: SketchHit): PatternDraft | null {
  return patternField(draft, id)?.pick(draft, over(hit), MODEL_LOOKUP) ?? null;
}

describe('a new pattern', () => {
  it('runs along one horizontal direction', () => {
    expect(patternOps(newPattern('linear', [CIRCLE], TEST_LOOKUP))).toEqual([
      {
        type: 'addPattern',
        seeds: [named(CIRCLE)],
        layout: {
          type: 'linear',
          first: { step: { type: 'new', along: null, reverse: false, distance: 10 }, spacing: 'step', count: 2 },
          second: null,
        },
        expressions: { first: null, second: null, distance: null },
        skipped: [],
      },
    ]);
  });

  it('goes over the full turn about the origin, which only stands there until a centre is picked', () => {
    const draft = newPattern('circular', [CIRCLE], TEST_LOOKUP);
    expect(patternOps(draft)).toEqual([
      {
        type: 'addPattern',
        seeds: [named(CIRCLE)],
        layout: { type: 'circular', center: named(ORIGIN), count: 4, turn: null },
        expressions: { first: null, second: null, distance: null },
        skipped: [],
      },
    ]);
    const field = patternField(draft, 'patternCenter');
    expect(field?.vacant?.(draft)).toBe(true);
    const about = picked(draft, 'patternCenter', { kind: 'point', name: 3, turn: 0 });
    expect(about && field?.vacant?.(about)).toBe(false);
    expect(about && field?.items(about)).toEqual([{ kind: 'name', name: 3 }]);
  });

  it('is nothing to make without an entity or without a centre', () => {
    expect(patternOps(newPattern('linear', [], TEST_LOOKUP))).toBeNull();
    const draft = newPattern('circular', [CIRCLE], TEST_LOOKUP);
    const field = patternField(draft, 'patternCenter');
    const without = field?.remove(draft, { kind: 'name', name: ORIGIN });
    expect(without && patternOps(without)).toBeNull();
  });

  it('takes the clicks for its entities first, then for where the instances go', () => {
    expect(firstField(newPattern('linear', [], TEST_LOOKUP))).toBe('patternSeeds');
    expect(firstField(newPattern('linear', [CIRCLE], TEST_LOOKUP))).toBe('patternFirst');
    expect(firstField(newPattern('circular', [CIRCLE], TEST_LOOKUP))).toBe('patternCenter');
  });

  it('takes an entity in and out, and a line as the direction, again for none', () => {
    const draft = newPattern('linear', [CIRCLE], TEST_LOOKUP);
    const both = picked(draft, 'patternSeeds', curve(LINE_1));
    expect(both?.seeds).toEqual([CIRCLE, LINE_1]);
    expect(both && picked(both, 'patternSeeds', curve(CIRCLE))?.seeds).toEqual([LINE_1]);
    expect(picked(draft, 'patternSeeds', { kind: 'point', name: 1, turn: 0 })).toBeNull();
    const along = picked(draft, 'patternFirst', curve(MODEL.line));
    expect(along && patternOps(along)?.[0]).toMatchObject({
      layout: { first: { step: { along: named(MODEL.line) } } },
    });
    expect(along && firstOf(picked(along, 'patternFirst', curve(MODEL.line)) ?? along).along).toBeNull();
    expect(picked(draft, 'patternFirst', curve(CIRCLE))).toBeNull();
  });

  it('names the line of a direction on the turn it was found on', () => {
    const draft = newPattern('linear', [CIRCLE], TEST_LOOKUP);
    const along = picked(draft, 'patternFirst', curve(LINE_1, 2));
    expect(along && patternOps(along)?.[0]).toMatchObject({
      layout: { first: { step: { along: { type: 'onTurn', of: named(LINE_1), turn: 2 } } } },
    });
  });

  it('has a second direction to switch on, vertical, and off', () => {
    const grid = withSecond(newPattern('linear', [CIRCLE], TEST_LOOKUP), true);
    expect(patternOps(grid)?.[0]).toMatchObject({
      layout: { second: { step: { type: 'new', along: null }, count: 2 } },
    });
    expect(patternField(grid, 'patternSecond')?.hint).toBe('sketch.pattern.directionHint.second');
    expect(patternOps(withSecond(grid, false))?.[0]).toMatchObject({ layout: { second: null } });
    expect(patternField(withSecond(grid, false), 'patternSecond')).toBeNull();
  });
});

describe('the spacing', () => {
  it('spans one step or the whole row, the instances where they are', () => {
    const row = { ...firstOf(newPattern('linear', [CIRCLE], TEST_LOOKUP)), size: 12, count: 5 };
    const whole = withSpacing(row, 'whole', row.count);
    expect(whole).toMatchObject({ spacing: 'whole', size: 48 });
    expect(withSpacing(whole, 'step', row.count)).toMatchObject({ spacing: 'step', size: 12 });
    expect(withSpacing(row, 'step', row.count)).toBe(row);
    // A single instance has no step to divide by.
    expect(withSpacing(row, 'whole', 1).size).toBe(12);
  });

  it('of a full turn becomes the angle between its instances, or that from the first to the last', () => {
    const full = circular(newPattern('circular', [CIRCLE], TEST_LOOKUP));
    expect(turnKind(full)).toBe('full');
    const step = withTurnKind(full, 'step');
    expect(turnKind(step)).toBe('step');
    expect(step.turn?.size).toBeCloseTo(FULL_TURN / 4, 12);
    expect(withTurnKind(full, 'whole').turn?.size).toBeCloseTo((3 * FULL_TURN) / 4, 12);
    expect(withTurnKind(step, 'whole').turn?.size).toBeCloseTo((3 * FULL_TURN) / 4, 12);
    expect(withTurnKind(step, 'full').turn).toBeNull();
    // One instance: the full turn would be no angle of a step.
    expect(withTurnKind({ ...full, count: 1 }, 'step').turn?.size).toBeCloseTo(FULL_TURN / 4, 12);
  });
});

describe('a pattern that exists', () => {
  it('keeps its step, and takes a new number of it at its dimension in the same batch', () => {
    const draft = existing();
    expect(draft).toMatchObject({ pattern: PATTERN.name, seeds: [CIRCLE], changed: false });
    expect(firstOf(draft)).toMatchObject({ size: 15, spacing: 'step', count: 3 });
    const kept = { step: { type: 'kept' }, spacing: 'step', count: 3 };
    const change = {
      type: 'setPattern',
      pattern: named(PATTERN.name),
      seeds: [named(CIRCLE)],
      expressions: { first: null, second: null, distance: null },
    };
    expect(patternOps(draft)).toEqual([
      { ...change, layout: { type: 'linear', first: kept, second: null }, skipped: [{ first: 3, second: 1 }] },
    ]);
    const wider = withDirection(draft, 'first', { size: 20, count: 5 });
    expect(wider.changed).toBe(true);
    expect(patternOps(wider)?.slice(1)).toEqual([
      { type: 'setValue', constraint: named(PATTERN.dimension), value: 20 },
    ]);
  });

  it('gets a new step along a picked line, and its own back without it', () => {
    const draft = existing();
    const along = picked(draft, 'patternFirst', curve(LINE_2));
    expect(along && patternOps(along)).toMatchObject([
      { layout: { first: { step: { type: 'new', along: named(LINE_2), distance: 15 } } } },
    ]);
    const back = along && patternField(along, 'patternFirst')?.remove(along, { kind: 'name', name: LINE_2 });
    expect(back && patternOps(back)).toMatchObject([{ layout: { first: { step: { type: 'kept' } } } }]);
  });

  it('has no number of its own where its dimension follows an expression or is gone', () => {
    const [dimension] = PATTERN_SKETCH.constraints.slice(-1);
    const others = PATTERN_SKETCH.constraints.slice(0, -1);
    const driven = dimension && {
      ...dimension,
      dimension: dimension.dimension && { ...dimension.dimension, expression: '2 * a' },
    };
    for (const constraints of [others, [...others, ...(driven ? [driven] : [])]]) {
      const lookup = lookupSketch({ ...PATTERN_SKETCH, constraints });
      const draft = existingPattern(PATTERN.view, lookup);
      expect(firstOf(draft).kept).toEqual({ dimension: null });
      expect(patternOps(withDirection(draft, 'first', { size: 99 }))).toHaveLength(1);
    }
  });

  it('about a point keeps its step as long as its centre', () => {
    const view: Revived<SketchPatternView> = {
      ...PATTERN.view,
      layout: {
        type: 'circular',
        center: ORIGIN,
        count: 3,
        turn: { entity: PATTERN.step, dimension: null, spacing: 'whole' },
      },
    };
    const draft = existingPattern(view, PATTERN_LOOKUP);
    expect(patternOps(draft)).toMatchObject([
      { layout: { center: named(ORIGIN), count: 3, turn: { step: { type: 'kept' }, spacing: 'whole' } } },
    ]);
    const moved = picked(draft, 'patternCenter', { kind: 'point', name: 3, turn: 0 });
    expect(moved && patternOps(moved)).toMatchObject([
      { layout: { center: named(3), turn: { step: { type: 'new', reverse: false } } } },
    ]);
    const again = moved && picked(moved, 'patternCenter', { kind: 'point', name: ORIGIN, turn: 0 });
    expect(again && patternOps(again)).toMatchObject([{ layout: { turn: { step: { type: 'kept' } } } }]);
  });
});

describe('the number of instances of a pattern', () => {
  const [ROWS, COLUMNS] = ['=rows', '=columns'];

  it('keeps the expression it follows, along each direction', () => {
    const view: Revived<SketchPatternView> = {
      ...PATTERN.view,
      expressions: { first: ROWS, second: null, distance: null },
    };
    const draft = existingPattern(view, PATTERN_LOOKUP);
    expect(firstOf(draft)).toMatchObject({ count: 3, countExpression: ROWS });
    expect(patternOps(withDirection(draft, 'first', { spacing: 'whole' }))).toMatchObject([
      { expressions: { first: ROWS, second: null, distance: null } },
    ]);
    const both = withDirection(withSecond(draft, true), 'second', { countExpression: COLUMNS });
    expect(patternOps(both)).toMatchObject([{ expressions: { first: ROWS, second: COLUMNS, distance: null } }]);
    // The expression along the second direction goes with it.
    expect(patternOps(withSecond(both, false))).toMatchObject([
      { expressions: { first: ROWS, second: null, distance: null } },
    ]);
  });

  it('keeps the expression it follows about a centre', () => {
    const layout = { type: 'circular', center: ORIGIN, count: 3, turn: null } as const;
    const view: Revived<SketchPatternView> = {
      ...PATTERN.view,
      layout,
      expressions: { first: ROWS, second: null, distance: null },
    };
    const draft = existingPattern(view, PATTERN_LOOKUP);
    expect(draft.layout).toMatchObject({ count: 3, countExpression: ROWS });
    expect(patternOps(draft)).toMatchObject([{ expressions: { first: ROWS, second: null, distance: null } }]);
  });
});

describe('a circular pattern of a 3D sketch', () => {
  it('turns about a line, which has to be picked', () => {
    const draft = newPattern('circular', [CIRCLE], SPACE_LOOKUP);
    expect(patternOps(draft)).toBeNull();
    expect(firstField(draft)).toBe('patternAxis');
    const field = patternField(draft, 'patternAxis');
    expect(field?.vacant?.(draft)).toBe(true);
    expect(patternField(draft, 'patternCenter')).toBeNull();
    expect(picked(draft, 'patternAxis', { kind: 'point', name: 3, turn: 0 })).toBeNull();
    expect(picked(draft, 'patternAxis', curve(CIRCLE))).toBeNull();
    const about = picked(draft, 'patternAxis', curve(MODEL.line));
    expect(about && patternOps(about)).toEqual([
      {
        type: 'addPattern',
        seeds: [named(CIRCLE)],
        layout: { type: 'circularAboutLine', axis: named(MODEL.line), count: 4, turn: null },
        expressions: { first: null, second: null, distance: null },
        skipped: [],
      },
    ]);
    expect(about && patternPicks(about)).toEqual([CIRCLE, MODEL.line]);
    expect(about && field?.items(about)).toEqual([{ kind: 'name', name: MODEL.line }]);
    expect(about && field?.vacant?.(about)).toBe(false);
    const without = about && field?.remove(about, { kind: 'name', name: MODEL.line });
    expect(without && patternOps(without)).toBeNull();
  });

  it('keeps its step as long as its line', () => {
    const view: Revived<SketchPatternView> = {
      ...PATTERN.view,
      layout: {
        type: 'circularAboutLine',
        axis: LINE_2,
        count: 3,
        turn: { entity: PATTERN.step, dimension: null, spacing: 'whole' },
      },
    };
    const draft = existingPattern(view, lookupSketch({ ...PATTERN_SKETCH, space: 'spatial' }));
    expect(patternOps(draft)).toMatchObject([
      { layout: { type: 'circularAboutLine', axis: named(LINE_2), count: 3, turn: { step: { type: 'kept' } } } },
    ]);
    const moved = picked(draft, 'patternAxis', curve(LINE_1));
    expect(moved && patternOps(moved)).toMatchObject([
      { layout: { axis: named(LINE_1), turn: { step: { type: 'new', reverse: false } } } },
    ]);
    const again = moved && picked(moved, 'patternAxis', curve(LINE_2));
    expect(again && patternOps(again)).toMatchObject([{ layout: { turn: { step: { type: 'kept' } } } }]);
  });
});

/** A new pattern of the circle along the curve `path`. */
const alongCurve = (path: number, change?: Partial<CurveDraft>) => {
  const draft = picked(newPattern('curve', [CIRCLE], TEST_LOOKUP), 'patternPath', curve(path));
  if (!draft) {
    throw new Error('the curve is one to go along');
  }
  return withCurve(draft, (layout) => ({ ...layout, ...change }));
};

describe('a pattern along a curve', () => {
  it('lies evenly over the curve that is picked, turned with it', () => {
    const draft = newPattern('curve', [CIRCLE], TEST_LOOKUP);
    expect(patternOps(draft)).toBeNull();
    expect(firstField(draft)).toBe('patternPath');
    const field = patternField(draft, 'patternPath');
    expect(field?.vacant?.(draft)).toBe(true);
    expect(picked(draft, 'patternPath', { kind: 'point', name: 3, turn: 0 })).toBeNull();
    expect(picked(draft, 'patternPath', curve(CIRCLE))).toBeNull();
    const made = alongCurve(MODEL.spline);
    expect(patternOps(made)).toEqual([
      {
        type: 'addPattern',
        seeds: [named(CIRCLE)],
        layout: {
          type: 'alongCurve',
          path: named(MODEL.spline),
          count: 4,
          spacing: { type: 'even' },
          reverse: false,
          turned: true,
        },
        expressions: { first: null, second: null, distance: null },
        skipped: [],
      },
    ]);
    expect(patternPicks(made)).toEqual([CIRCLE, MODEL.spline]);
    expect(field?.items(made)).toEqual([{ kind: 'name', name: MODEL.spline }]);
    expect(field?.vacant?.(made)).toBe(false);
    const without = field?.remove(made, { kind: 'name', name: MODEL.spline });
    expect(without && patternOps(without)).toBeNull();
  });

  it('follows the expression of a distance only while it lies by one', () => {
    const by = alongCurve(LINE_1, { spacing: 'distance', size: 7, sizeExpression: '=d', countExpression: '=n' });
    expect(patternOps(by)).toMatchObject([
      {
        layout: { spacing: { type: 'distance', distance: 7 } },
        expressions: { first: '=n', second: null, distance: '=d' },
      },
    ]);
    const evenly = withCurve(by, (layout) => ({ ...layout, spacing: 'even' }));
    expect(patternOps(evenly)).toMatchObject([
      { layout: { spacing: { type: 'even' } }, expressions: { first: '=n', distance: null } },
    ]);
  });

  it('is read from the sketch as it is and changed with one operation', () => {
    const view: Revived<SketchPatternView> = {
      ...PATTERN.view,
      layout: {
        type: 'alongCurve',
        path: LINE_2,
        count: 5,
        spacing: { type: 'distance', distance: 4 },
        reverse: true,
        turned: false,
      },
      expressions: { first: null, second: null, distance: 'd' },
    };
    const draft = existingPattern(view, PATTERN_LOOKUP);
    expect(draft.layout).toEqual({
      kind: 'curve',
      path: { name: LINE_2, turn: 0 },
      spacing: 'distance',
      size: 4,
      sizeExpression: 'd',
      reverse: true,
      turned: false,
      count: 5,
      countExpression: null,
    });
    expect(patternOps(draft)).toEqual([
      {
        type: 'setPattern',
        pattern: named(PATTERN.name),
        seeds: PATTERN.view.seeds.map((seed) => named(seed)),
        layout: { ...view.layout, path: named(LINE_2) },
        expressions: view.expressions,
        skipped: PATTERN.view.skipped,
      },
    ]);
  });

  it('has its curve back after a click is taken back, and none that is gone', () => {
    const [before, after] = [alongCurve(LINE_1), alongCurve(LINE_2)];
    const typed = withCurve(after, (layout) => ({ ...layout, count: 8 }));
    expect(withoutClick(typed, { before, after }).layout).toMatchObject({ path: { name: LINE_1 }, count: 8 });
    expect(revisedPattern(after, TEST_LOOKUP)?.layout).toMatchObject({ path: { name: LINE_2 } });
    expect(revisedPattern(alongCurve(MODEL.line), TEST_LOOKUP)?.layout).toMatchObject({ path: null });
  });
});

describe('a pattern whose sketch changed under its page', () => {
  it('keeps of a new one what the sketch still has', () => {
    const draft = newPattern('linear', [CIRCLE, 9999], TEST_LOOKUP);
    const along = withDirection(draft, 'first', { along: { name: 9998, turn: 0 }, count: 7 });
    const revised = revisedPattern(along, TEST_LOOKUP);
    expect(revised).toMatchObject({ seeds: [CIRCLE], layout: { first: { along: null, count: 7 } } });
    const about = picked(newPattern('circular', [CIRCLE], TEST_LOOKUP), 'patternCenter', curve(MODEL.circle));
    expect(about && circular(about).axis).toMatchObject({ center: { shown: MODEL.circle } });
    expect(about && revisedPattern(about, TEST_LOOKUP)).toMatchObject({ layout: { axis: { center: null } } });
    const turned = picked(newPattern('circular', [CIRCLE], SPACE_LOOKUP), 'patternAxis', curve(MODEL.line));
    expect(turned && revisedPattern(turned, SPACE_LOOKUP)).toMatchObject({ layout: { axis: { line: null } } });
  });

  it('reads one that exists again, and is none where it is gone', () => {
    const changed = withDirection(existing(), 'first', { count: 9 });
    expect(revisedPattern(changed, PATTERN_LOOKUP)).toEqual(existing());
    expect(revisedPattern(changed, TEST_LOOKUP)).toBeNull();
  });
});

describe('the markers', () => {
  it('stand at the instances of the preview or of the pattern there is, skipped or not', () => {
    const marks = instanceMarks(existing(), PATTERN_SKETCH, { first: 2, second: 1 });
    expect(marks).toEqual([
      { index: { first: 2, second: 1 }, position: [35, 0, 0], skipped: false, pointed: true },
      { index: { first: 3, second: 1 }, position: [50, 0, 0], skipped: true, pointed: false },
    ]);
    const draft = newPattern('linear', [CIRCLE], TEST_LOOKUP);
    expect(instanceMarks(draft, PATTERN_SKETCH, null)).toEqual([]);
    const previewed = { ...PATTERN_SKETCH, previewed: [PATTERN.name] };
    expect(instanceMarks(draft, previewed, null).map(({ skipped }) => skipped)).toEqual([false, false]);
  });
});

describe('patternsOf', () => {
  it('finds the pattern by itself, its entities, its step and every object of an instance', () => {
    const [first] = PATTERN.instances;
    for (const name of [PATTERN.name, CIRCLE, PATTERN.step, first.entity, first.point]) {
      expect(patternsOf([name], PATTERN_SKETCH).map((p) => p.name)).toEqual([PATTERN.name]);
    }
    expect(patternsOf([LINE_1, CENTER], PATTERN_SKETCH)).toEqual([]);
    expect(patternsOf([CIRCLE], TEST_SKETCH)).toEqual([]);
  });
});

describe('patternPicks', () => {
  it('lists what the user picked: the entities, the lines of the directions, the centre', () => {
    const draft = newPattern('linear', [CIRCLE], TEST_LOOKUP);
    expect(patternPicks(draft)).toEqual([CIRCLE]);
    expect(patternPicks(withDirection(draft, 'first', { along: { name: LINE_2, turn: 0 } }))).toEqual([CIRCLE, LINE_2]);
    expect(patternPicks(newPattern('circular', [CIRCLE], TEST_LOOKUP))).toEqual([CIRCLE, ORIGIN]);
  });

  it('are what a change keeps', () => {
    const draft = newPattern('linear', [CIRCLE], TEST_LOOKUP);
    expect(changedPattern(draft, { skipped: [{ first: 2, second: 1 }] })).toEqual({
      ...draft,
      skipped: [{ first: 2, second: 1 }],
      changed: true,
    });
  });
});
