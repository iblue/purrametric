// What the sketcher knows of a conic: the tool that draws it, the points and the legs it is built on, the relations it
// takes, its dimension, and what a deletion and a bridge make of it.
import type { NameId, Revived, SketchView } from '@purrametric/protocol';
import { named, type Op } from '@purrametric/store';
import { describe, expect, it } from 'vitest';

import { constraintSymbol } from './badges';
import { CHAMFER_TOOL } from './chamfer-tool';
import { type ConstraintKind, constraintOps } from './constraints';
import { type Candidate, chooseCandidate, existingDimension, rangeOf, unitOf } from './dimensions';
import { CONIC_TOOL } from './drawing-tools';
import {
  BRIDGE_TOOL,
  EXTEND_TOOL,
  FILLET_TOOL,
  INSERT_SPLINE_POINT_TOOL,
  SELECT_TOOL,
  SPLIT_TOOL,
  TRIM_TOOL,
} from './editing-tools';
import { constraintKindKey, sketchLabels } from './labels';
import { isSource } from './picks';
import { EMPTY_INDEX, type ScreenCurve } from './screen-index';
import { deletionOps } from './selection-ops';
import { LINE_1, TEST_LOOKUP, TEST_SKETCH, TOOL_CONTEXT } from './sketch.fixture';
import {
  commonPoint,
  constrainedNames,
  curveEnds,
  entityPoints,
  isLeg,
  legsOf,
  letsGoOf,
  lookupSketch,
  piecesThrough,
  previewedFullness,
  type SketchLookup,
} from './sketch-model';
import { hitTest, type SketchHit, type Snap, snap as snapTo, type SnapTarget } from './snap';
import { instantiate, type SketchTool, type ToolEffect, type ToolEvent } from './tools';

/**
 * The names of the conic: from the end of `LINE_1`, the point 2 at (10, 0), to (18, 0), where the circle 6 may hold its
 * end; its apex at (12, 8), its shoulder half way there, and its two legs.
 */
const CONIC = { conic: 600, start: 2, end: 602, apex: 603, shoulder: 604, legA: 605, legB: 606 } as const;

/**
 * Curves beside it: a spline by control points from its end, another conic from its shoulder, a spline through points.
 */
const BESIDE = { spline: 610, other: 611, through: 612, far: 620, high: 621, past: 622 } as const;

type Entity = Revived<SketchView>['entities'][number];

function entity(name: NameId, geometry: Entity['geometry'], construction = false): Entity {
  return {
    name,
    geometry,
    construction,
    defined: false,
    polylines: [new Float32Array(0)],
    derivation: null,
    copy: null,
    instance: null,
    ...(geometry.type === 'conic' ? { fullness: 0.5 } : {}),
  };
}

function at(name: NameId, x: number, y: number): Revived<SketchView>['points'][number] {
  return { name, position: [x, y, 0], defined: false, derivation: null, copy: null, instance: null };
}

const CONIC_SKETCH: Revived<SketchView> = {
  ...TEST_SKETCH,
  points: [
    ...TEST_SKETCH.points,
    at(CONIC.end, 18, 0),
    at(CONIC.apex, 12, 8),
    at(CONIC.shoulder, 13, 4),
    at(BESIDE.far, 25, 9),
    at(BESIDE.high, 14, 12),
    at(BESIDE.past, 20, 14),
  ],
  entities: [
    ...TEST_SKETCH.entities,
    entity(CONIC.conic, {
      type: 'conic',
      start: CONIC.start,
      end: CONIC.end,
      apex: CONIC.apex,
      shoulder: CONIC.shoulder,
    }),
    entity(CONIC.legA, { type: 'line', start: CONIC.start, end: CONIC.apex }, true),
    entity(CONIC.legB, { type: 'line', start: CONIC.end, end: CONIC.apex }, true),
    entity(BESIDE.spline, {
      type: 'controlPointSpline',
      points: [CONIC.end, BESIDE.far, BESIDE.high],
      degree: 2,
      closed: false,
      knots: null,
    }),
    entity(BESIDE.other, {
      type: 'conic',
      start: CONIC.shoulder,
      end: BESIDE.far,
      apex: BESIDE.past,
      shoulder: BESIDE.high,
    }),
    entity(BESIDE.through, {
      type: 'interpolatingSpline',
      points: [CONIC.start, BESIDE.high],
      ends: { type: 'open', start: null, end: null },
      nodes: null,
    }),
  ],
};

/** The conic's sketch with constraints on top. */
function withConstraints(...constraints: readonly Revived<SketchView>['constraints'][number]['constraint'][]) {
  return lookupSketch({
    ...CONIC_SKETCH,
    constraints: constraints.map((constraint, i) => ({ name: 700 + i, constraint, dimension: null })),
  });
}

const LOOKUP = lookupSketch(CONIC_SKETCH);

function relations(kind: ConstraintKind, selection: readonly NameId[], lookup: SketchLookup = LOOKUP) {
  return constraintOps(kind, selection, lookup).map((op) => (op.type === 'addConstraint' ? op.constraint : op));
}

function snap(x: number, y: number, target: SnapTarget = { kind: 'free' }): Snap {
  return { position: [x, y, 0], target, inference: null, alignments: [], paths: [], guideOrigins: [] };
}

function click(snapped: Snap, hit: SketchHit | null = null): ToolEvent {
  const [x, y] = snapped.position;
  return { type: 'down', input: { snap: snapped, position: snapped.position, hit, screen: { x, y }, toggle: false } };
}

function batches(effects: readonly ToolEffect[]): readonly (readonly Op[])[] {
  return effects.flatMap((effect) => (effect.type === 'batch' ? [effect.ops] : []));
}

/** The snap to a point of the sketch. */
const onPoint = (name: NameId): SnapTarget => ({ kind: 'point', point: name, turn: 0 });

/** The tangency of two curves, as selected. */
const tangent = (a: NameId, b: NameId) => [{ type: 'tangent', curveA: named(a), curveB: named(b) }];

/** The ends of the bridges the effects send. */
const bridged = (effects: readonly ToolEffect[]) =>
  batches(effects).flatMap((ops) => ops.flatMap((op) => (op.type === 'bridge' ? [op.ends] : [])));

const created = (op: number) => ({ type: 'created', op, index: 0 }) as const;

describe('CONIC_TOOL', () => {
  const clicks = [snap(0, 0), snap(10, 0), snap(3, 8)];

  it('has the kernel construct the conic from its ends, its apex and a point that sets how full it is', () => {
    const tool = instantiate(CONIC_TOOL);
    for (const each of clicks) {
      expect(tool.handle(click(each), TOOL_CONTEXT)).toEqual([]);
    }
    const last = snap(4, 5);
    const ops = [
      { type: 'addPoint', position: [0, 0, 0] },
      { type: 'addPoint', position: [10, 0, 0] },
      { type: 'addPoint', position: [3, 8, 0] },
      {
        type: 'addShape',
        shape: { type: 'conic', start: created(0), end: created(1), apex: created(2), shoulder: [4, 5, 0] },
        construction: false,
      },
    ];
    // The draft the kernel previews is what the click sends; refused, the clicks stay for another try.
    expect(tool.draft(last, TOOL_CONTEXT)).toEqual(ops);
    expect(batches(tool.handle(click(last), TOOL_CONTEXT))).toEqual([ops]);
    tool.handle({ type: 'refused' }, TOOL_CONTEXT);
    expect(tool.draft(last, TOOL_CONTEXT)).toEqual(ops);
    tool.handle({ type: 'applied', created: [] }, TOOL_CONTEXT);
    expect(tool.draft(last, TOOL_CONTEXT)).toBeNull();
  });

  it('is built on the points of the sketch and runs through one that sets how full it is', () => {
    const tool = instantiate(CONIC_TOOL);
    for (const each of [snap(10, 0, onPoint(2)), snap(28, 0, onPoint(12)), snap(20, 9)]) {
      tool.handle(click(each), { ...TOOL_CONTEXT, construction: true });
    }
    const [ops] = batches(tool.handle(click(snap(19, 3, onPoint(7))), { ...TOOL_CONTEXT, construction: true }));
    expect(ops).toEqual([
      { type: 'addPoint', position: [20, 9, 0] },
      {
        type: 'addShape',
        shape: { type: 'conic', start: named(2), end: named(12), apex: created(0), shoulder: [19, 3, 0] },
        construction: true,
      },
      { type: 'addConstraint', constraint: { type: 'pointOnCurve', point: named(7), curve: created(1) } },
    ]);
  });

  it('draws its chord, then its tangents, and leaves the curve to the kernel', () => {
    const tool = instantiate(CONIC_TOOL);
    const [start, end, apex] = clicks.map(({ position }) => position);
    const pointer = snap(3, 8);
    expect(tool.preview(pointer).segments).toEqual([]);
    clicks.slice(0, 1).forEach((each) => tool.handle(click(each), TOOL_CONTEXT));
    expect(tool.preview(pointer).segments).toEqual([[start, apex]]);
    clicks.slice(1, 2).forEach((each) => tool.handle(click(each), TOOL_CONTEXT));
    expect(tool.preview(pointer).segments).toEqual([
      [start, apex],
      [end, apex],
    ]);
    expect(tool.draft(pointer, TOOL_CONTEXT)).toBeNull();
    clicks.slice(2).forEach((each) => tool.handle(click(each), TOOL_CONTEXT));
    // The tangents stay, wherever the pointer is: over the chord it sets no conic.
    for (const place of [snap(4, 5), snap(5, -2)]) {
      expect(tool.preview(place).segments).toEqual([
        [start, apex],
        [end, apex],
      ]);
      expect(tool.draft(place, TOOL_CONTEXT)).not.toBeNull();
    }
  });

  it('sets how full it is at none of its corners, but at any other point', () => {
    const tool = instantiate(CONIC_TOOL);
    const corners = [CONIC.start, CONIC.end, CONIC.apex];
    const taken = () => [...corners, CONIC.shoulder].filter((name) => !tool.excluded(LOOKUP)(name, 0));
    corners.forEach((name, i) => {
      // An end may lie on any point still, and the apex.
      expect(taken()).toEqual([...corners, CONIC.shoulder]);
      tool.handle(click(snap(10 + i, i * i, onPoint(name))), TOOL_CONTEXT);
    });
    expect(taken()).toEqual([CONIC.shoulder]);
  });

  it('drops its clicks on Escape and is left on the next', () => {
    const tool = instantiate(CONIC_TOOL);
    clicks.forEach((each) => tool.handle(click(each), TOOL_CONTEXT));
    expect(tool.handle({ type: 'escape' }, TOOL_CONTEXT)).toEqual([]);
    expect(tool.draft(snap(4, 5), TOOL_CONTEXT)).toBeNull();
    expect(tool.handle({ type: 'escape' }, TOOL_CONTEXT)).toEqual([{ type: 'exitTool' }]);
  });
});

describe('a conic in the model of the sketch', () => {
  const geometry = CONIC_SKETCH.entities.find(({ name }) => name === CONIC.conic)?.geometry;

  it('has four points, two ends, and a leg from each end to its apex', () => {
    if (geometry === undefined) {
      throw new Error('the sketch has the conic');
    }
    expect(entityPoints(geometry)).toEqual([CONIC.start, CONIC.end, CONIC.apex, CONIC.shoulder]);
    expect(curveEnds(geometry)).toEqual([CONIC.start, CONIC.end]);
    const legs = CONIC_SKETCH.entities.filter((each) => isLeg(each, geometry)).map(({ name }) => name);
    expect(legs).toEqual([CONIC.legA, CONIC.legB]);
    expect([...legsOf(CONIC_SKETCH)]).toEqual(legs);
    // It needs each of its points.
    for (const point of entityPoints(geometry)) {
      expect(letsGoOf(new Set([point]), geometry)).toBe(false);
    }
  });

  it('keeps a dragged point of it off its other points and off its legs, on which it would be none', () => {
    const legs = [CONIC.legA, CONIC.legB];
    // The user may have drawn the leg as a line of the profile.
    const solid = lookupSketch({
      ...CONIC_SKETCH,
      entities: CONIC_SKETCH.entities.map((each) =>
        each.name === CONIC.legB ? { ...each, construction: false } : each,
      ),
    });
    for (const lookup of [LOOKUP, solid]) {
      for (const pressed of [CONIC.start, CONIC.end, CONIC.apex, CONIC.shoulder]) {
        const tool = instantiate(SELECT_TOOL);
        tool.handle(click(snap(0, 0), { kind: 'point', name: pressed, turn: 0 }), { ...TOOL_CONTEXT, lookup });
        const excluded = tool.excluded(lookup);
        expect([...legs, CONIC.conic, CONIC.apex].map((name) => excluded(name, 0))).toEqual([true, true, true, true]);
        expect([excluded(LINE_1, 0), excluded(BESIDE.past, 0)]).toEqual([
          pressed === CONIC.start,
          pressed === CONIC.shoulder,
        ]);
      }
    }
    // A point of another curve comes to lie on them.
    const tool = instantiate(SELECT_TOOL);
    tool.handle(click(snap(0, 0), { kind: 'point', name: BESIDE.past, turn: 0 }), { ...TOOL_CONTEXT, lookup: LOOKUP });
    expect(legs.map((name) => tool.excluded(LOOKUP)(name, 0))).toEqual([false, false]);
  });

  it('has a point in common with another curve only at an end of it, its shoulder is a place to split it at', () => {
    expect(commonPoint(CONIC.conic, LINE_1, LOOKUP)).toBe(CONIC.start);
    expect(commonPoint(BESIDE.spline, CONIC.conic, LOOKUP)).toBe(CONIC.end);
    // The other conic starts at the shoulder of this one, where this one tells no tangent.
    expect(commonPoint(CONIC.conic, BESIDE.other, LOOKUP)).toBeNull();
    expect(commonPoint(BESIDE.other, CONIC.conic, LOOKUP)).toBeNull();
    expect(piecesThrough(CONIC.shoulder, LOOKUP)).toEqual([CONIC.conic]);
  });

  it('is deleted with its legs and its points by its own operation; its points stay while it does', () => {
    expect(deletionOps([CONIC.conic, CONIC.apex, CONIC.shoulder], LOOKUP)).toEqual([
      { type: 'removeEntity', entity: named(CONIC.conic) },
    ]);
    expect(deletionOps([CONIC.apex], LOOKUP)).toEqual([]);
  });

  it('tells how full it is while the kernel previews it', () => {
    expect(previewedFullness(LOOKUP)).toBeNull();
    expect(previewedFullness(TEST_LOOKUP)).toBeNull();
    const previewed = [CONIC.legA, CONIC.conic, CONIC.shoulder];
    expect(previewedFullness(lookupSketch({ ...CONIC_SKETCH, previewed }))).toBe(0.5);
  });
});

describe('the relations of a conic', () => {
  it('stands on a line at an end, and is tangent to a line, a spline of either kind and, where its end lies on it, a circle', () => {
    for (const curve of [LINE_1, BESIDE.spline, BESIDE.through]) {
      expect(relations('tangent', [CONIC.conic, curve])).toEqual(tangent(CONIC.conic, curve));
      expect(relations('tangent', [curve, CONIC.conic])).toEqual(tangent(curve, CONIC.conic));
    }
    expect(relations('perpendicular', [CONIC.conic, LINE_1])).toEqual([
      { type: 'perpendicular', curveA: named(LINE_1), curveB: named(CONIC.conic) },
    ]);
    expect(relations('perpendicular', [CONIC.conic, 4])).toEqual([]);
    expect(relations('tangent', [CONIC.conic, 6])).toEqual([]);
    const held = withConstraints({ type: 'pointOnCurve', point: CONIC.end, curve: 6 });
    expect(relations('tangent', [CONIC.conic, 6], held)).toEqual(tangent(CONIC.conic, 6));
    // A point of the circle on the conic is no end of it.
    const passing = withConstraints({ type: 'pointOnCurve', point: 12, curve: CONIC.conic });
    expect(relations('tangent', [CONIC.conic, 8], passing)).toEqual([]);
    // Nor is the shoulder, at which another one starts.
    expect(relations('tangent', [CONIC.conic, BESIDE.other])).toEqual([]);
  });

  it('is offered no tangency it has already', () => {
    const held = withConstraints({ type: 'tangent', curveA: LINE_1, curveB: CONIC.conic });
    expect(relations('tangent', [CONIC.conic, LINE_1], held)).toEqual([]);
  });

  it('continues what bends and ends where it ends in its curvature: a spline by control points, an arc, a conic', () => {
    /** An arc from the end of the conic, and a second conic from there. */
    const arc = entity(630, { type: 'arc', center: BESIDE.far, start: CONIC.end, mid: BESIDE.high, end: BESIDE.past });
    const next = entity(631, {
      type: 'conic',
      start: CONIC.end,
      end: BESIDE.far,
      apex: BESIDE.past,
      shoulder: BESIDE.high,
    });
    const lookup = lookupSketch({ ...CONIC_SKETCH, entities: [...CONIC_SKETCH.entities, arc, next] });
    for (const kind of ['curvatureContinuous', 'g3'] as const) {
      for (const curve of [BESIDE.spline, arc.name, next.name]) {
        expect(relations(kind, [CONIC.conic, curve], lookup)).toHaveLength(1);
        expect(relations(kind, [curve, CONIC.conic], lookup)).toHaveLength(1);
      }
      // A line is straight and a conic never; a circle has no end; the other conic starts at the shoulder.
      for (const curve of [LINE_1, 6, BESIDE.through, BESIDE.other]) {
        expect(relations(kind, [CONIC.conic, curve], lookup)).toEqual([]);
      }
    }
  });

  it('takes points on it, and nothing a line, a circle or an arc takes', () => {
    expect(relations('pointOnCurve', [3, 5, CONIC.conic])).toEqual(
      [3, 5].map((point) => ({ type: 'pointOnCurve', point: named(point), curve: named(CONIC.conic) })),
    );
    for (const [kind, selection] of [
      ['midpoint', [3, CONIC.conic]],
      ['concentric', [6, CONIC.conic]],
      ['equalRadius', [6, CONIC.conic]],
      ['equalLength', [LINE_1, CONIC.conic]],
      ['parallel', [LINE_1, CONIC.conic]],
      ['horizontal', [CONIC.conic]],
      ['fix', [CONIC.conic]],
      ['coincident', [3, CONIC.conic]],
    ] as const) {
      expect([kind, relations(kind, selection)]).toEqual([kind, []]);
    }
  });
});

describe('the dimension of a conic', () => {
  const RHO = { type: 'rho', conic: CONIC.conic, value: 0.5 } as const;

  it('is a number between 0 and 1 without a unit, shown with its letter and without a badge', () => {
    expect([unitOf('rho'), rangeOf('rho')]).toEqual(['factor', 'fraction']);
    expect(existingDimension(700, RHO, 'full / 2')).toMatchObject({
      title: 'dimension.title.rho',
      unit: 'factor',
      range: 'fraction',
      value: 0.5,
      expression: 'full / 2',
    });
    expect(constrainedNames(RHO)).toEqual([CONIC.conic]);
    expect(constraintKindKey(RHO)).toBe('constraint.rho');
    expect(constraintSymbol(RHO)).toBeNull();
    expect(sketchLabels('en').dimension(RHO, false)).toBe('ρ 0.5');
    expect(sketchLabels('de').dimension(RHO, true)).toBe('Σ ρ 0,5');
  });

  it('is the only one the kernel offers, chosen wherever the pointer is', () => {
    const candidate: Candidate = {
      constraint: { type: 'rho', conic: named(CONIC.conic), value: 0.5 },
      dimension: {
        value: 0.5,
        geometry: { type: 'linear', a: [14, 0, 0], b: [13, 4, 0], axis: null },
        anchor: [13.5, 2, 0],
        label: [0, 0, 0],
        expression: null,
      },
    };
    for (const cursor of [null, [13, 9, 0], [40, 2, 0]] as const) {
      expect(chooseCandidate([candidate], cursor)).toBe(candidate);
    }
  });
});

describe('a bridge at a conic', () => {
  const context = { ...TOOL_CONTEXT, lookup: LOOKUP };
  it('touches it at an end: the point picked, past its leg there, or the end nearer to the place it is hit', () => {
    const tool = instantiate(BRIDGE_TOOL);
    const onLine: SketchHit = { kind: 'curve', name: 4, turn: 0, position: [1, 5, 0] };
    // Its end is that of the spline by control points as well, its start that of the line: neither says which is meant.
    tool.handle(click(snap(18, 0), { kind: 'point', name: CONIC.end, turn: 0 }), context);
    expect(tool.preview(null).picked).toEqual([]);
    for (const [x, y, end] of [
      [11, 3, CONIC.start],
      [17, 2, CONIC.end],
    ] as const) {
      const curve = instantiate(BRIDGE_TOOL);
      curve.handle(click(snap(x, y), { kind: 'curve', name: CONIC.conic, turn: 0, position: [x, y, 0] }), context);
      const [made] = bridged(curve.handle(click(snap(1, 5), onLine), context));
      expect(made?.[0]).toMatchObject({ curve: named(CONIC.conic), contact: { type: 'end', point: named(end) } });
    }
    // Alone, the end is that of the conic, though a leg of it ends there too.
    const alone = lookupSketch({
      ...CONIC_SKETCH,
      entities: CONIC_SKETCH.entities.filter(({ name }) => name !== BESIDE.spline),
    });
    const single = instantiate(BRIDGE_TOOL);
    single.handle(click(snap(18, 0), { kind: 'point', name: CONIC.end, turn: 0 }), { ...context, lookup: alone });
    expect(single.preview(null).picked).toEqual([CONIC.conic, CONIC.end]);
  });
});

/** The pointer on the point `name` at (x, 0). */
function onEnd(name: NameId, x: number, type: 'down' | 'move' = 'down'): Extract<ToolEvent, { type: 'down' | 'move' }> {
  const input = {
    snap: snap(x, 0, onPoint(name)),
    position: [x, 0, 0],
    hit: { kind: 'point', name, turn: 0 },
  } as const;
  return { type, input: { ...input, screen: { x, y: 0 }, toggle: false } };
}

/** A click on the curve `name` at (x, y). */
function onCurve(name: NameId, x: number, y: number): ToolEvent {
  return click(snap(x, y), { kind: 'curve', name, turn: 0, position: [x, y, 0] });
}

/** A curve on the screen through a height at every 20 pixels. */
function drawn(name: NameId, ys: readonly number[], leg = false): ScreenCurve {
  return { name, turn: 0, leg, screen: ys.map((y, i) => ({ x: 20 * i, y })) };
}

/** The conic with its legs and the line its start is on, without the curves beside it. */
const ALONE = lookupSketch({
  ...CONIC_SKETCH,
  entities: CONIC_SKETCH.entities.filter(({ name }) =>
    [LINE_1, CONIC.conic, CONIC.legA, CONIC.legB].some((shown) => shown === name),
  ),
});

describe('a click near the end of a conic', () => {
  const context = { ...TOOL_CONTEXT, lookup: LOOKUP };
  const points = [CONIC.start, CONIC.end, CONIC.apex, CONIC.shoulder];
  const objects = [...points, CONIC.conic, CONIC.legA, LINE_1];
  const preferred = <S>(tool: SketchTool<S>, lookup = LOOKUP) =>
    objects.filter((name) => instantiate(tool).prefers({ ...context, lookup })?.(name));

  it('means the conic to a tool that cuts curves, before the point it ends on where that says nothing', () => {
    expect(preferred(TRIM_TOOL)).toEqual([CONIC.conic, CONIC.legA, LINE_1]);
    expect(preferred(SPLIT_TOOL)).toEqual(objects);
  });

  it('means the line that ends there to one that extends curves, and the corner of both to one that rounds it', () => {
    // The start is the end of a line as well, which can be extended; at the end only the conic and its leg meet, which
    // is a line, but where the conic is meant it is not extended in its place.
    expect(preferred(EXTEND_TOOL, ALONE)).toEqual([CONIC.start, LINE_1]);
    // With a spline from either end: the start is one of two curves then, and the end that of the spline.
    expect(preferred(EXTEND_TOOL)).toEqual([CONIC.end, LINE_1]);
    expect(preferred(FILLET_TOOL, ALONE)).toEqual([CONIC.start]);
    expect(preferred(CHAMFER_TOOL, ALONE)).toEqual([]);
  });

  it('means the conic and not its leg where the two run along each other, whatever the click is for', () => {
    // The conic bends away from its leg by 1, 2 and 4 pixels; the pointer is on the leg.
    const index = {
      ...EMPTY_INDEX,
      curves: [drawn(CONIC.legA, [0, 0, 0, 0], true), drawn(CONIC.conic, [0, 1, 2, 4])],
    };
    const hits = (tool: { prefers(of: typeof context): ((name: NameId) => boolean) | null } | null) =>
      [20, 40, 60].map((x) => {
        const hit = hitTest({ x, y: 0 }, index, ({ x: u, y }) => [u, y, 0], undefined, tool?.prefers(context));
        return hit?.kind === 'curve' ? hit.name : null;
      });
    const apart = [CONIC.conic, CONIC.conic, CONIC.legA];
    for (const tool of [null, instantiate(TRIM_TOOL), instantiate(EXTEND_TOOL)]) {
      expect(hits(tool)).toEqual(apart);
    }
    const snapped = snapTo({ x: 20, y: 0 }, index, ({ x, y }) => [x, y, 0], null);
    expect(snapped?.target).toEqual({ kind: 'curve', curve: CONIC.conic, turn: 0 });
  });

  it('is the corner of it and a line, which Sketch Fillet marks, previews and rounds', () => {
    const alone = { ...context, lookup: ALONE };
    const tool = instantiate(FILLET_TOOL);
    const over = onEnd(CONIC.start, 10, 'move');
    expect(tool.handle(over, alone)).toEqual([]);
    expect(tool.marksSnap()).toBe(true);
    const round = { type: 'fillet', corner: named(CONIC.start), radius: alone.filletRadius };
    expect(tool.draft(over.input.snap, alone)).toEqual([round]);
    expect(batches(tool.handle(onEnd(CONIC.start, 10), alone))).toEqual([[round]]);
  });

  it('is no corner at its free end, where only its leg ends beside it', () => {
    const alone = { ...context, lookup: ALONE };
    for (const tool of [instantiate(FILLET_TOOL), instantiate(CHAMFER_TOOL)]) {
      expect(tool.handle(onEnd(CONIC.end, 18), alone)).toEqual([]);
      expect(tool.marksSnap()).toBe(false);
    }
  });

  describe('that a tool refuses', () => {
    const alone = { ...context, lookup: ALONE };

    it('is a corner Sketch Chamfer does not mark, with a line, and the kernel says why it stays', () => {
      const tool = instantiate(CHAMFER_TOOL);
      expect(tool.handle(onEnd(CONIC.start, 10, 'move'), alone)).toEqual([]);
      expect([tool.draft(null, alone), tool.marksSnap()]).toEqual([null, false]);
      expect(batches(tool.handle(onEnd(CONIC.start, 10), alone))).toMatchObject([[{ corner: named(CONIC.start) }]]);
    });

    it('is taken to extend, unless a line ends there, and to insert a point into, for the kernel to refuse', () => {
      const extending = instantiate(EXTEND_TOOL);
      expect(extending.handle(onCurve(CONIC.conic, 17, 1), alone)).toEqual([]);
      expect(batches(extending.handle(onCurve(LINE_1, 5, 0), alone))).toEqual([
        [{ type: 'extend', entity: named(CONIC.conic), end: named(CONIC.end), target: named(LINE_1) }],
      ]);
      const atTheLine = instantiate(EXTEND_TOOL);
      atTheLine.handle(onEnd(CONIC.start, 10), alone);
      expect(atTheLine.preview(null).picked).toEqual([LINE_1, CONIC.start]);
      expect(batches(instantiate(INSERT_SPLINE_POINT_TOOL).handle(onCurve(CONIC.conic, 17, 1), alone))).toEqual([
        [{ type: 'insertSplinePoint', entity: named(CONIC.conic), position: [17, 1, 0] }],
      ]);
    });
  });

  it('means it as a curve to repeat and to mirror, and nothing in particular to the tool that draws one', () => {
    expect(objects.filter((name) => isSource(name, LOOKUP))).toEqual([CONIC.conic, CONIC.legA, LINE_1]);
    // Its clicks place points, which snap: they take no object that is hit.
    expect(instantiate(CONIC_TOOL).prefers(context)).toBeNull();
  });
});
