// A pattern of the sketch as its page holds it: what it repeats, where the instances lie and which are skipped, for a
// new pattern and for one that exists, and the operations that make it so. The step of a pattern is geometry of the
// sketch: a new step is described here, and one that exists stays as it is, with the number of its dimension.
import type {
  InstanceIndex,
  NameId,
  Revived,
  SketchCurveSpacing,
  SketchDirectionSpec,
  SketchPatternExpressions,
  SketchPatternSpec,
  SketchPatternView,
  SketchSpacing,
  SketchView,
} from '@purrametric/protocol';
import { named, type Op, turned } from '@purrametric/store';

import { FULL_TURN } from '../../features/expression';
import type { ListedField } from '../../features/feature-module';
import {
  DEFAULT_CIRCULAR_COUNT,
  DEFAULT_LINEAR_COUNT,
  DEFAULT_LINEAR_SPACING,
  MIN_INSTANCES,
  sameInstance,
} from '../../features/pattern-instances';
import type { InstanceMark } from './painter';
import {
  centerAt,
  centerUnder,
  imageSources,
  isLine,
  isPath,
  isSource,
  lineUnder,
  pathUnder,
  type PickedCenter,
} from './picks';
import { type Seen, type SketchLookup, stepsOf } from './sketch-model';
import type { ToolInput } from './tools';

/**
 * The kinds of patterns, each with a tool of its own: along one or two directions, about a point or a line, or along a
 * curve.
 */
export type PatternKind = 'linear' | 'circular' | 'curve';

/** The index of an instance, both numbers counted from 1. */
type Index = Revived<InstanceIndex>;

/** The most instances of a pattern, the seed and the skipped ones included, as the kernel takes them. */
export const MAX_PATTERN_INSTANCES = 1000;

/** The opening of a new step about an axis where the number of instances gives none: a quarter turn. */
const DEFAULT_OPENING = FULL_TURN / 4;

/** The step of a pattern that exists: a construction line or arc of the sketch. */
export interface KeptStep {
  /**
   * The dimension of its length or its opening with its value, which the page changes; none where the user removed it,
   * or where it follows an expression, which is changed at the dimension.
   */
  readonly dimension: { readonly name: NameId; readonly value: number } | null;
}

/** The step of a direction or of a turn. */
export interface StepDraft {
  /** The other way than its line runs, or clockwise, about a line left-handed; only of a new step. */
  readonly reverse: boolean;
  /** Its length in mm, or its opening in radians. */
  readonly size: number;
  /** Whether it leads from one instance to the next, or from the first to the last. */
  readonly spacing: SketchSpacing;
}

/** A direction of a linear pattern. */
export interface DirectionDraft extends StepDraft {
  /**
   * The line a new step is parallel to, as found on its turn; none for the step there is, or for a horizontal one in
   * the first and a vertical one in the second direction.
   */
  readonly along: Seen | null;
  /** The step there is, which stays while no line is picked; none in a new direction. */
  readonly kept: KeptStep | null;
  readonly count: number;
  /** The expression of variables the number of instances follows, as typed; none if it follows none. */
  readonly countExpression: string | null;
}

/** The step of a circular pattern that is no full turn. */
export interface TurnDraft extends StepDraft {
  /** The step there is, which stays while what it turns about does; none for a new one. */
  readonly kept: (KeptStep & { readonly about: NameId }) | null;
}

/** What the instances of a circular pattern turn about: a point in the plane, a line in a 3D sketch. */
export type AxisDraft =
  | {
      readonly kind: 'center';
      /** The centre; none after it was taken out, until another is picked. */
      readonly center: PickedCenter | null;
      /** Whether the centre is the origin a new pattern starts with, which only stands there until one is picked. */
      readonly proposed: boolean;
    }
  | {
      readonly kind: 'line';
      /** The line, as found on its turn; none until one is picked, because no line stands out. */
      readonly line: Seen | null;
    };

/** Where the instances lie. */
export type PatternLayoutDraft =
  | { readonly kind: 'linear'; readonly first: DirectionDraft; readonly second: DirectionDraft | null }
  | {
      readonly kind: 'circular';
      readonly axis: AxisDraft;
      readonly count: number;
      /** The expression of variables the number of instances follows, as typed; none if it follows none. */
      readonly countExpression: string | null;
      /** The step; none where the pattern divides the full turn. */
      readonly turn: TurnDraft | null;
    }
  | {
      readonly kind: 'curve';
      /** The curve, as found on its turn; none until one is picked. */
      readonly path: Seen | null;
      /** Evenly over the curve, or by a distance along it. */
      readonly spacing: CurveSpacing;
      /** The distance along the curve in mm, kept while the instances lie evenly. */
      readonly size: number;
      /** The expression of variables the distance follows, as typed; none if it follows none. */
      readonly sizeExpression: string | null;
      /** From the end of the curve towards its start. */
      readonly reverse: boolean;
      /** Whether the instances turn with the tangent of the curve; else they are shifted. */
      readonly turned: boolean;
      readonly count: number;
      /** The expression of variables the number of instances follows, as typed; none if it follows none. */
      readonly countExpression: string | null;
    };

/** How far apart the instances along a curve lie: evenly over all of it, or by a distance. */
export type CurveSpacing = Revived<SketchCurveSpacing>['type'];

/** A circular layout of a pattern. */
export type CircularDraft = Extract<PatternLayoutDraft, { readonly kind: 'circular' }>;

/** A layout along a curve. */
export type CurveDraft = Extract<PatternLayoutDraft, { readonly kind: 'curve' }>;

/** A pattern of the open sketch as its page holds it. */
export interface PatternDraft {
  /** The pattern that is changed; none for a new one. */
  readonly pattern: NameId | null;
  /** The entities to repeat. */
  readonly seeds: readonly NameId[];
  readonly layout: PatternLayoutDraft;
  /** The instances to leave out, in the order they were skipped. */
  readonly skipped: readonly Index[];
  /**
   * Whether the user changed it since it was read from the sketch: only then has a pattern that exists something to do.
   */
  readonly changed: boolean;
}

/** The draft with some of it changed by the user. */
export function changedPattern(draft: PatternDraft, change: Partial<PatternDraft>): PatternDraft {
  return { ...draft, ...change, changed: true };
}

/** What a click in the view changed of a pattern: the pattern as the page held it before the click and after it. */
export interface PatternClick {
  readonly before: PatternDraft;
  readonly after: PatternDraft;
}

/** What is picked now without what a click added to `before` to make it `after`, and with what the click took out. */
function withoutChange<T>(
  now: readonly T[],
  { before, after }: { readonly before: readonly T[]; readonly after: readonly T[] },
  same: (a: T, b: T) => boolean,
): readonly T[] {
  const isIn = (picks: readonly T[], pick: T) => picks.some((other) => same(other, pick));
  return [
    ...now.filter((pick) => isIn(before, pick) || !isIn(after, pick)),
    ...before.filter((pick) => !isIn(after, pick) && !isIn(now, pick)),
  ];
}

/**
 * The draft with a click taken back: what it picked is out, what it took out or replaced is there again. What was
 * changed on the page since, e.g. a number, stays.
 *
 * # Cost
 * O(picks²).
 */
export function withoutClick(draft: PatternDraft, { before, after }: PatternClick): PatternDraft {
  const { layout } = draft;
  const seeds = withoutChange(
    draft.seeds,
    { before: before.seeds, after: after.seeds },
    (a: NameId, b: NameId) => a === b,
  );
  const skipped = withoutChange(draft.skipped, { before: before.skipped, after: after.skipped }, sameInstance);
  const direction = (slot: PatternSlot): DirectionDraft | null => {
    const [now, was, became] = [draft, before, after].map((held) => directionIn(held, slot));
    return now && was && became && was.along !== became.along ? { ...now, along: was.along } : (now ?? null);
  };
  const turnedBack = (): PatternLayoutDraft => {
    if (layout.kind === 'linear') {
      return { ...layout, first: direction('first') ?? layout.first, second: direction('second') };
    }
    const [was, became] = [before.layout, after.layout];
    if (layout.kind === 'curve') {
      return was.kind === 'curve' && became.kind === 'curve' && was.path !== became.path
        ? { ...layout, path: was.path }
        : layout;
    }
    return was.kind === 'circular' && became.kind === 'circular' && was.axis !== became.axis
      ? { ...layout, axis: was.axis }
      : layout;
  };
  return changedPattern(draft, { seeds, skipped, layout: turnedBack() });
}

/** A new direction, horizontal as the first and vertical as the second. */
const NEW_DIRECTION: DirectionDraft = {
  along: null,
  kept: null,
  reverse: false,
  size: DEFAULT_LINEAR_SPACING,
  spacing: 'step',
  count: DEFAULT_LINEAR_COUNT,
  countExpression: null,
};

/**
 * What a new circular pattern of the sketch turns about: the origin, or in a 3D sketch a line, which the user has to
 * pick.
 */
function newAxis({ origin, sketch }: SketchLookup): AxisDraft {
  return sketch.space === 'spatial'
    ? { kind: 'line', line: null }
    : { kind: 'center', center: centerAt(origin), proposed: true };
}

/** The layout of a new pattern (see `newPattern`). */
function newLayout(kind: PatternKind, lookup: SketchLookup): PatternLayoutDraft {
  switch (kind) {
    case 'linear':
      return { kind, first: NEW_DIRECTION, second: null };
    case 'circular':
      return { kind, axis: newAxis(lookup), count: DEFAULT_CIRCULAR_COUNT, countExpression: null, turn: null };
    case 'curve':
      return {
        kind,
        path: null,
        spacing: 'even',
        size: DEFAULT_LINEAR_SPACING,
        sizeExpression: null,
        reverse: false,
        turned: true,
        count: DEFAULT_CIRCULAR_COUNT,
        countExpression: null,
      };
  }
}

/**
 * A new pattern of the entities `seeds`: along one horizontal direction, on a full turn about the origin of the sketch,
 * in a 3D sketch about a line that is still to pick, or evenly over a curve that is still to pick, turned with it.
 *
 * # Preconditions
 * None.
 */
export function newPattern(kind: PatternKind, seeds: readonly NameId[], lookup: SketchLookup): PatternDraft {
  return { pattern: null, seeds, layout: newLayout(kind, lookup), skipped: [], changed: false };
}

/** The step of a direction or of a turn as the sketch reports it. */
type StepView = Extract<Revived<SketchPatternView>['layout'], { readonly type: 'linear' }>['first']['step'];

/** What the page holds of the step there is: `size` where the sketch gives it no dimension. */
function keptStep({ dimension, spacing }: StepView, lookup: SketchLookup, size: number): StepDraft & KeptStep {
  const view = dimension === null ? null : (lookup.constraint(dimension)?.dimension ?? null);
  return {
    reverse: false,
    size: view?.value ?? size,
    spacing,
    dimension:
      dimension === null || view === null || view.expression !== null ? null : { name: dimension, value: view.value },
  };
}

/**
 * The pattern `view` of the sketch as its page shows it, unchanged.
 *
 * # Preconditions
 * `lookup` is that of the sketch that holds the pattern.
 */
export function existingPattern(view: Revived<SketchPatternView>, lookup: SketchLookup): PatternDraft {
  const { layout, expressions } = view;
  const direction = (
    { step, count }: { readonly step: StepView; readonly count: number },
    countExpression: string | null,
  ): DirectionDraft => {
    const { dimension, ...held } = keptStep(step, lookup, DEFAULT_LINEAR_SPACING);
    return { ...held, along: null, kept: { dimension }, count, countExpression };
  };
  const circular = (
    axis: AxisDraft,
    about: NameId,
    { count, turn }: { readonly count: number; readonly turn: StepView | null },
  ): PatternLayoutDraft => {
    const around = { kind: 'circular', axis, count, countExpression: expressions.first } as const;
    if (turn === null) {
      return { ...around, turn };
    }
    const { dimension, ...held } = keptStep(turn, lookup, DEFAULT_OPENING);
    return { ...around, turn: { ...held, kept: { dimension, about } } };
  };
  const read = (): PatternLayoutDraft => {
    switch (layout.type) {
      case 'linear':
        return {
          kind: 'linear',
          first: direction(layout.first, expressions.first),
          second: layout.second && direction(layout.second, expressions.second),
        };
      case 'circular':
        return circular({ kind: 'center', center: centerAt(layout.center), proposed: false }, layout.center, layout);
      case 'circularAboutLine':
        return circular({ kind: 'line', line: { name: layout.axis, turn: 0 } }, layout.axis, layout);
      case 'alongCurve': {
        const { path, spacing, reverse, turned: turns, count } = layout;
        return {
          kind: 'curve',
          path: { name: path, turn: 0 },
          spacing: spacing.type,
          size: spacing.type === 'distance' ? spacing.distance : DEFAULT_LINEAR_SPACING,
          sizeExpression: expressions.distance,
          reverse,
          turned: turns,
          count,
          countExpression: expressions.first,
        };
      }
    }
  };
  return { pattern: view.name, seeds: view.seeds, layout: read(), skipped: view.skipped, changed: false };
}

/** The object of the sketch or of the model a circular pattern turns about, as the page lists it; none without one. */
function axisShown(axis: AxisDraft): NameId | null {
  return (axis.kind === 'center' ? axis.center?.shown : axis.line?.name) ?? null;
}

/** The step there is that a direction keeps: while no other direction is picked. */
export function keptByDirection({ kept, along }: DirectionDraft): KeptStep | null {
  return along === null ? kept : null;
}

/** The step there is that a circular pattern keeps: while what it turns about stays. */
export function keptByTurn({ axis, turn }: CircularDraft): KeptStep | null {
  return turn?.kept && turn.kept.about === axisShown(axis) ? turn.kept : null;
}

/** The step with the other spacing, so long that the instances stay where they are: of `count` of them. */
export function withSpacing<S extends StepDraft>(step: S, spacing: SketchSpacing, count: number): S {
  // A single instance has no step to the next: the number stays as it is.
  const steps = Math.max(count - 1, 1);
  if (spacing === step.spacing) {
    return step;
  }
  return { ...step, spacing, size: spacing === 'whole' ? step.size * steps : step.size / steps };
}

/** How a circular pattern spreads: over the full turn, by the angle from one instance to the next, or over an angle. */
export type TurnKind = 'full' | SketchSpacing;

/** How a circular layout spreads. */
export function turnKind({ turn }: CircularDraft): TurnKind {
  return turn?.spacing ?? 'full';
}

/**
 * The circular layout spread the other way, its instances where they are: a full turn becomes the angle between its
 * instances, or the angle from its first to its last.
 */
export function withTurnKind(layout: CircularDraft, kind: TurnKind): CircularDraft {
  if (kind === 'full') {
    return { ...layout, turn: null };
  }
  const { count, turn } = layout;
  const between: TurnDraft = {
    kept: null,
    reverse: false,
    size: count > MIN_INSTANCES ? FULL_TURN / count : DEFAULT_OPENING,
    spacing: 'step',
  };
  return { ...layout, turn: withSpacing(turn ?? between, kind, count) };
}

/** What a circular pattern turns about with nothing picked. */
function withoutAxis({ kind }: AxisDraft): AxisDraft {
  return kind === 'center' ? { kind, center: null, proposed: false } : { kind, line: null };
}

/** The operation that gives the dimension of a step there is its number on the page, where the user changed it. */
function sizeOps(kept: KeptStep | null, { size }: StepDraft): readonly Op[] {
  const dimension = kept?.dimension ?? null;
  return dimension === null || dimension.value === size
    ? []
    : [{ type: 'setValue', constraint: named(dimension.name), value: size }];
}

/** A direction as an operation takes it. */
function directionSpec(direction: DirectionDraft): Revived<SketchDirectionSpec> {
  const { along, reverse, size, spacing, count } = direction;
  return {
    step: keptByDirection(direction)
      ? { type: 'kept' }
      : { type: 'new', along: along && turned(named(along.name), along.turn), reverse, distance: size },
    spacing,
    count,
  };
}

/** The operations that give the dimensions of the steps that a layout keeps their numbers on the page. */
function sizesOps(layout: PatternLayoutDraft): readonly Op[] {
  if (layout.kind === 'curve') {
    return [];
  }
  if (layout.kind === 'circular') {
    return layout.turn ? sizeOps(keptByTurn(layout), layout.turn) : [];
  }
  const { first, second } = layout;
  return [first, ...(second ? [second] : [])].flatMap((direction) => sizeOps(keptByDirection(direction), direction));
}

/** The layout as an operation takes it; none while it lacks a centre or a line to turn about, or a curve. */
function layoutSpec(layout: PatternLayoutDraft): Revived<SketchPatternSpec> | null {
  if (layout.kind === 'linear') {
    const { first, second } = layout;
    return { type: 'linear', first: directionSpec(first), second: second && directionSpec(second) };
  }
  if (layout.kind === 'curve') {
    const { path, count, spacing, size, reverse, turned: turns } = layout;
    return (
      path && {
        type: 'alongCurve',
        path: turned(named(path.name), path.turn),
        count,
        spacing: spacing === 'even' ? { type: 'even' } : { type: 'distance', distance: size },
        reverse,
        turned: turns,
      }
    );
  }
  const { axis, count, turn } = layout;
  const spread: Pick<Extract<Revived<SketchPatternSpec>, { readonly type: 'circular' }>, 'count' | 'turn'> = {
    count,
    turn: turn && {
      step: keptByTurn(layout) ? { type: 'kept' } : { type: 'new', reverse: turn.reverse, angle: turn.size },
      spacing: turn.spacing,
    },
  };
  if (axis.kind === 'center') {
    return axis.center && { type: 'circular', center: axis.center.ref, ...spread };
  }
  return axis.line && { type: 'circularAboutLine', axis: turned(named(axis.line.name), axis.line.turn), ...spread };
}

/** The expressions the numbers of a layout follow, as an operation takes them. */
function expressionsOf(layout: PatternLayoutDraft): SketchPatternExpressions {
  switch (layout.kind) {
    case 'linear':
      return {
        first: layout.first.countExpression,
        second: layout.second?.countExpression ?? null,
        distance: null,
      };
    case 'circular':
      return { first: layout.countExpression, second: null, distance: null };
    case 'curve':
      return {
        first: layout.countExpression,
        second: null,
        distance: layout.spacing === 'distance' ? layout.sizeExpression : null,
      };
  }
}

/**
 * The operations that make the pattern as the page holds it, one step of the history: a new one, or the one there is
 * changed, with the numbers of the dimensions of its steps. None while it lacks something: an entity, a centre or a
 * line to turn about, a curve.
 *
 * # Preconditions
 * None; the kernel checks the numbers.
 */
export function patternOps(draft: PatternDraft): readonly Op[] | null {
  const layout = layoutSpec(draft.layout);
  if (layout === null || draft.seeds.length === 0) {
    return null;
  }
  const what = {
    seeds: draft.seeds.map((name) => named(name)),
    layout,
    expressions: expressionsOf(draft.layout),
    skipped: draft.skipped.map(({ first, second }) => ({ first, second })),
  };
  return draft.pattern === null
    ? [{ type: 'addPattern', ...what }]
    : [{ type: 'setPattern', pattern: named(draft.pattern), ...what }, ...sizesOps(draft.layout)];
}

/**
 * The draft after the history of the sketch changed under its page, e.g. by an undo: a new pattern without what the
 * sketch no longer holds, and a pattern that exists as the sketch has it now; none if that is gone.
 *
 * # Cost
 * O(entities picked), and that of `existingPattern`.
 */
export function revisedPattern(draft: PatternDraft, lookup: SketchLookup): PatternDraft | null {
  if (draft.pattern !== null) {
    const view = lookup.sketch.patterns.find(({ name }) => name === draft.pattern);
    return view ? existingPattern(view, lookup) : null;
  }
  const there = (name: NameId) =>
    lookup.entity(name) !== null || lookup.point(name) !== null || lookup.outside(name) !== null;
  const held = (direction: DirectionDraft): DirectionDraft =>
    direction.along && !there(direction.along.name) ? { ...direction, along: null } : direction;
  const { layout } = draft;
  const isAxisThere = ({ axis }: CircularDraft) => {
    const shown = axisShown(axis);
    return shown === null || there(shown);
  };
  const revised = (): PatternLayoutDraft => {
    switch (layout.kind) {
      case 'linear':
        return { ...layout, first: held(layout.first), second: layout.second && held(layout.second) };
      case 'circular':
        return { ...layout, axis: isAxisThere(layout) ? layout.axis : withoutAxis(layout.axis) };
      case 'curve':
        return { ...layout, path: layout.path && there(layout.path.name) ? layout.path : null };
    }
  };
  return { ...draft, seeds: draft.seeds.filter(there), layout: revised() };
}

/** Everything the user picked for the pattern, to emphasize in the view. */
export function patternPicks({ seeds, layout }: PatternDraft): readonly NameId[] {
  const others = () => {
    switch (layout.kind) {
      case 'linear':
        return [layout.first.along?.name, layout.second?.along?.name];
      case 'circular':
        return [axisShown(layout.axis)];
      case 'curve':
        return [layout.path?.name];
    }
  };
  return [...seeds, ...others().filter((name) => name !== undefined && name !== null)];
}

/**
 * The pattern of the page as the sketch shown has it: the one that is changed, or the new one of the preview; none
 * without a preview of it.
 *
 * # Cost
 * O(patterns · objects the preview adds).
 */
export function shownPattern(
  { pattern }: PatternDraft,
  sketch: Pick<Revived<SketchView>, 'patterns' | 'previewed'>,
): Revived<SketchPatternView> | null {
  return (
    sketch.patterns.find(({ name }) => (pattern === null ? sketch.previewed.includes(name) : name === pattern)) ?? null
  );
}

/**
 * The markers of the instances of the pattern of the page as the sketch shown has it (see `shownPattern`), the one of
 * the instance `pointed` as that under the pointer.
 *
 * # Cost
 * O(instances · skipped ones), and that of `shownPattern`.
 */
export function instanceMarks(
  draft: PatternDraft,
  sketch: Pick<Revived<SketchView>, 'patterns' | 'previewed'>,
  pointed: Index | null,
): readonly InstanceMark[] {
  return (shownPattern(draft, sketch)?.instances ?? []).map(({ index, position }) => ({
    index,
    position,
    skipped: draft.skipped.some((other) => sameInstance(other, index)),
    pointed: pointed !== null && sameInstance(pointed, index),
  }));
}

/**
 * The pattern an entity is an instance of, or a step of; none for one it repeats, which is drawn by the user, and for
 * one of no pattern.
 *
 * # Cost
 * O(patterns).
 */
export function patternMadeOf(entity: NameId, lookup: SketchLookup): NameId | null {
  return (
    lookup.entity(entity)?.instance?.pattern ??
    lookup.sketch.patterns.find((pattern) => stepsOf(pattern).includes(entity))?.name ??
    null
  );
}

/**
 * The patterns the selected objects belong to: as one of its entities, its step, an object of an instance, or the
 * pattern itself.
 *
 * # Cost
 * O(points + entities + entities repeated).
 */
export function patternsOf(
  selection: readonly NameId[],
  sketch: Revived<SketchView>,
): readonly Revived<SketchPatternView>[] {
  const selected = new Set(selection);
  const repeating = new Set(
    [...sketch.entities, ...sketch.points].flatMap(({ name, instance }) =>
      instance !== null && selected.has(name) ? [instance.pattern] : [],
    ),
  );
  return sketch.patterns.filter(
    (pattern) =>
      selected.has(pattern.name) ||
      repeating.has(pattern.name) ||
      [...pattern.seeds, ...stepsOf(pattern)].some((entity) => selected.has(entity)),
  );
}

/** A field of the page that takes what is clicked in the view. */
export interface PatternField extends ListedField<PatternDraft> {
  /**
   * The draft with what lies under the pointer picked, or taken out if the field holds it; none if it takes none of it.
   */
  pick(draft: PatternDraft, input: ToolInput, lookup: SketchLookup): PatternDraft | null;
  /** Whether a click means the curve `name`, also where an axis of the origin is drawn on it; none if not given. */
  readonly takes?: (name: NameId, lookup: SketchLookup) => boolean;
}

/** The field of the entities to repeat. */
const SEEDS: PatternField = {
  id: 'patternSeeds',
  label: 'sketch.pattern.entities',
  hint: 'sketch.pattern.entitiesHint',
  items: ({ seeds }) => seeds.map((name) => ({ kind: 'name', name })),
  remove: (draft, item) =>
    item.kind === 'name' ? changedPattern(draft, { seeds: draft.seeds.filter((name) => name !== item.name) }) : draft,
  takes: isSource,
  pick(draft, { hit }, lookup) {
    const [picked] = imageSources(hit?.kind === 'curve' || hit?.kind === 'point' ? [hit.name] : [], lookup);
    if (picked === undefined) {
      return null;
    }
    const without = draft.seeds.filter((name) => name !== picked);
    return changedPattern(draft, { seeds: without.length < draft.seeds.length ? without : [...draft.seeds, picked] });
  },
};

/** A direction of a linear pattern: the first, or the second while there is one. */
export type PatternSlot = 'first' | 'second';

/** The direction in a slot of a pattern; none for the second while there is none, and in a circular pattern. */
export function directionIn({ layout }: PatternDraft, slot: PatternSlot): DirectionDraft | null {
  return layout.kind === 'linear' ? layout[slot] : null;
}

/** The draft with the direction in `slot` changed; the draft itself where there is none. */
export function withDirection(draft: PatternDraft, slot: PatternSlot, change: Partial<DirectionDraft>): PatternDraft {
  const { layout } = draft;
  const direction = directionIn(draft, slot);
  return layout.kind === 'linear' && direction
    ? changedPattern(draft, { layout: { ...layout, [slot]: { ...direction, ...change } } })
    : draft;
}

/** The draft with a second direction or without one; a new one is vertical. */
export function withSecond(draft: PatternDraft, on: boolean): PatternDraft {
  const { layout } = draft;
  return layout.kind === 'linear'
    ? changedPattern(draft, { layout: { ...layout, second: on ? NEW_DIRECTION : null } })
    : draft;
}

/** The draft with its circular layout changed; the draft itself where it is linear. */
export function withCircular(draft: PatternDraft, change: (layout: CircularDraft) => CircularDraft): PatternDraft {
  return draft.layout.kind === 'circular' ? changedPattern(draft, { layout: change(draft.layout) }) : draft;
}

/** The draft with its layout along a curve changed; the draft itself where it is another. */
export function withCurve(draft: PatternDraft, change: (layout: CurveDraft) => CurveDraft): PatternDraft {
  return draft.layout.kind === 'curve' ? changedPattern(draft, { layout: change(draft.layout) }) : draft;
}

/** The field of the line the direction in `slot` runs along; `kept` for the hint of a direction that has a step. */
function directionField(slot: PatternSlot, kept: boolean): PatternField {
  return {
    id: slot === 'first' ? 'patternFirst' : 'patternSecond',
    label: 'pattern.direction',
    hint: kept ? 'sketch.pattern.directionHint.kept' : `sketch.pattern.directionHint.${slot}`,
    items(draft) {
      const along = directionIn(draft, slot)?.along;
      return along ? [{ kind: 'name', name: along.name }] : [];
    },
    remove: (draft) => withDirection(draft, slot, { along: null }),
    takes: isLine,
    pick(draft, { hit }, lookup) {
      const line = lineUnder(hit, lookup);
      if (line === null) {
        return null;
      }
      const before = directionIn(draft, slot)?.along;
      const again = before?.name === line.name && before.turn === line.turn;
      return withDirection(draft, slot, { along: again ? null : line });
    },
  };
}

/** What a field of the point or the line that a circular pattern turns about shows, and how it is emptied. */
const AXIS: Pick<PatternField, 'items' | 'vacant' | 'remove'> = {
  items({ layout }) {
    const name = layout.kind === 'circular' ? axisShown(layout.axis) : null;
    return name === null ? [] : [{ kind: 'name', name }];
  },
  vacant: ({ layout }) =>
    layout.kind === 'circular' &&
    (axisShown(layout.axis) === null || (layout.axis.kind === 'center' && layout.axis.proposed)),
  remove: (draft) => withCircular(draft, (layout) => ({ ...layout, axis: withoutAxis(layout.axis) })),
};

/** The field of the centre of a circular pattern, which a pick replaces. */
const CENTER: PatternField = {
  ...AXIS,
  id: 'patternCenter',
  label: 'sketch.pattern.center',
  hint: 'sketch.pattern.centerHint',
  pick(draft, input, lookup) {
    const center = centerUnder(input, lookup);
    return (
      center && withCircular(draft, (layout) => ({ ...layout, axis: { kind: 'center', center, proposed: false } }))
    );
  },
};

/** The field of the line a circular pattern of a 3D sketch turns about, which a pick replaces. */
const LINE: PatternField = {
  ...AXIS,
  id: 'patternAxis',
  label: 'pattern.axis',
  hint: 'sketch.pattern.axisHint',
  takes: isLine,
  pick(draft, { hit }, lookup) {
    const line = lineUnder(hit, lookup);
    return line && withCircular(draft, (layout) => ({ ...layout, axis: { kind: 'line', line } }));
  },
};

/** The field of the curve a pattern goes along, which a pick replaces. */
const PATH: PatternField = {
  id: 'patternPath',
  label: 'sketch.pattern.path',
  hint: 'sketch.pattern.pathHint',
  items: ({ layout }) => (layout.kind === 'curve' && layout.path ? [{ kind: 'name', name: layout.path.name }] : []),
  vacant: ({ layout }) => layout.kind === 'curve' && layout.path === null,
  remove: (draft) => withCurve(draft, (layout) => ({ ...layout, path: null })),
  takes: isPath,
  pick(draft, { hit }, lookup) {
    const path = pathUnder(hit, lookup);
    return path && withCurve(draft, (layout) => ({ ...layout, path }));
  },
};

/** The fields of the page that take picks. */
export interface PatternFields {
  readonly seeds: PatternField;
  /** That of the first direction; none in a pattern of another kind. */
  readonly first: PatternField | null;
  /** That of the second direction; none while there is none. */
  readonly second: PatternField | null;
  /**
   * That of what the instances follow: the centre, or in a 3D sketch the line, a circular pattern turns about, or the
   * curve one goes along; none in a linear pattern.
   */
  readonly guide: PatternField | null;
}

/** The fields of a pattern whose instances follow what `guide` takes. */
const following = (guide: PatternField): PatternFields => ({ seeds: SEEDS, first: null, second: null, guide });

/** The fields of the page of a pattern as it is now. */
export function patternFields({ layout }: PatternDraft): PatternFields {
  switch (layout.kind) {
    case 'linear':
      return {
        seeds: SEEDS,
        first: directionField('first', layout.first.kept !== null),
        second: layout.second && directionField('second', layout.second.kept !== null),
        guide: null,
      };
    case 'circular':
      return following(layout.axis.kind === 'center' ? CENTER : LINE);
    case 'curve':
      return following(PATH);
  }
}

/** The field with the id `id`, if the page has it now. */
export function patternField(draft: PatternDraft, id: string | null): PatternField | null {
  const { seeds, first, second, guide } = patternFields(draft);
  return [seeds, first, second, guide].find((field) => field?.id === id) ?? null;
}

/**
 * The field that takes the picks when the page of a new pattern opens: the entities while there are none, then what
 * says where the instances go.
 */
export function firstField(draft: PatternDraft): string {
  const { seeds, first, guide } = patternFields(draft);
  return (draft.seeds.length === 0 ? null : (first ?? guide))?.id ?? seeds.id;
}
