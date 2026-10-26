// Dimensions of the sketch: which constraint a pick of points and entities asks for, and its current value to start
// the input with. The values are measured on the solved sketch the kernel sent, only to prefill the editor, so that
// accepting the proposed value changes nothing; the kernel solves with whatever value the user enters.
import type { NameId } from '@purrametric/protocol';
import { named, type Op, type SketchPosition } from '@purrametric/store';

import type { OpConstraint, SketchLookup, ViewConstraint } from './sketch-model';

/** How a dimension's value is entered: millimetres, or degrees (radians on the wire). */
export type DimensionUnit = 'length' | 'angle';

/** A dimension of the sketch as the kernel sends it. */
export type ValueConstraint = Extract<ViewConstraint, { readonly value: number }>;

/** A dimension in an operation, on references. */
export type NewDimension = Extract<OpConstraint, { readonly value: number }>;

/** What a dimension being typed applies to: a new dimension, or the value of an existing one. */
export type DimensionTarget =
  | { readonly kind: 'new'; readonly constraint: NewDimension }
  | { readonly kind: 'existing'; readonly constraint: NameId };

/** A dimension about to be added or changed, with its current value. */
export interface DimensionDraft {
  readonly target: DimensionTarget;
  readonly unit: DimensionUnit;
  /** The current value on the wire: millimetres or radians. */
  readonly value: number;
}

/** A point or an entity picked for a dimension. */
export type DimensionPick =
  { readonly kind: 'point'; readonly name: NameId } | { readonly kind: 'entity'; readonly name: NameId };

/**
 * Below this sine of the angle between two lines they count as parallel, and a pick of both asks for their distance
 * instead of their angle. A thousandth (about 0.06°) is far below any angle a user dimensions on purpose and far
 * above the noise of a solved sketch.
 */
export const PARALLEL_SINE = 1e-3;

/** Whether a constraint is a dimension. */
export function isDimension(constraint: ViewConstraint): constraint is ValueConstraint {
  return 'value' in constraint;
}

/** The unit a kind of dimension is entered in. */
export function unitOf(type: ValueConstraint['type']): DimensionUnit {
  return type === 'angle' || type === 'arcAngle' ? 'angle' : 'length';
}

/** A value on the wire in the unit it is entered in: degrees for angles, millimetres otherwise. */
export function displayValue(unit: DimensionUnit, value: number): number {
  return unit === 'angle' ? (value * 180) / Math.PI : value;
}

/** The value on the wire of an entered value: radians for angles, millimetres otherwise. */
export function wireValue(unit: DimensionUnit, entered: number): number {
  return unit === 'angle' ? (entered * Math.PI) / 180 : entered;
}

/** The draft that changes the value of an existing dimension. */
export function existingDimension(name: NameId, constraint: ValueConstraint): DimensionDraft {
  return { target: { kind: 'existing', constraint: name }, unit: unitOf(constraint.type), value: constraint.value };
}

/**
 * The batch that applies a value to a draft: the new dimension with the value, or `SetValue` on the existing one,
 * which keeps its name.
 *
 * # Preconditions
 * `value` is on the wire (millimetres or radians).
 */
export function dimensionOps(draft: DimensionDraft, value: number): readonly Op[] {
  const { target } = draft;
  return target.kind === 'new'
    ? [{ type: 'addConstraint', constraint: { ...target.constraint, value } }]
    : [{ type: 'setValue', constraint: named(target.constraint), value }];
}

/**
 * The dimension a pick asks for, with the current value, or none if the pick does not make one (yet):
 *
 * - a circle: its diameter; an arc: its radius;
 * - a line and `complete`: its length;
 * - two points: their distance; a point and a line: the point's distance from the line;
 * - two lines: their angle, or their distance if they are parallel.
 *
 * # Preconditions
 * The picked names are objects of the sketch of `lookup`.
 */
export function dimensionFor(
  picks: readonly DimensionPick[],
  lookup: SketchLookup,
  complete: boolean,
): DimensionDraft | null {
  const [first, second] = picks;
  if (!first) {
    return null;
  }
  if (!second) {
    return single(first, lookup, complete);
  }
  if (first.kind === 'point' && second.kind === 'point') {
    return pointDistance(first.name, second.name, lookup);
  }
  if (first.kind === 'entity' && second.kind === 'entity') {
    return lineLine(first.name, second.name, lookup);
  }
  const point = first.kind === 'point' ? first.name : second.name;
  const line = first.kind === 'entity' ? first.name : second.name;
  return pointLine(point, line, lookup);
}

function single(pick: DimensionPick, lookup: SketchLookup, complete: boolean): DimensionDraft | null {
  if (pick.kind !== 'entity') {
    return null;
  }
  const geometry = lookup.entity(pick.name)?.geometry;
  if (geometry?.type === 'circle') {
    return length({ type: 'diameter', circle: named(pick.name), value: 2 * geometry.radius });
  }
  if (geometry?.type === 'arc') {
    const radius = distance(lookup.position(geometry.center), lookup.position(geometry.start));
    return radius === null ? null : length({ type: 'radius', circle: named(pick.name), value: radius });
  }
  if (geometry?.type === 'line' && complete) {
    return pointDistance(geometry.start, geometry.end, lookup);
  }
  return null;
}

function pointDistance(a: NameId, b: NameId, lookup: SketchLookup): DimensionDraft | null {
  const value = distance(lookup.position(a), lookup.position(b));
  return value === null ? null : length({ type: 'pointPointDistance', a: named(a), b: named(b), value });
}

function pointLine(point: NameId, line: NameId, lookup: SketchLookup): DimensionDraft | null {
  const segment = lineEnds(line, lookup);
  const p = lookup.position(point);
  if (!segment || !p) {
    return null;
  }
  const [a, b] = segment;
  const direction = sub(b, a);
  const span = Math.hypot(direction[0], direction[1]);
  if (span === 0) {
    return null;
  }
  const value = Math.abs(cross(direction, sub(p, a))) / span;
  return length({ type: 'pointLineDistance', point: named(point), line: named(line), value });
}

function lineLine(lineA: NameId, lineB: NameId, lookup: SketchLookup): DimensionDraft | null {
  const first = lineEnds(lineA, lookup);
  const second = lineEnds(lineB, lookup);
  if (!first || !second) {
    return null;
  }
  const u = sub(first[1], first[0]);
  const v = sub(second[1], second[0]);
  const lengths = Math.hypot(u[0], u[1]) * Math.hypot(v[0], v[1]);
  if (lengths === 0) {
    return null;
  }
  const sine = cross(u, v) / lengths;
  if (Math.abs(sine) < PARALLEL_SINE) {
    const span = Math.hypot(u[0], u[1]);
    const value = Math.abs(cross(u, sub(second[0], first[0]))) / span;
    return length({ type: 'lineLineDistance', lineA: named(lineA), lineB: named(lineB), value });
  }
  const angle = Math.atan2(Math.abs(cross(u, v)), u[0] * v[0] + u[1] * v[1]);
  return {
    target: { kind: 'new', constraint: { type: 'angle', lineA: named(lineA), lineB: named(lineB), value: angle } },
    unit: 'angle',
    value: angle,
  };
}

function length(constraint: NewDimension): DimensionDraft {
  return { target: { kind: 'new', constraint }, unit: 'length', value: constraint.value };
}

function lineEnds(line: NameId, lookup: SketchLookup): readonly [SketchPosition, SketchPosition] | null {
  const geometry = lookup.entity(line)?.geometry;
  if (geometry?.type !== 'line') {
    return null;
  }
  const a = lookup.position(geometry.start);
  const b = lookup.position(geometry.end);
  return a && b ? [a, b] : null;
}

function distance(a: SketchPosition | null, b: SketchPosition | null): number | null {
  return a && b ? Math.hypot(b[0] - a[0], b[1] - a[1]) : null;
}

function sub(a: SketchPosition, b: SketchPosition): readonly [number, number] {
  return [a[0] - b[0], a[1] - b[1]];
}

function cross(u: readonly [number, number], v: readonly [number, number]): number {
  return u[0] * v[1] - u[1] * v[0];
}
