// The geometric constraints the user adds to selected objects of the sketch: which kinds a selection allows, and the
// constraints they make.
import type { NameId } from '@purrametric/protocol';
import { named } from '@purrametric/store';

import { isRound, type OpConstraint, type SketchLookup } from './sketch-model';

/** The constraints the sketcher offers on a selection. */
export type ConstraintKind =
  | 'horizontal'
  | 'vertical'
  | 'parallel'
  | 'perpendicular'
  | 'tangent'
  | 'equalLength'
  | 'equalRadius'
  | 'pointOnCurve'
  | 'fix';

/** The constraint kinds, in the order the sketcher lists them. */
export const CONSTRAINT_KINDS: readonly ConstraintKind[] = [
  'horizontal',
  'vertical',
  'parallel',
  'perpendicular',
  'tangent',
  'equalLength',
  'equalRadius',
  'pointOnCurve',
  'fix',
];

/** A selection sorted by kind of object. */
interface Parts {
  readonly points: readonly NameId[];
  readonly lines: readonly NameId[];
  readonly rounds: readonly NameId[];
  /** Lines, circles and arcs. */
  readonly curves: readonly NameId[];
  /** Whether the selection holds anything else (constraints, point entities). */
  readonly other: boolean;
}

function parts(selection: readonly NameId[], lookup: SketchLookup): Parts {
  const points: NameId[] = [];
  const lines: NameId[] = [];
  const rounds: NameId[] = [];
  let other = false;
  for (const name of selection) {
    const geometry = lookup.entity(name)?.geometry;
    if (lookup.point(name)) {
      points.push(name);
    } else if (geometry?.type === 'line') {
      lines.push(name);
    } else if (geometry && isRound(geometry)) {
      rounds.push(name);
    } else {
      other = true;
    }
  }
  return { points, lines, rounds, curves: [...lines, ...rounds], other };
}

/**
 * The constraints of a kind on a selection, or none if the selection does not allow the kind:
 *
 * - horizontal, vertical: one or more lines (each), or two points;
 * - parallel, perpendicular, equal length: two lines;
 * - tangent: two curves, at least one of them round;
 * - equal radius: two circles or arcs;
 * - point on curve: a point and a curve;
 * - fix: one or more points (each).
 *
 * # Cost
 * O(selection).
 */
export function constraintsFor(
  kind: ConstraintKind,
  selection: readonly NameId[],
  lookup: SketchLookup,
): readonly OpConstraint[] {
  const { points, lines, rounds, curves, other } = parts(selection, lookup);
  if (other || selection.length === 0) {
    return [];
  }
  const [lineA, lineB] = lines;
  const [point] = points;
  switch (kind) {
    case 'horizontal':
    case 'vertical':
      return alignment(kind, points, lines);
    case 'parallel':
    case 'perpendicular':
    case 'equalLength':
      return lines.length === 2 && selection.length === 2 && lineA !== undefined && lineB !== undefined
        ? [{ type: kind, lineA: named(lineA), lineB: named(lineB) }]
        : [];
    case 'tangent': {
      const [curveA, curveB] = curves;
      return curves.length === 2 &&
        selection.length === 2 &&
        rounds.length > 0 &&
        curveA !== undefined &&
        curveB !== undefined
        ? [{ type: 'tangent', curveA: named(curveA), curveB: named(curveB) }]
        : [];
    }
    case 'equalRadius': {
      const [roundA, roundB] = rounds;
      return rounds.length === 2 && selection.length === 2 && roundA !== undefined && roundB !== undefined
        ? [{ type: 'equalRadius', a: named(roundA), b: named(roundB) }]
        : [];
    }
    case 'pointOnCurve': {
      const [curve] = curves;
      return points.length === 1 && curves.length === 1 && point !== undefined && curve !== undefined
        ? [{ type: 'pointOnCurve', point: named(point), curve: named(curve) }]
        : [];
    }
    case 'fix':
      return points.length === selection.length ? points.map((fixed) => ({ type: 'fix', point: named(fixed) })) : [];
  }
}

function alignment(
  kind: 'horizontal' | 'vertical',
  points: readonly NameId[],
  lines: readonly NameId[],
): readonly OpConstraint[] {
  const [a, b] = points;
  if (points.length === 2 && lines.length === 0 && a !== undefined && b !== undefined) {
    return [{ type: kind === 'horizontal' ? 'horizontalPoints' : 'verticalPoints', a: named(a), b: named(b) }];
  }
  if (points.length === 0 && lines.length > 0) {
    return lines.map((line) => ({
      type: kind === 'horizontal' ? 'horizontalLine' : 'verticalLine',
      line: named(line),
    }));
  }
  return [];
}
