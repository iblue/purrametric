// Dimensions of the sketch: the drafts of a value as the user types it (of a dimension, or of the distance of an offset
// of geometry taken from the model, new or existing) and where it is typed, and, for the smart dimension, which of the
// dimensions the kernel offers for a pick the pointer points at, and the operations that place it. The kernel measures
// every candidate (its value, the points it is drawn between), so that placing one changes no geometry; the UI only
// chooses among them by where the pointer is, as it chooses what to hover.
import type { DimensionCandidate, NameId, Revived, SketchDerivationView } from '@purrametric/protocol';
import { named, type Op, type SketchPosition } from '@purrametric/store';
import { type ScreenPoint, vec3 } from '@purrametric/viewer/api';

import type { ValueRange } from '../../features/expression';
import type { MessageKey } from '../../i18n/i18n';

import { inSectorAbout } from './dimension-geometry';
import { AXES } from './space';
import type { OpConstraint, ViewConstraint } from './sketch-model';

/** A dimension of the sketch as the kernel sends it. */
export type ValueConstraint = Extract<ViewConstraint, { readonly value: number }>;

/** What an offset is taken from: curves of the sketch itself, and objects of the model before it; at least one. */
export interface OffsetSources {
  readonly entities: readonly NameId[];
  readonly sources: readonly NameId[];
}

/** A dimension in an operation, on references. */
export type NewDimension = Extract<OpConstraint, { readonly value: number }>;

/**
 * What a value being typed applies to: a new dimension, the value of an existing one, the distance of a new offset
 * (Offset Entities) of `entities` of the sketch and of `sources` of the model before it, or that of an existing offset,
 * which keeps its name and the names of what it yields. The sign of a distance chooses the side.
 */
export type DimensionTarget =
  | { readonly kind: 'new'; readonly constraint: NewDimension }
  | { readonly kind: 'existing'; readonly constraint: NameId }
  | ({ readonly kind: 'offset'; readonly construction: boolean } & OffsetSources)
  | { readonly kind: 'existingOffset'; readonly derivation: NameId };

/**
 * Where the editor of a value shows: in the 3D view at a point, in CSS pixels of the viewport (a dimension placed or
 * picked there), or as a page of the feature settings under the command that asks for the value, which has no point
 * of the view to open at.
 */
export type ValuePlace =
  { readonly kind: 'view'; readonly at: ScreenPoint } | { readonly kind: 'page'; readonly command: string };

/** The page the distance of an offset is typed on, new or existing: that of Offset Entities. */
export const OFFSET_PAGE: ValuePlace = { kind: 'page', command: 'offsetEntities' };

/**
 * The distance an offset proposes when its editor opens, in millimetres: a round size the user overwrites, small
 * against common parts so that the preview stays near what is offset.
 */
export const DEFAULT_OFFSET = 5;

/** A dimension about to be added or changed, with its current value. */
export interface DimensionDraft {
  readonly target: DimensionTarget;
  /** What the editor asks for. */
  readonly title: MessageKey;
  readonly unit: 'length' | 'angle' | 'factor';
  /** The values the editor accepts (the size of a distance of an offset, whose sign is its side). */
  readonly range: ValueRange;
  /** The current value on the wire: millimetres or radians. */
  readonly value: number;
  /** The expression of variables an existing dimension follows; none if it follows none, and for every other draft. */
  readonly expression: string | null;
}

/** Whether a constraint, of the sketch or in an operation, is a dimension. */
export function isDimension<C extends ViewConstraint | OpConstraint>(
  constraint: C,
): constraint is Extract<C, { readonly value: number }> {
  return 'value' in constraint;
}

/**
 * The unit a kind of dimension is entered in: an angle, a ratio of two lengths (a fullness) as a factor, else a length.
 */
export function unitOf(type: ValueConstraint['type']): DimensionDraft['unit'] {
  switch (type) {
    case 'angle':
    case 'arcAngle':
      return 'angle';
    case 'distanceRatio':
    case 'curveFraction':
    case 'rho':
      return 'factor';
    case 'pointPointDistance':
    case 'horizontalDistance':
    case 'verticalDistance':
    case 'depthDistance':
    case 'pointLineDistance':
    case 'lineLineDistance':
    case 'radius':
    case 'diameter':
      return 'length';
  }
}

/**
 * The values a kind of dimension is entered in: a length, a radius and a diameter above 0; the angle between two lines
 * above 0 and below a half turn, the angle between two directions; the opening angle of an arc above 0 and below a full
 * turn; the place on a curve and the fullness of a conic between 0 and 1. The kernel checks the value again against the
 * range of its dimension.
 */
export function rangeOf(type: ValueConstraint['type']): ValueRange {
  switch (type) {
    case 'angle':
      return 'belowHalfTurn';
    case 'arcAngle':
      return 'belowFullTurn';
    case 'pointPointDistance':
    case 'horizontalDistance':
    case 'verticalDistance':
    case 'depthDistance':
    case 'pointLineDistance':
    case 'lineLineDistance':
    case 'radius':
    case 'diameter':
    case 'distanceRatio':
      return 'positive';
    case 'curveFraction':
    case 'rho':
      return 'fraction';
  }
}

/**
 * The draft that changes the value of an existing dimension, which follows `expression` (none if it follows none).
 *
 * # Preconditions
 * None.
 */
export function existingDimension(
  name: NameId,
  constraint: ValueConstraint,
  expression: string | null,
): DimensionDraft {
  const { type, value } = constraint;
  return {
    target: { kind: 'existing', constraint: name },
    title: type === 'rho' ? 'dimension.title.rho' : `dimension.title.${unitOf(type)}`,
    unit: unitOf(type),
    range: rangeOf(type),
    value,
    expression,
  };
}

/** The draft of the distance of an offset of `of`, starting at `DEFAULT_OFFSET`. */
export function offsetDraft(of: OffsetSources, construction: boolean): DimensionDraft {
  return {
    target: { kind: 'offset', ...of, construction },
    title: 'dimension.title.offset',
    unit: 'length',
    range: 'positive',
    value: DEFAULT_OFFSET,
    expression: null,
  };
}

/**
 * The draft that changes the distance of an existing offset, starting at its distance; none for a derivation of
 * another kind, and for a held one (of a copy), which keeps what it yields and takes no new distance.
 */
export function existingOffsetDraft(derivation: Revived<SketchDerivationView>): DimensionDraft | null {
  const { kind } = derivation;
  return kind.type === 'offset' && !derivation.held
    ? {
        target: { kind: 'existingOffset', derivation: derivation.name },
        title: 'dimension.title.offset',
        unit: 'length',
        range: 'positive',
        value: kind.distance,
        expression: null,
      }
    : null;
}

/** Whether a draft has a side besides its value: the distance of an offset, whose sign on the wire is the side. */
export function isSigned(draft: DimensionDraft): boolean {
  return draft.target.kind === 'offset' || draft.target.kind === 'existingOffset';
}

/**
 * The batch that applies a value to a draft: the new dimension with the value, `SetValue` on the existing one, which
 * keeps its name, the offset by the value, one of the curves of the sketch and one of the objects of the model, or the
 * existing offset changed to the value.
 *
 * # Preconditions
 * `value` is on the wire (millimetres or radians).
 */
export function dimensionOps(draft: DimensionDraft, value: number): readonly Op[] {
  const { target } = draft;
  switch (target.kind) {
    case 'new':
      return [{ type: 'addConstraint', constraint: { ...target.constraint, value } }];
    case 'existing':
      return [{ type: 'setValue', constraint: named(target.constraint), value }];
    case 'offset': {
      const { entities, sources, construction } = target;
      const ofSketch: Op = { type: 'offsetEntities', entities: entities.map(named), distance: value, construction };
      const ofModel: Op = {
        type: 'derive',
        kind: { type: 'offset', distance: value },
        sources: [...sources],
        construction,
      };
      return [...(entities.length > 0 ? [ofSketch] : []), ...(sources.length > 0 ? [ofModel] : [])];
    }
    case 'existingOffset':
      return [
        { type: 'setDerivationKind', derivation: named(target.derivation), kind: { type: 'offset', distance: value } },
      ];
  }
}

/**
 * The batch that makes the dimension of `draft` follow the expression `text` as typed: a new one placed with the
 * draft's value and then given the expression, an existing one given it; the kernel evaluates it within the edit and
 * keeps it only if it names a variable. None for the distance of an offset, which follows no expression.
 *
 * # Preconditions
 * None.
 */
export function dimensionExpressionOps(draft: DimensionDraft, text: string): readonly Op[] | null {
  const { target } = draft;
  switch (target.kind) {
    case 'new':
      return [
        { type: 'addConstraint', constraint: { ...target.constraint, value: draft.value } },
        { type: 'setExpression', constraint: { type: 'created', op: 0, index: 0 }, expression: text },
      ];
    case 'existing':
      return [{ type: 'setExpression', constraint: named(target.constraint), expression: text }];
    case 'offset':
    case 'existingOffset':
      return null;
  }
}

/** A dimension the kernel offers for a pick, measured. */
export type Candidate = Revived<DimensionCandidate>;

/** The distances along the x, y and z axis of the sketch, by the index of the axis. */
const AXIS_DISTANCES = ['horizontalDistance', 'verticalDistance', 'depthDistance'] as const;

/** Whether `at` lies strictly between `p` and `q`. */
function between(p: number, q: number, at: number): boolean {
  return Math.min(p, q) < at && at < Math.max(p, q);
}

/**
 * The candidate the pointer at `cursor` points at, as a smart dimension chooses it; the first one without a cursor:
 *
 * - of a distance between two points: horizontal if the pointer is above or below the pair (between them in x but
 *   not in y), vertical if it is beside them, aligned elsewhere; aligned if the chosen one is not offered;
 * - of an angle: the angle if the pointer lies in its sector or in the opposite one, else its supplement;
 * - otherwise the first, which the kernel orders: the diameter of a circle, the radius of an arc.
 *
 * # Preconditions
 * `candidates` are the kernel's for one pick, in its order.
 */
export function chooseCandidate(candidates: readonly Candidate[], cursor: SketchPosition | null): Candidate | null {
  const [first] = candidates;
  if (first === undefined || cursor === null) {
    return first ?? null;
  }
  const of = (type: ValueConstraint['type']) => candidates.find((c) => c.constraint.type === type);
  const aligned = of('pointPointDistance');
  const linear = aligned?.dimension.geometry;
  if (aligned !== undefined && linear?.type === 'linear') {
    const inside = AXES.filter((axis) => between(linear.a[axis], linear.b[axis], cursor[axis])).map(
      (axis) => AXIS_DISTANCES[axis],
    );
    const [only] = inside;
    return (inside.length === 1 && only !== undefined ? of(only) : aligned) ?? aligned;
  }
  const angle = candidates.find((c) => c.constraint.type === 'angle' && !c.constraint.supplementary);
  const supplement = candidates.find((c) => c.constraint.type === 'angle' && c.constraint.supplementary);
  const sector = angle?.dimension.geometry;
  if (angle !== undefined && supplement !== undefined && sector?.type === 'angular') {
    const { vertex, from, sweep, normal } = sector;
    const w = vec3.sub(cursor, vertex);
    return inSectorAbout(w, from, sweep, normal) || inSectorAbout(w, vec3.scale(from, -1), sweep, normal)
      ? angle
      : supplement;
  }
  return first;
}

/**
 * The batch that places a candidate with its label at `label` (in the sketch's coordinates): the dimension with the
 * value it measures, which changes no geometry, on the references the kernel gave it (a pick on another turn of a
 * Surface Sketch as its copy there), and its label as the offset from the dimension's anchor.
 *
 * # Preconditions
 * The candidate is a dimension.
 */
export function placementOps(candidate: Candidate, label: SketchPosition): readonly Op[] {
  const { constraint, dimension } = candidate;
  if (!isDimension(constraint)) {
    return [];
  }
  return [
    { type: 'addConstraint', constraint },
    {
      type: 'setLabel',
      constraint: { type: 'created', op: 0, index: 0 },
      label: vec3.sub(label, dimension.anchor),
    },
  ];
}
