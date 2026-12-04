// The texts of the sketch in a language: the names of the kinds of constraints, and the values of dimensions with their
// units, which the sketch painter writes.
import { displayValue } from '../../features/expression';
import { formatTurn, type Locale, type MessageKey, translate } from '../../i18n/i18n';
import { unitOf, type ValueConstraint } from './dimensions';
import type { ViewConstraint } from './sketch-model';
import type { SketchLabels } from './painter';

/**
 * The key of the name of a constraint's kind, e.g. `Tangent` or `Radius`: the label of the command that adds it, where
 * there is one (both alignments of a kind share theirs), else a name of its own.
 */
export function constraintKindKey(constraint: ViewConstraint): MessageKey {
  switch (constraint.type) {
    case 'horizontalLine':
    case 'horizontalPoints':
      return 'constraint.horizontal';
    case 'verticalLine':
    case 'verticalPoints':
      return 'constraint.vertical';
    case 'depthLine':
    case 'depthPoints':
      return 'constraint.depth';
    case 'pointOnPlane':
    case 'lineOnPlane':
      return 'constraint.onPlane';
    case 'pointPointDistance':
    case 'pointLineDistance':
    case 'lineLineDistance':
      return 'constraint.distance';
    case 'parallel':
    case 'perpendicular':
    case 'collinear':
    case 'tangent':
    case 'curvatureContinuous':
    case 'g3':
    case 'concentric':
    case 'equalLength':
    case 'equalRadius':
    case 'midpoint':
    case 'symmetric':
    case 'pointOnCurve':
    case 'fix':
    case 'horizontalDistance':
    case 'verticalDistance':
    case 'depthDistance':
    case 'angle':
    case 'radius':
    case 'diameter':
    case 'arcAngle':
    case 'distanceRatio':
    case 'curveFraction':
      return `constraint.${constraint.type}`;
  }
}

/** The key of a dimension's text by the kind of value. */
function dimensionKey(constraint: ValueConstraint): MessageKey {
  switch (constraint.type) {
    case 'diameter':
      return 'dimension.diameter';
    case 'radius':
      return 'dimension.radius';
    case 'angle':
    case 'arcAngle':
      return 'dimension.angle';
    case 'pointPointDistance':
    case 'pointLineDistance':
    case 'lineLineDistance':
    case 'horizontalDistance':
    case 'verticalDistance':
    case 'depthDistance':
      return 'dimension.length';
    case 'distanceRatio':
    case 'curveFraction':
      return 'dimension.ratio';
  }
}

/**
 * The labels in a language.
 *
 * # Preconditions
 * None.
 */
export function sketchLabels(locale: Locale): SketchLabels {
  return {
    dimension: (constraint) =>
      translate(locale, dimensionKey(constraint), {
        value: displayValue(unitOf(constraint.type), constraint.value),
      }),
    workPlane: (plane) => translate(locale, `sketch.workPlane.${plane}`),
    turn: (turn) => formatTurn(locale, turn),
  };
}
