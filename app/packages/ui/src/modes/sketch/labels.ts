// The labels the sketch painter writes, in a language: the symbols of constraints and alignments, and the values of
// dimensions with their units.
import { displayValue } from '../../features/expression';
import { type Locale, type MessageKey, translate } from '../../i18n/i18n';
import { unitOf, type ValueConstraint } from './dimensions';
import type { ViewConstraint } from './sketch-model';
import type { SketchLabels } from './painter';

/** The key of the symbol of a geometric constraint, or none for a dimension. */
function glyphKey(constraint: ViewConstraint): MessageKey | null {
  switch (constraint.type) {
    case 'horizontalLine':
    case 'horizontalPoints':
      return 'glyph.horizontal';
    case 'verticalLine':
    case 'verticalPoints':
      return 'glyph.vertical';
    case 'parallel':
      return 'glyph.parallel';
    case 'perpendicular':
      return 'glyph.perpendicular';
    case 'collinear':
      return 'glyph.collinear';
    case 'tangent':
      return 'glyph.tangent';
    case 'concentric':
      return 'glyph.concentric';
    case 'equalLength':
    case 'equalRadius':
      return 'glyph.equal';
    case 'midpoint':
      return 'glyph.midpoint';
    case 'symmetric':
      return 'glyph.symmetric';
    case 'pointOnCurve':
      return 'glyph.pointOnCurve';
    case 'fix':
      return 'glyph.fix';
    case 'pointPointDistance':
    case 'pointLineDistance':
    case 'lineLineDistance':
    case 'horizontalDistance':
    case 'verticalDistance':
    case 'angle':
    case 'radius':
    case 'diameter':
    case 'arcAngle':
      return null;
  }
}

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
    case 'pointPointDistance':
    case 'pointLineDistance':
    case 'lineLineDistance':
      return 'constraint.distance';
    case 'parallel':
    case 'perpendicular':
    case 'collinear':
    case 'tangent':
    case 'concentric':
    case 'equalLength':
    case 'equalRadius':
    case 'midpoint':
    case 'symmetric':
    case 'pointOnCurve':
    case 'fix':
    case 'horizontalDistance':
    case 'verticalDistance':
    case 'angle':
    case 'radius':
    case 'diameter':
    case 'arcAngle':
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
      return 'dimension.length';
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
    glyph(constraint) {
      const key = glyphKey(constraint);
      return key === null ? null : translate(locale, key);
    },
    dimension: (constraint) =>
      translate(locale, dimensionKey(constraint), {
        value: displayValue(unitOf(constraint.type), constraint.value),
      }),
    inference: (kind) => translate(locale, `glyph.${kind}`),
  };
}
