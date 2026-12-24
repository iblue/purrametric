// The texts of the sketch in a language: the names of the kinds of constraints, and the values of dimensions with their
// units, which the sketch painter writes; and what the status line says of the flat of a Surface Sketch.
import { displayValue } from '../../features/expression';
import type { Revived, SurfaceSketchView } from '@purrametric/protocol';
import type { StrainQuantity } from '@purrametric/viewer/api';

import { formatTurn, type Locale, type MessageKey, pluralKey, translate } from '../../i18n/i18n';
import { unitOf, type ValueConstraint } from './dimensions';
import type { ViewConstraint } from './sketch-model';
import type { SketchLabels } from './painter';
import { largestChange } from './strain-tint';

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
    case 'equalDistance':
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
    case 'rho':
      return `constraint.${constraint.type}`;
  }
}

/** The key of a dimension's text by the kind of value. */
function dimensionKey(type: ValueConstraint['type']): MessageKey {
  switch (type) {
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
    case 'rho':
      return 'dimension.rho';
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
    dimension: (constraint, driven) => {
      const text = translate(locale, dimensionKey(constraint.type), {
        value: displayValue(unitOf(constraint.type), constraint.value),
      });
      return driven ? translate(locale, 'dimension.driven', { dimension: text }) : text;
    },
    workPlane: (plane) => translate(locale, `sketch.workPlane.${plane}`),
    turn: (turn) => formatTurn(locale, turn),
  };
}

/**
 * What the flat of a Surface Sketch is, for the status line: how many Faces it lays out, whether every length on them is
 * true in the flat or by how much the lengths change at most and, where the flat changes angles, the angles, and
 * whether it goes around.
 *
 * # Preconditions
 * None.
 */
export function flatStatus(locale: Locale, surface: Revived<SurfaceSketchView>): string {
  const faces = translate(locale, pluralKey(locale, 'sketch.flat.faces', surface.faceCount), {
    count: surface.faceCount,
  });
  const percent = surface.largestStrain === null ? null : displayValue('percent', surface.largestStrain);
  const angles = largestChange(surface, 'angle');
  const flat =
    percent === null
      ? translate(locale, 'sketch.flat.true', { faces })
      : angles === null
        ? translate(locale, 'sketch.flat.strained', { faces, percent })
        : translate(locale, 'sketch.flat.strainedAngles', { faces, percent, degrees: displayValue('angle', angles) });
  return surface.goesAround ? translate(locale, 'sketch.flat.around', { flat }) : flat;
}

/**
 * The largest change the strain tint shows fully, for its legend: a percentage for lengths, degrees for angles.
 *
 * # Preconditions
 * None.
 */
export function strainLegendMark(locale: Locale, quantity: StrainQuantity, largest: number): string {
  return translate(locale, `strain.largest.${quantity}`, {
    value: displayValue(quantity === 'length' ? 'percent' : 'angle', largest),
  });
}

/**
 * What the UI calls a constraint: the name of its kind with its own `name`, which tells it from others of the kind, e.g.
 * `Tangent Constraint 2`.
 */
export function constraintLabel(locale: Locale, constraint: ViewConstraint, name: string): string {
  return translate(locale, 'sketch.constraintNamed', { kind: translate(locale, constraintKindKey(constraint)), name });
}
