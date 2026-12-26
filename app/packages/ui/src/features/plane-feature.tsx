// The plane feature: a construction plane, made in one of eight ways: parallel to a plane at a distance or through a
// point, through three points, perpendicular to a line or a curve through a point, the plane curves lie in, in the
// middle of planes, a line or two points, or through a line at an angle. With the normal reversed if the user wants. A
// new plane takes objects in any order and the kernel finds the way; the user can choose another one, whose objects each
// have a field. Its commands (a new plane, hide or show it), its distance or angle as a mark to drag in the 3D view, and
// how it is placed on a plane from the context menu.
import type { FeatureParameter, PlaneDefinition, PlaneMiddle, Revived } from '@purrametric/protocol';
import type { AppState, DraftPick, DraftPicks } from '@purrametric/store';

import { command, inModel } from '../commands/command';
import { useAppState, useTranslate, useUiContext } from '../context';
import {
  CheckField,
  ChoiceField,
  type ChoiceOption,
  DirectionToggle,
  MeasureField,
  Section,
  SelectionBox,
  ValueRow,
} from './fields';
import {
  type FeatureFromPicks,
  type FeatureMeasures,
  type FeatureModule,
  type FeaturePageProps,
  ghostPreview,
  nameListField,
  openPage,
  optionalNameField,
  type PickedItem,
  type PickedObject,
  type SelectionField,
  type SpecOf,
  ON_BOTH_TABS,
} from './feature-module';
import type { MessageKey } from '../i18n/i18n';
import { hideCommands, ofKinds } from './hiding';
import { type Axis, axisChoiceField, WorldAxisField } from './pattern';
import { changePicks, draftPicks, eachOnce, pickedObject, pickOfItem, picksField, selectedPicks } from './picks';
import {
  canStandOn,
  type Choice,
  DEFAULT_PLANE_CHOICE,
  DEFAULT_POINT_CHOICE,
  isRoundFace,
  pickedChoice,
  pickedPoint,
  planeChoiceField,
  POINT_KINDS,
  pointChoiceField,
  type PointPick,
  samePlane,
  startingChoice,
} from './plane-choice';

type PlaneSpec = SpecOf<'plane'>;
type Definition = Revived<PlaneDefinition>;
type Middle = Revived<PlaneMiddle>;
type From = Extract<Definition, { type: 'atAngle' }>['from'];

/** How a construction plane is made, as its parameters have it. */
export type PlaneKind = Definition['type'];

/** Of what a plane in the middle is made, as its parameters have it. */
export type MiddleKind = Middle['type'];

/**
 * The distance of a new plane from its base in millimetres: apart from the base far enough to be told from it on a part
 * of usual size. The page also takes 0, the plane of the base itself, as the kernel does (e.g. a plane on a face to
 * sketch on or to measure from); a negative distance is the reverse button.
 */
export const DEFAULT_PLANE_DISTANCE = 10;

/**
 * The angle of a new plane about its line in radians: a right angle, the most usual angle of such a plane. The page also
 * takes 0, the plane the angle is measured from, as the kernel does; a negative angle is the reverse button.
 */
export const DEFAULT_PLANE_ANGLE = Math.PI / 2;

/** The ways to make a plane from picks, in the order the page lists them. */
const KIND_OPTIONS: readonly ChoiceOption<PlaneKind>[] = [
  { value: 'offset', label: 'plane.kind.offset' },
  { value: 'throughPoint', label: 'plane.kind.throughPoint' },
  { value: 'threePoints', label: 'plane.kind.threePoints' },
  { value: 'normalToLine', label: 'plane.kind.normalToLine' },
  { value: 'normalToCurve', label: 'plane.kind.normalToCurve' },
  { value: 'ofCurves', label: 'plane.kind.ofCurves' },
  { value: 'middle', label: 'plane.kind.middle' },
  { value: 'atAngle', label: 'plane.kind.atAngle' },
];

/**
 * The kind of a plane taken in context: a value, not made of objects the page could pick, so it is listed only while it
 * is the plane's kind; choosing another kind replaces it.
 */
const FIXED_OPTION: ChoiceOption<PlaneKind> = { value: 'fixed', label: 'plane.kind.fixed' };

const MIDDLE_OPTIONS: readonly ChoiceOption<MiddleKind>[] = [
  { value: 'planes', label: 'plane.middle.planes' },
  { value: 'line', label: 'plane.middle.line' },
  { value: 'points', label: 'plane.middle.points' },
];

/** The parameters with the definition `definition`. */
function withDefinition(spec: PlaneSpec, definition: Definition): PlaneSpec {
  return { ...spec, definition };
}

/**
 * A part of a definition of the type `type` as a page field reads and writes it: `get` of the definition, `set` to a new
 * one. On parameters of another definition `get` gives `missing` and `set` changes nothing; the fields of a page are
 * those of its definition, so that does not occur on the page.
 */
function partOf<K extends PlaneKind, V>(
  type: K,
  missing: V,
  get: (definition: Extract<Definition, { type: K }>) => V,
  set: (definition: Extract<Definition, { type: K }>, value: V) => Extract<Definition, { type: K }>,
): { readonly get: (spec: PlaneSpec) => V; readonly set: (spec: PlaneSpec, value: V) => PlaneSpec } {
  const isOf = (definition: Definition): definition is Extract<Definition, { type: K }> => definition.type === type;
  return {
    get: ({ definition }) => (isOf(definition) ? get(definition) : missing),
    set: (spec, value) => (isOf(spec.definition) ? withDefinition(spec, set(spec.definition, value)) : spec),
  };
}

/** A part of the definition of a plane in the middle, of the kind `type`, as [`partOf`]. */
function partOfMiddle<K extends MiddleKind, V>(
  type: K,
  missing: V,
  get: (of: Extract<Middle, { type: K }>) => V,
  set: (of: Extract<Middle, { type: K }>, value: V) => Extract<Middle, { type: K }>,
): { readonly get: (spec: PlaneSpec) => V; readonly set: (spec: PlaneSpec, value: V) => PlaneSpec } {
  const isOf = (of: Middle): of is Extract<Middle, { type: K }> => of.type === type;
  return partOf(
    'middle',
    missing,
    ({ of }) => (isOf(of) ? get(of) : missing),
    (definition, value) => (isOf(definition.of) ? { ...definition, of: set(definition.of, value) } : definition),
  );
}

/** The choice of the page that leaves the way to the kernel, beside the ways themselves. */
const AUTOMATIC: ChoiceOption<'automatic'> = { value: 'automatic', label: 'plane.kind.automatic' };

/**
 * The selection field of a line or a curve, none until picked, on the parameters where `part` holds it: one item, which a
 * new pick replaces and a repeated pick clears. The kernel decides whether it has an axis or a tangent.
 */
function lineField(
  kinds: SelectionField<'plane'>['kinds'],
  id: string,
  label: SelectionField<'plane'>['label'],
  hint: SelectionField<'plane'>['hint'],
  part: {
    readonly get: (spec: PlaneSpec) => number | null;
    readonly set: (spec: PlaneSpec, value: number | null) => PlaneSpec;
  },
): SelectionField<'plane'> {
  return {
    ...optionalNameField({ id, label, hint, kinds }, part.get, part.set),
    vacant: (spec) => part.get(spec) === null,
  };
}

/** A selection field of a point of a definition, where `part` holds it: the origin until another one is picked. */
function pointField(
  id: string,
  label: SelectionField<'plane'>['label'],
  part: {
    readonly get: (spec: PlaneSpec) => PointPick;
    readonly set: (spec: PlaneSpec, value: PointPick) => PlaneSpec;
  },
): SelectionField<'plane'> {
  return {
    ...pointChoiceField<PlaneSpec>({ id, label }, part.get, part.set),
    vacant: (spec) => part.get(spec).type === DEFAULT_POINT_CHOICE.type,
  };
}

/** A selection field of a plane of a definition, where `part` holds it: `proposed` until another one is picked. */
function planeField(
  id: string,
  label: SelectionField<'plane'>['label'],
  part: { readonly get: (spec: PlaneSpec) => Choice; readonly set: (spec: PlaneSpec, value: Choice) => PlaneSpec },
  proposed: Choice = DEFAULT_PLANE_CHOICE,
): SelectionField<'plane'> {
  return {
    ...planeChoiceField<PlaneSpec>({ id, label }, part.get, part.set),
    vacant: (spec) => samePlane(part.get(spec), proposed),
    remove: (spec) => part.set(spec, proposed),
  };
}

const BASE = planeField(
  'base',
  'plane.base',
  partOf(
    'offset',
    DEFAULT_PLANE_CHOICE,
    (d) => d.base,
    (d, base) => ({ ...d, base }),
  ),
);

const THROUGH_BASE = planeField(
  'throughBase',
  'plane.base',
  partOf(
    'throughPoint',
    DEFAULT_PLANE_CHOICE,
    (d) => d.base,
    (d, base) => ({ ...d, base }),
  ),
);

const THROUGH_POINT = pointField(
  'throughPoint',
  'plane.point',
  partOf(
    'throughPoint',
    DEFAULT_POINT_CHOICE,
    (d) => d.point,
    (d, point) => ({ ...d, point }),
  ),
);

/** The field of the point number `index` of a plane through three points. */
function threePointsField(index: 0 | 1 | 2): SelectionField<'plane'> {
  return pointField(
    `point${index}`,
    (['plane.firstPoint', 'plane.secondPoint', 'plane.thirdPoint'] as const)[index],
    partOf(
      'threePoints',
      DEFAULT_POINT_CHOICE,
      (d) => d.points[index],
      (d, point) => {
        const [a, b, c] = d.points;
        return {
          ...d,
          points: [index === 0 ? point : a, index === 1 ? point : b, index === 2 ? point : c],
        };
      },
    ),
  );
}

const THREE_POINTS = [threePointsField(0), threePointsField(1), threePointsField(2)];

const NORMAL_LINE = lineField(
  ['sketchCurve', 'edge', 'face'],
  'normalLine',
  'plane.line',
  'plane.lineHint',
  partOf(
    'normalToLine',
    null,
    (d) => d.line,
    (d, line) => ({ ...d, line }),
  ),
);

const NORMAL_LINE_POINT = pointField(
  'normalLinePoint',
  'plane.point',
  partOf(
    'normalToLine',
    DEFAULT_POINT_CHOICE,
    (d) => d.point,
    (d, point) => ({ ...d, point }),
  ),
);

const NORMAL_CURVE = lineField(
  ['sketchCurve', 'edge', 'curve'],
  'normalCurve',
  'plane.curve',
  'plane.curveHint',
  partOf(
    'normalToCurve',
    null,
    (d) => d.curve,
    (d, curve) => ({ ...d, curve }),
  ),
);

const NORMAL_CURVE_POINT = pointField(
  'normalCurvePoint',
  'plane.point',
  partOf(
    'normalToCurve',
    DEFAULT_POINT_CHOICE,
    (d) => d.point,
    (d, point) => ({ ...d, point }),
  ),
);

const OF_CURVES_PART = partOf<'ofCurves', readonly number[]>(
  'ofCurves',
  [],
  (d) => d.curves,
  (d, curves) => ({ ...d, curves }),
);

/** The curves whose plane is made. */
const OF_CURVES: SelectionField<'plane'> = {
  ...nameListField<PlaneSpec>(
    {
      id: 'ofCurves',
      label: 'plane.curves',
      hint: 'plane.curvesHint',
      kinds: ['sketchCurve', 'edge', 'curve'],
    },
    OF_CURVES_PART.get,
    OF_CURVES_PART.set,
  ),
  vacant: (spec) => OF_CURVES_PART.get(spec).length === 0,
};

/** The planes a plane in the middle of two lies between until others are picked: two that cross, which make one. */
const MIDDLE_PLANES: { readonly first: Choice; readonly second: Choice } = {
  first: DEFAULT_PLANE_CHOICE,
  second: { type: 'base', plane: 'Front' },
};

const MIDDLE_FIRST_PLANE = planeField(
  'middleFirstPlane',
  'plane.firstPlane',
  partOfMiddle(
    'planes',
    DEFAULT_PLANE_CHOICE,
    (of) => of.first,
    (of, first) => ({ ...of, first }),
  ),
);

const MIDDLE_SECOND_PLANE = planeField(
  'middleSecondPlane',
  'plane.secondPlane',
  partOfMiddle(
    'planes',
    DEFAULT_PLANE_CHOICE,
    (of) => of.second,
    (of, second) => ({ ...of, second }),
  ),
  MIDDLE_PLANES.second,
);

/** Whether a plane in the middle of crossing planes is the other of the two planes that halve their angle. */
const OTHER_BISECTOR = partOfMiddle(
  'planes',
  false,
  (of) => of.otherBisector,
  (of, otherBisector) => ({ ...of, otherBisector }),
);

const MIDDLE_LINE = lineField(
  ['sketchCurve', 'edge'],
  'middleLine',
  'plane.line',
  'plane.lineHint',
  partOfMiddle(
    'line',
    null,
    (of) => of.line,
    (of, line) => ({ ...of, line }),
  ),
);

const MIDDLE_FIRST_POINT = pointField(
  'middleFirstPoint',
  'plane.firstPoint',
  partOfMiddle(
    'points',
    DEFAULT_POINT_CHOICE,
    (of) => of.first,
    (of, first) => ({ ...of, first }),
  ),
);

const MIDDLE_SECOND_POINT = pointField(
  'middleSecondPoint',
  'plane.secondPoint',
  partOfMiddle(
    'points',
    DEFAULT_POINT_CHOICE,
    (of) => of.second,
    (of, second) => ({ ...of, second }),
  ),
);

/** The line a plane at an angle turns about, where the definition holds it: an axis of the world or a picked object. */
const ANGLE_AXIS = partOf<'atAngle', Axis | null>(
  'atAngle',
  null,
  (d) => d.line,
  (d, line) => ({ ...d, line }),
);

/**
 * The field of the line a plane at an angle turns about: a picked object, none for an axis of the world, which the page
 * chooses beside it. The kernel decides whether the object gives a line.
 */
const ANGLE_LINE: SelectionField<'plane'> = {
  ...axisChoiceField<PlaneSpec, Axis | null>(
    { id: 'angleLine', label: 'plane.line', hint: 'plane.lineHint' },
    ANGLE_AXIS.get,
    ANGLE_AXIS.set,
    null,
  ),
  vacant: (spec) => ANGLE_AXIS.get(spec) === null,
};

/**
 * What a picked object means as what an angle is measured from (a round face its axis); none if it can mean nothing.
 */
function pickedFrom(hit: PickedObject, state: AppState): From {
  if (hit.kind === 'face' && isRoundFace(hit, state)) {
    return { type: 'line', line: hit.name };
  }
  const plane = pickedChoice(hit);
  if (plane !== null) {
    return { type: 'plane', plane };
  }
  const point = pickedPoint(hit);
  if (point !== null) {
    return { type: 'point', point };
  }
  return hit.kind === 'sketchCurve' || hit.kind === 'edge' ? { type: 'line', line: hit.name } : null;
}

/** What an angle is measured from, where the definition holds it. */
const ANGLE_FROM = partOf<'atAngle', From>(
  'atAngle',
  null,
  (d) => d.from,
  (d, from) => ({ ...d, from }),
);

/**
 * The field of what an angle is measured from: a plane, a point or a line, or empty for a plane that depends on its line
 * alone. One item, which a new pick replaces and a repeated pick clears.
 */
const ANGLE_FROM_FIELD: SelectionField<'plane'> = {
  id: 'angleFrom',
  label: 'plane.from',
  hint: 'plane.fromHint',
  kinds: ['basePlane', 'face', 'plane', ...POINT_KINDS, 'edge', 'sketchCurve'],
  vacant: (spec) => ANGLE_FROM.get(spec) === null,
  items(spec): readonly PickedItem[] {
    const from = ANGLE_FROM.get(spec);
    switch (from?.type) {
      case undefined:
        return [];
      case 'line':
        return [{ kind: 'name', name: from.line }];
      case 'point':
        return from.point.type === 'origin' ? [{ kind: 'origin' }] : [{ kind: 'name', name: from.point.reference }];
      case 'plane':
        return from.plane.type === 'base'
          ? [{ kind: 'basePlane', plane: from.plane.plane }]
          : [{ kind: 'name', name: from.plane.reference }];
    }
  },
  pick(spec, hit, state) {
    const from = pickedFrom(hit, state);
    return from === null ? null : ANGLE_FROM.set(spec, from);
  },
  remove: (spec) => ANGLE_FROM.set(spec, null),
  renamed(spec, rename) {
    const from = ANGLE_FROM.get(spec);
    switch (from?.type) {
      case undefined:
        return spec;
      case 'line':
        return ANGLE_FROM.set(spec, { type: 'line', line: rename(from.line) });
      case 'point':
        return from.point.type === 'origin'
          ? spec
          : ANGLE_FROM.set(spec, { type: 'point', point: { type: 'on', reference: rename(from.point.reference) } });
      case 'plane':
        return from.plane.type === 'base'
          ? spec
          : ANGLE_FROM.set(spec, { type: 'plane', plane: { type: 'on', reference: rename(from.plane.reference) } });
    }
  },
};

/** The fields of the parameters, in the order the page shows them. */
function fieldsOf({ definition }: PlaneSpec): readonly SelectionField<'plane'>[] {
  switch (definition.type) {
    case 'offset':
      return [BASE];
    case 'throughPoint':
      return [THROUGH_BASE, THROUGH_POINT];
    case 'threePoints':
      return THREE_POINTS;
    case 'normalToLine':
      return [NORMAL_LINE, NORMAL_LINE_POINT];
    case 'normalToCurve':
      return [NORMAL_CURVE, NORMAL_CURVE_POINT];
    case 'ofCurves':
      return [OF_CURVES];
    case 'atAngle':
      return [ANGLE_LINE, ANGLE_FROM_FIELD];
    case 'fixed':
      return [];
    case 'middle':
      switch (definition.of.type) {
        case 'planes':
          return [MIDDLE_FIRST_PLANE, MIDDLE_SECOND_PLANE];
        case 'line':
          return [MIDDLE_LINE];
        case 'points':
          return [MIDDLE_FIRST_POINT, MIDDLE_SECOND_POINT];
      }
  }
}

/** What tells a choice of a point from another one: its reference, or its type for the origin. */
const pointKey = (point: PointPick): number | string => (point.type === 'on' ? point.reference : point.type);

/** Whether the same point stands in two places of `points`, which make no plane. */
function hasEqualPoints(points: readonly PointPick[]): boolean {
  return new Set(points.map(pointKey)).size < points.length;
}

/**
 * Whether the parameters can make a plane as far as the page sees: its line or curve is picked, and its points differ.
 * Whether its objects do make one is the kernel's decision (e.g. three different points on one line).
 *
 * # Preconditions
 * None.
 */
export function planeComplete({ definition }: PlaneSpec): boolean {
  switch (definition.type) {
    case 'offset':
    case 'throughPoint':
    case 'fixed':
      return true;
    case 'threePoints':
      return !hasEqualPoints(definition.points);
    case 'normalToLine':
    case 'atAngle':
      return definition.line !== null;
    case 'normalToCurve':
      return definition.curve !== null;
    case 'ofCurves':
      return definition.curves.length > 0;
    case 'middle':
      switch (definition.of.type) {
        case 'planes':
          return true;
        case 'line':
          return definition.of.line !== null;
        case 'points':
          return !hasEqualPoints([definition.of.first, definition.of.second]);
      }
  }
}

/** The plane something of `definition` is parallel to, if it has one, for the definition that replaces it. */
function basePlaneOf(definition: Definition): Choice {
  return definition.type === 'offset' || definition.type === 'throughPoint' ? definition.base : DEFAULT_PLANE_CHOICE;
}

/** The picked line of `definition`, if it has one, for the definition that replaces it. */
function lineOf(definition: Definition): number | null {
  switch (definition.type) {
    case 'normalToLine':
      return definition.line;
    case 'atAngle':
      return definition.line?.type === 'on' ? definition.line.reference : null;
    case 'normalToCurve':
      return definition.curve;
    case 'ofCurves':
      return definition.curves[0] ?? null;
    case 'offset':
    case 'throughPoint':
    case 'threePoints':
    case 'middle':
    case 'fixed':
      return null;
  }
}

/**
 * The definition after the user chose another way to make the plane, with what both have in common: the plane it is
 * parallel to, its line.
 *
 * # Preconditions
 * None.
 */
export function withPlaneKind(definition: Definition, kind: PlaneKind): Definition {
  switch (kind) {
    case 'offset':
      return { type: 'offset', base: basePlaneOf(definition), distance: DEFAULT_PLANE_DISTANCE, reverse: false };
    case 'throughPoint':
      return { type: 'throughPoint', base: basePlaneOf(definition), point: DEFAULT_POINT_CHOICE };
    case 'threePoints':
      return { type: 'threePoints', points: [DEFAULT_POINT_CHOICE, DEFAULT_POINT_CHOICE, DEFAULT_POINT_CHOICE] };
    case 'normalToLine':
      return { type: 'normalToLine', line: lineOf(definition), point: DEFAULT_POINT_CHOICE };
    case 'normalToCurve':
      return { type: 'normalToCurve', curve: lineOf(definition), point: DEFAULT_POINT_CHOICE };
    case 'ofCurves': {
      const line = lineOf(definition);
      return { type: 'ofCurves', curves: line === null ? [] : [line] };
    }
    case 'middle':
      return { type: 'middle', of: withMiddleKind('planes') };
    case 'atAngle': {
      const line = lineOf(definition);
      return {
        type: 'atAngle',
        line: line === null ? null : { type: 'on', reference: line },
        from: null,
        angle: DEFAULT_PLANE_ANGLE,
        reverse: false,
      };
    }
    case 'fixed':
      // Offered only while the plane is fixed: its value is taken in context, never typed.
      return definition;
  }
}

/**
 * What a plane in the middle starts with after the user chose what it lies in the middle of: of planes, two different
 * base planes, which make a plane at once.
 *
 * # Preconditions
 * None.
 */
export function withMiddleKind(kind: MiddleKind): Middle {
  switch (kind) {
    case 'planes':
      return {
        type: 'planes',
        ...MIDDLE_PLANES,
        otherBisector: false,
      };
    case 'line':
      return { type: 'line', line: null };
    case 'points':
      return { type: 'points', first: DEFAULT_POINT_CHOICE, second: DEFAULT_POINT_CHOICE };
  }
}

/** The distance of a plane from its base, or the angle of a plane about its line: the numbers the 3D view shows as marks. */
export const PLANE_MEASURES: FeatureMeasures<PlaneSpec> = {
  unit: (parameter) => (parameter.type === 'angle' ? 'angle' : 'length'),
  range: () => 'nonNegative',
  value({ definition }, parameter) {
    if (parameter.type === 'distance' && definition.type === 'offset') {
      return definition.distance;
    }
    return parameter.type === 'angle' && definition.type === 'atAngle' ? definition.angle : null;
  },
  withValue(spec, parameter, value) {
    const { definition } = spec;
    if (parameter.type === 'distance' && definition.type === 'offset') {
      return withDefinition(spec, { ...definition, distance: value });
    }
    if (parameter.type === 'angle' && definition.type === 'atAngle') {
      return withDefinition(spec, { ...definition, angle: value });
    }
    return spec;
  },
};

/**
 * The parameters of a new plane at the default distance: parallel to `on` if it is a base plane, a face or a
 * construction plane (e.g. what a context menu was opened on), else to the one selected face or construction plane,
 * else to the default plane. Whether a face is planar is the kernel's decision; it reports `NotPlanarFace` otherwise.
 *
 * # Preconditions
 * None.
 */
export function newPlane(state: AppState, on: PickedObject | null = null): PlaneSpec {
  const definition = {
    type: 'offset',
    base: startingChoice(state, on),
    distance: DEFAULT_PLANE_DISTANCE,
    reverse: false,
  } as const;
  return { type: 'plane', definition, flip: false };
}

/** The parameters of a new plane while nothing is picked for it: parallel to the default plane. */
const WITHOUT_PICKS: PlaneSpec = {
  type: 'plane',
  definition: { type: 'offset', base: DEFAULT_PLANE_CHOICE, distance: DEFAULT_PLANE_DISTANCE, reverse: false },
  flip: false,
};

/** The list of the objects a new plane is made of, in any order. */
const PICKS = picksField({
  label: 'plane.picks',
  hint: 'plane.picksHint',
  kinds: ['basePlane', 'face', 'plane', 'edge', 'sketchCurve', 'curve', ...POINT_KINDS],
});

/** Whether the angle of a plane measured from `from` is the user's to set: a point or a second line gives a plane at 0. */
const isFreeAngle = (from: From): boolean => from === null || from.type === 'plane';

/**
 * The parameters `made` with what the user set in `before` and both have: whether the normal is reversed, and of the
 * same way to make a plane its distance or angle with its direction, or which of two planes in the middle. An angle
 * from a plane or from nothing does not carry over to one from a point or a line, whose 0 is the plane through both, nor
 * the other way.
 *
 * # Preconditions
 * None.
 */
export function withSettingsOf(before: PlaneSpec, made: PlaneSpec): PlaneSpec {
  const [old, now] = [before.definition, made.definition];
  const kept = { ...made, flip: before.flip };
  if (old.type === 'offset' && now.type === 'offset') {
    return withDefinition(kept, { ...now, distance: old.distance, reverse: old.reverse });
  }
  if (old.type === 'atAngle' && now.type === 'atAngle' && isFreeAngle(old.from) === isFreeAngle(now.from)) {
    return withDefinition(kept, { ...now, angle: old.angle, reverse: old.reverse });
  }
  if (old.type === 'middle' && now.type === 'middle' && old.of.type === 'planes' && now.of.type === 'planes') {
    return withDefinition(kept, { ...now, of: { ...now.of, otherBisector: old.of.otherBisector } });
  }
  return kept;
}

/** How the kernel makes a plane of objects picked in any order. */
const FROM_PICKS: FeatureFromPicks<PlaneSpec> = {
  field: PICKS,
  withoutPicks: WITHOUT_PICKS,
  async ask(app, target, objects) {
    const ways = await app.actions.planeWays(target, objects, DEFAULT_PLANE_DISTANCE, DEFAULT_PLANE_ANGLE);
    return ways?.map((definition) => ({ type: 'plane', definition, flip: false })) ?? null;
  },
  adopted: withSettingsOf,
};

/** The objects in the fields of `spec`, each once; without those that only stand there until a pick with `picked`. */
function objectsOf(spec: PlaneSpec, picked: boolean): readonly DraftPick[] {
  const fields = fieldsOf(spec).filter((field) => !(picked && field.vacant?.(spec)));
  return eachOnce(fields.flatMap((field) => field.items(spec)).map(pickOfItem));
}

/**
 * The parameters `spec` with each of `objects` in the first vacant field that takes it, in their order; an object no
 * field takes, or one the parameters hold already, is left out. What an angle is measured from stays empty: it is
 * optional, and what the user picked for something else is not meant for it.
 */
function withObjects(spec: PlaneSpec, objects: readonly DraftPick[], state: AppState): PlaneSpec {
  return objects.reduce((filled, object) => {
    const hit = pickedObject(state, object);
    const held = objectsOf(filled, true);
    if (hit === null || eachOnce([...held, object]).length === held.length) {
      return filled;
    }
    // A planar face is a plane, a round one a line.
    const fits = (field: SelectionField<'plane'>) =>
      hit.kind !== 'face' || field.kinds.includes('basePlane') !== isRoundFace(hit, state);
    const field = fieldsOf(filled).find(
      (candidate) =>
        candidate !== ANGLE_FROM_FIELD &&
        candidate.vacant?.(filled) &&
        fits(candidate) &&
        candidate.pick(filled, hit, state) !== null,
    );
    return field?.pick(filled, hit, state) ?? filled;
  }, spec);
}

/**
 * The parameters of a plane made in the way `kind` after the user chose it, with every object of the page that still
 * fits: of the way the kernel offered for the picks (`picks`, none on a page without the list) if it is one of them, so
 * that each object plays its part, else in the fields in the order they were picked. A plane in the middle takes the
 * kind of objects of which it can hold the most.
 *
 * # Preconditions
 * None.
 */
export function withChosenKind(spec: PlaneSpec, picks: DraftPicks | null, kind: PlaneKind, state: AppState): PlaneSpec {
  const way = picks?.offered?.find(
    (offered): offered is PlaneSpec => offered.type === 'plane' && offered.definition.type === kind,
  );
  if (way !== undefined) {
    return withSettingsOf(spec, way);
  }
  // The parameters of a list of picks can still be those of picks before, which are no longer on the page.
  const from = picks === null ? spec.definition : WITHOUT_PICKS.definition;
  const starts: readonly Definition[] =
    kind === 'middle'
      ? MIDDLE_OPTIONS.map(({ value }) => ({ type: 'middle', of: withMiddleKind(value) }))
      : [withPlaneKind(from, kind)];
  const objects = picks?.objects ?? objectsOf(spec, true);
  const filled = starts.map((start) => withObjects({ ...spec, definition: start }, objects, state));
  const held = filled.map((candidate) => objectsOf(candidate, true).length);
  const best = filled[held.indexOf(Math.max(...held))];
  if (best === undefined) {
    throw new Error('every way to make a plane has parameters to start with');
  }
  return best;
}

/** The label of the way `definition` is made. */
function kindLabel({ type }: Definition): ChoiceOption<PlaneKind>['label'] {
  return [...KIND_OPTIONS, FIXED_OPTION].find((option) => option.value === type)?.label ?? FIXED_OPTION.label;
}

/**
 * The ways the page lists: the kernel's choice, then the ways, with those the kernel offers for the picks in front, in
 * its order, under a heading of their own.
 */
function kindOptions(
  definition: Definition,
  picks: DraftPicks | null,
): readonly ChoiceOption<PlaneKind | 'automatic'>[] {
  const fixed = definition.type === 'fixed' ? [FIXED_OPTION] : [];
  const offered = (picks?.offered ?? []).flatMap((spec) => (spec.type === 'plane' ? [spec.definition.type] : []));
  if (offered.length === 0) {
    return [AUTOMATIC, ...KIND_OPTIONS, ...fixed];
  }
  const fitting = offered.flatMap((kind) => KIND_OPTIONS.filter((option) => option.value === kind));
  const others = KIND_OPTIONS.filter((option) => !offered.includes(option.value));
  const under = (group: MessageKey, options: readonly ChoiceOption<PlaneKind>[]) =>
    options.map(({ value, label }) => ({ value, label, group }));
  return [AUTOMATIC, ...under('plane.kind.fits', fitting), ...under('plane.kind.others', others)];
}

/**
 * Whether the fields of the open page propose what stands in them until a pick: on the page of a new plane, and of one
 * whose way to be made was changed. The objects of an existing plane are its own, also where they are those a new one
 * would start with.
 */
function proposesObjects({ mode, part }: AppState): boolean {
  if (mode.kind !== 'editFeature') {
    return false;
  }
  const { target, spec } = mode.draft;
  const before = part?.features.find((feature) => feature.name === target)?.spec;
  return !(before?.type === 'plane' && spec.type === 'plane' && before.definition.type === spec.definition.type);
}

function PlanePage({ spec, change }: FeaturePageProps<'plane'>) {
  const { app, ui } = useUiContext();
  const t = useTranslate();
  const picks = useAppState(draftPicks);
  const proposes = useAppState(proposesObjects);
  const { definition } = spec;
  // The fields of the way the user chose: the first vacant one takes the next pick.
  const changeTo = (next: PlaneSpec) => {
    const fields = fieldsOf(next);
    const field = fields.find((candidate) => candidate.vacant?.(next)) ?? fields[0];
    ui.setState({ activeField: field?.id ?? null });
    app.actions.updateDraft(next, planeComplete(next), [], null);
  };
  const choose = (kind: PlaneKind | 'automatic') => {
    if (kind === 'automatic') {
      ui.setState({ activeField: PICKS.id });
      changePicks(app, FROM_PICKS, spec, objectsOf(spec, false));
    } else {
      changeTo(withChosenKind(spec, picks, kind, app.store.getState()));
    }
  };
  // While the kernel makes no plane of the picks, the parameters are not those of the page: none of them is shown.
  const undecided = picks !== null && picks.objects.length > 0 && picks.offered?.length === 0;
  return (
    <Section title="plane.definitionSection" icon="plane">
      <ChoiceField
        label="plane.kind"
        value={picks === null ? definition.type : AUTOMATIC.value}
        options={kindOptions(definition, picks)}
        change={choose}
        stacked
      />
      {picks === null && definition.type === 'middle' && (
        <ChoiceField
          label="plane.middleOf"
          value={definition.of.type}
          options={MIDDLE_OPTIONS}
          change={(kind) => changeTo(withDefinition(spec, { type: 'middle', of: withMiddleKind(kind) }))}
        />
      )}
      {picks === null ? (
        fieldsOf(spec).map((field) => (
          <SelectionBox key={field.id} field={field} spec={spec} change={change} proposes={proposes} />
        ))
      ) : (
        <SelectionBox
          field={PICKS}
          spec={picks.objects}
          change={(objects) => changePicks(app, FROM_PICKS, spec, objects)}
        />
      )}
      {undecided && (
        <div className="pm-note" role="status">
          {t('plane.picksNone')}
        </div>
      )}
      {picks !== null && !undecided && <ValueRow label="plane.chosen" value={t(kindLabel(definition))} />}
      {!undecided && <PlaneSettings spec={spec} change={change} worldAxis={picks === null} />}
    </Section>
  );
}

/** Properties of the settings of a plane. */
interface PlaneSettingsProps {
  readonly spec: PlaneSpec;
  readonly change: (spec: PlaneSpec) => void;
  /** Whether the page offers the axes of the world for the line of an angle, beside the field of the line. */
  readonly worldAxis: boolean;
}

/** What is set of a plane beside its objects: its distance or angle, which of two planes, the side of its normal. */
function PlaneSettings({ spec, change, worldAxis }: PlaneSettingsProps) {
  const { definition } = spec;
  return (
    <>
      {worldAxis && definition.type === 'atAngle' && (
        <WorldAxisField
          axis={definition.line}
          setWorldAxis={(axis) => change(withDefinition(spec, { ...definition, line: { type: 'base', axis } }))}
        />
      )}
      {definition.type === 'offset' && (
        <MeasureField
          label="plane.distance"
          number={{ type: 'distance' }}
          unit="length"
          range="nonNegative"
          value={definition.distance}
          change={(distance) => change(withDefinition(spec, { ...definition, distance }))}
          leading={
            // The button that reverses the offset stands in front of the distance, as the direction of an extrusion does.
            <DirectionToggle
              pressed={definition.reverse}
              change={(reverse) => change(withDefinition(spec, { ...definition, reverse }))}
            />
          }
        />
      )}
      {definition.type === 'atAngle' && (
        <MeasureField
          label="plane.angle"
          number={{ type: 'angle' }}
          unit="angle"
          range="nonNegative"
          value={definition.angle}
          change={(angle) => change(withDefinition(spec, { ...definition, angle }))}
          leading={
            <DirectionToggle
              pressed={definition.reverse}
              change={(reverse) => change(withDefinition(spec, { ...definition, reverse }))}
            />
          }
        />
      )}
      {definition.type === 'middle' && definition.of.type === 'planes' && (
        <CheckField
          label="plane.otherBisector"
          checked={definition.of.otherBisector}
          change={(otherBisector) => change(OTHER_BISECTOR.set(spec, otherBisector))}
        />
      )}
      <CheckField label="plane.flip" checked={spec.flip} change={(flip) => change({ ...spec, flip })} />
    </>
  );
}

/** The numbers of a construction plane: the distance of an offset one, the angle of one at an angle. */
function planeNumbers(spec: PlaneSpec): readonly Revived<FeatureParameter>[] {
  switch (spec.definition.type) {
    case 'offset':
      return [{ type: 'distance' }];
    case 'atAngle':
      return [{ type: 'angle' }];
    case 'throughPoint':
    case 'threePoints':
    case 'normalToLine':
    case 'normalToCurve':
    case 'ofCurves':
    case 'middle':
    case 'fixed':
      return [];
  }
}

/** The plane feature in the registry. */
export const PLANE_FEATURE: FeatureModule<'plane'> = {
  kind: 'plane',
  icon: 'plane',
  label: 'token.Plane',
  numbers: planeNumbers,
  fields: fieldsOf,
  previewable: planeComplete,
  // Every way to make a plane has a plane to show, once its objects are picked.
  previewModes: true,
  kernelDecides: false,
  focus: null,
  complete: planeComplete,
  Page: PlanePage,
  fromPicks: FROM_PICKS,
  measures: PLANE_MEASURES,
  markers: null,
  manipulator: null,
  commands: [
    command({
      id: 'plane',
      icon: 'plane',
      label: 'token.Plane',
      tip: 'tip.plane',
      enabled: inModel,
      run({ app, ui, state, uiState }) {
        const on = uiState.menu?.target ?? null;
        if (on !== null && pickedChoice(on) !== null) {
          // The user said what the plane is parallel to by where the menu was opened.
          openPage(app, ui, PLANE_FEATURE, newPlane(state, on), null);
        } else {
          openPage(app, ui, PLANE_FEATURE, WITHOUT_PICKS, null, selectedPicks(state, PICKS.kinds));
        }
      },
    }),
    ...hideCommands(
      ofKinds(['plane']),
      { id: 'hidePlane', label: 'command.hidePlane', tip: 'tip.hidePlane' },
      { id: 'showPlane', label: 'command.showPlane', tip: 'tip.showPlane' },
    ),
  ],
  defaultPreview: ghostPreview,
  toolbar: ['plane'],
  group: 'reference',
  tabs: ON_BOTH_TABS,
  treeMenu: ['hidePlane', 'showPlane'],
  placement: {
    command: 'plane',
    spec: (state, on) => (canStandOn(state, on) ? newPlane(state, on) : null),
  },
  open: null,
};
