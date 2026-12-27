// Access to the open sketch as the kernel sent it: its points, entities, constraints and derivations by name, the
// points an entity is built on, and the objects of the model before the sketch, which an operation can name for the
// reference geometry the sketch takes from them (the kernel adds it).
import type {
  BasePlane,
  CurveImageKind,
  NameId,
  Revived,
  SketchConstraintView,
  SketchDerivationView,
  SketchEntityView,
  SketchPatternView,
  SketchPointView,
  SketchView,
  TurnView,
} from '@purrametric/protocol';
import { NO_CURVE_IMAGES, type Op, type Ref, type SketchPosition, type ViewObject } from '@purrametric/store';
import { frameToWorld, type Vec3 } from '@purrametric/viewer/api';

import { offTurn, onTurn, turnsShown } from './flat';

/** The geometry of an entity of the sketch as the kernel sends it, on the names of its points. */
export type ViewGeometry = Revived<SketchEntityView>['geometry'];

/** A constraint of the sketch as the kernel sends it, on names. */
export type ViewConstraint = Revived<SketchConstraintView>['constraint'];

/** The geometry of an entity in an operation, on references to its points. */
export type OpGeometry = Extract<Op, { readonly type: 'addEntity' }>['geometry'];

/** A shape in an operation, on references to its points. */
export type OpShape = Extract<Op, { readonly type: 'addShape' }>['shape'];

/** A constraint in an operation, on references. */
export type OpConstraint = Extract<Op, { readonly type: 'addConstraint' }>['constraint'];

/** The objects of a sketch by name. */
/**
 * A point or an entity of the sketch as found on a turn of the flat of a Surface Sketch: the object itself on turn 0,
 * its copy k turns on on turn k; on turn 0 in every other sketch.
 */
export interface Seen {
  readonly name: NameId;
  readonly turn: number;
}

/**
 * The point or entity of the sketch a reference names, as found on its turn: by its name, on turn 0, or its copy on
 * another turn by the name of its original; none for a reference to what a batch creates or to a point of the model.
 */
export function seenOf(ref: Ref): Seen | null {
  switch (ref.type) {
    case 'name':
      return { name: ref.name, turn: 0 };
    case 'onTurn':
      return ref.of.type === 'name' ? { name: ref.of.name, turn: ref.turn } : null;
    case 'created':
    case 'pointOf':
    case 'pierce':
      return null;
  }
}

export interface SketchLookup {
  readonly sketch: Revived<SketchView>;
  point(name: NameId): Revived<SketchPointView> | null;
  entity(name: NameId): Revived<SketchEntityView> | null;
  constraint(name: NameId): Revived<SketchConstraintView> | null;
  derivation(name: NameId): Revived<SketchDerivationView> | null;
  /** The position of a point, or none if the sketch has no such point. */
  position(name: NameId): SketchPosition | null;
  /** The sketch's origin, a point fixed at (0, 0). */
  readonly origin: NameId;
  /**
   * An object of the model before the sketch (a face, an edge, a vertex, a curve or a point of an earlier sketch), or
   * none for a name that is no such object, e.g. an object of the sketch.
   */
  outside(name: NameId): ViewObject | null;
  /**
   * What a curve outside the sketch becomes in it, as the kernel says: e.g. a line for a circle seen edge-on. None for
   * an object that is no such curve or whose image is a point, and before the kernel has answered.
   */
  image(name: NameId): Revived<CurveImageKind> | null;
  /**
   * The turns of the flat of a Surface Sketch that are shown, with their motions, the main turn first; the main turn
   * alone in every other sketch.
   */
  readonly turns: readonly Revived<TurnView>[];
  /** The turn `k` if it is shown, or none. */
  turn(k: number): Revived<TurnView> | null;
  /**
   * The position of a point as found on its turn, where it is drawn there: its position moved by the motion of the
   * turn; none if the sketch has no such point or does not show the turn.
   */
  seenPosition(point: Seen): SketchPosition | null;
  /**
   * A position seen on the turn `turn` moved back to where it lies for the object itself, on the main turn: by the
   * inverse of the motion of the turn; none if the sketch does not show the turn.
   */
  fromTurn(turn: number, position: SketchPosition): SketchPosition | null;
}

/** No objects outside the sketch. */
export const NO_OUTSIDE: ReadonlyMap<NameId, ViewObject> = new Map();

/** What an object outside the sketch becomes in it, as far as the UI tells kinds apart (see `outsideKind`). */
export type OutsideKind = 'point' | 'line' | 'round' | 'ellipse' | 'fixedCurve';

/**
 * What the object `name` outside the sketch becomes in it, which decides the relations it takes: a vertex or a point of
 * an earlier sketch or a construction curve a point; an edge or a curve of an earlier sketch what the kernel says (see
 * `SketchLookup.image`), e.g. a line for a circle seen edge-on, a curve with a radius for a circle or an arc, a fixed
 * curve for the curve as it is; a construction curve a fixed curve. A curve the kernel has said nothing about counts as
 * what it is itself (see `kindOfItself`). None for a name of no object outside the sketch, for a face or a construction
 * plane, which the sketch takes only as a whole (see `isPlane`), and for a piece of a curve of an earlier sketch or of an
 * edge, which it takes only as its whole curve or edge.
 *
 * # Cost
 * O(1).
 */
export function outsideKind(name: NameId, lookup: SketchLookup): OutsideKind | null {
  const object = lookup.outside(name);
  return object && (lookup.image(name)?.type ?? kindOfItself(object, lookup.sketch.space));
}

/**
 * Whether the object `name` outside the sketch is a curve with a centre the sketch can take: a circle, an ellipse or an
 * arc of either, which keeps its centre whatever it is seen as. One the sketch takes as it is, as a 3D sketch does a
 * closed circle, brings none. Its centre has no name before the sketch takes it (`pointOf` names it).
 *
 * # Cost
 * O(1).
 */
export function hasCenterOutside(name: NameId, lookup: SketchLookup): boolean {
  const object = lookup.outside(name);
  const isConic = object !== null && 'curve' in object && (object.curve === 'circle' || object.curve === 'ellipse');
  return isConic && outsideKind(name, lookup) !== 'fixedCurve';
}

/**
 * What an object outside a sketch that spans `space` is itself: a line a line; a circle or an arc of one a curve with a
 * radius; an ellipse an ellipse; any other curve a fixed curve. A 3D sketch has no entity for a closed circle and for an
 * ellipse and takes them as fixed curves. The other objects as `outsideKind` says; none for a curve of no known kind.
 */
function kindOfItself(object: ViewObject, space: SketchView['space']): OutsideKind | null {
  switch (object.kind) {
    case 'vertex':
    case 'sketchPoint':
    case 'curvePoint':
      return 'point';
    case 'curve':
      return 'fixedCurve';
    case 'face':
    case 'plane':
    case 'sketchPiece':
    case 'edgePiece':
      return null;
    case 'edge':
    case 'sketchCurve':
      break;
  }
  switch (object.curve) {
    case 'line':
      return 'line';
    case 'circle':
      return space === 'spatial' && object.closed ? 'fixedCurve' : 'round';
    case 'ellipse':
      return space === 'spatial' ? 'fixedCurve' : 'ellipse';
    case 'nurbs':
    case 'onSurface':
      return 'fixedCurve';
    case null:
      return null;
  }
}

/** Whether a derivation is an offset of entities of the sketch itself, which moves with them in every solve. */
export function isOfOwnEntities({ ownSources }: Revived<SketchDerivationView>): boolean {
  return ownSources !== undefined && ownSources.length > 0;
}

/**
 * The derivation a point or an entity of the sketch belongs to that is an offset of entities of the sketch itself; none
 * for every other object.
 *
 * # Cost
 * O(1).
 */
function ownOffsetOf(name: NameId, lookup: SketchLookup): Revived<SketchDerivationView> | null {
  const derivation = (lookup.point(name) ?? lookup.entity(name))?.derivation ?? null;
  const view = derivation === null ? null : lookup.derivation(derivation);
  return view !== null && isOfOwnEntities(view) ? view : null;
}

/**
 * Whether the solver cannot move an object: one of the model before the sketch, a point or an entity the sketch took from
 * it, which follows it, and the origin. An offset of entities of the sketch itself moves, and they with it.
 *
 * # Cost
 * O(1).
 */
export function isFixed(name: NameId, lookup: SketchLookup): boolean {
  const held = lookup.point(name) ?? lookup.entity(name);
  const isTaken = held !== null && held.derivation !== null && ownOffsetOf(name, lookup) === null;
  return name === lookup.origin || lookup.outside(name) !== null || isTaken;
}

/**
 * Whether an entity is the freeform parallel in an offset of entities of the sketch itself: until the link of the
 * offset is broken the kernel holds points on it and takes no other relation with it.
 *
 * # Cost
 * O(1).
 */
export function isLinkedParallel(name: NameId, lookup: SketchLookup): boolean {
  return lookup.entity(name)?.geometry.type === 'fixedCurve' && ownOffsetOf(name, lookup) !== null;
}

/**
 * Whether an edit of its extent or its shape can change an entity: one of the user, and one of an offset, which follows
 * its source until then and which the kernel makes one of the user with the edit. Not one of another derivation, which
 * is the image of its source.
 *
 * # Cost
 * O(1).
 */
export function isEditable(name: NameId, lookup: SketchLookup): boolean {
  const entity = lookup.entity(name);
  return (
    entity !== null && (entity.derivation === null || lookup.derivation(entity.derivation)?.kind.type === 'offset')
  );
}

/**
 * Whether a name is a plane a point or a line of a 3D sketch can be put on: a fixed plane of the sketch (a plane of its
 * frame, or one taken from the model), a construction plane or a face with a plane as its surface of the model before
 * the sketch (the kernel takes its plane into the sketch).
 *
 * # Cost
 * O(1).
 */
export function isPlane(name: NameId, lookup: SketchLookup): boolean {
  if (lookup.entity(name)?.geometry.type === 'fixedPlane') {
    return true;
  }
  const object = lookup.outside(name);
  return object?.kind === 'plane' || (object?.kind === 'face' && object.planar);
}

/**
 * The plane of the frame of a 3D sketch that a base plane of the part is (the frame of a 3D sketch is that of the
 * world), or none in a planar sketch, which has no planes of its own.
 *
 * # Cost
 * O(entities).
 */
export function framePlaneOf(sketch: Revived<SketchView>, plane: BasePlane): NameId | null {
  const found = sketch.entities.find(
    (entity) => entity.geometry.type === 'fixedPlane' && entity.geometry.base === plane,
  );
  return found?.name ?? null;
}

/**
 * The base planes of the part among `names` of the open sketch, as the planes of the frame of a 3D sketch are them; none
 * for a planar sketch, which has no planes of its own, or without a sketch.
 *
 * # Cost
 * O(entities · names).
 */
export function framePlanesAsBase(sketch: Revived<SketchView> | null, names: readonly NameId[]): readonly BasePlane[] {
  const planes: BasePlane[] = [];
  for (const entity of sketch?.entities ?? []) {
    if (entity.geometry.type === 'fixedPlane' && entity.geometry.base !== null && names.includes(entity.name)) {
      planes.push(entity.geometry.base);
    }
  }
  return planes;
}

/**
 * Indexes a sketch by name, with the objects outside it (see `viewObjects` of the store on the view of the model
 * before the sketch) and what the curves among them become in it (see `AppState.curveImages`).
 *
 * # Cost
 * O(points + entities + constraints) once; every lookup O(1).
 */
export function lookupSketch(
  sketch: Revived<SketchView>,
  outside: ReadonlyMap<NameId, ViewObject> = NO_OUTSIDE,
  images: ReadonlyMap<NameId, Revived<CurveImageKind>> = NO_CURVE_IMAGES,
): SketchLookup {
  const points = new Map(sketch.points.map((point) => [point.name, point]));
  const entities = new Map(sketch.entities.map((entity) => [entity.name, entity]));
  const constraints = new Map(sketch.constraints.map((constraint) => [constraint.name, constraint]));
  const derivations = new Map(sketch.derivations.map((derivation) => [derivation.name, derivation]));
  const turns = turnsShown(sketch);
  const byTurn = new Map(turns.map((turn) => [turn.turn, turn]));
  return {
    sketch,
    point: (name) => points.get(name) ?? null,
    entity: (name) => entities.get(name) ?? null,
    constraint: (name) => constraints.get(name) ?? null,
    derivation: (name) => derivations.get(name) ?? null,
    position: (name) => points.get(name)?.position ?? null,
    origin: sketch.origin,
    outside: (name) => (points.has(name) || entities.has(name) ? null : (outside.get(name) ?? null)),
    image: (name) => images.get(name) ?? null,
    turns,
    turn: (k) => byTurn.get(k) ?? null,
    seenPosition: ({ name, turn }) => {
      const position = points.get(name)?.position;
      const shown = byTurn.get(turn);
      return position && shown ? onTurn(shown, position) : null;
    },
    fromTurn: (turn, position) => {
      const shown = byTurn.get(turn);
      return shown ? offTurn(shown, position) : null;
    },
  };
}

/** A text of the sketch. */
export interface TextView {
  readonly name: NameId;
  readonly geometry: Extract<ViewGeometry, { readonly type: 'text' }>;
  /** The characters its font lacks, a box in the place of each; absent if it has all. */
  readonly missingCharacters?: string;
}

/** The geometry of a spline through fit points as the kernel sends it. */
export type SplineGeometry = Extract<ViewGeometry, { readonly type: 'interpolatingSpline' }>;

/**
 * The handle points of a spline, at its first, then its last fit point, as far as it has them; none for a closed
 * spline, whose ends are joined smoothly.
 *
 * # Cost
 * O(1).
 */
export function splineHandles(geometry: SplineGeometry): readonly NameId[] {
  const { ends } = geometry;
  return ends.type === 'closed' ? [] : [ends.start, ends.end].filter((handle) => handle !== null);
}

/**
 * The pairs of points the legs of a spline or a conic join, as the kernel defines them: of a spline through points each
 * end with its handle, the first end first; of a spline by control points each two neighbours, of a closed one the last
 * and the first too (its control polygon); of a conic each end with its apex, the start first; none of any other kind.
 * A leg is a construction line that joins such a pair; it belongs to its curve and goes with either of its points.
 *
 * # Cost
 * O(points of the entity).
 */
export function legPairs(geometry: ViewGeometry): readonly (readonly [NameId, NameId])[] {
  const pairs: (readonly [NameId, NameId])[] = [];
  if (geometry.type === 'interpolatingSpline') {
    const { ends, points } = geometry;
    const first = points[0];
    const last = points[points.length - 1];
    if (ends.type === 'open' && ends.start !== null && first !== undefined) {
      pairs.push([first, ends.start]);
    }
    if (ends.type === 'open' && ends.end !== null && last !== undefined) {
      pairs.push([last, ends.end]);
    }
  } else if (geometry.type === 'controlPointSpline') {
    const { points, closed } = geometry;
    const around = closed ? points.length : points.length - 1;
    for (let i = 0; i < around; i++) {
      const [a, b] = [points[i], points[(i + 1) % points.length]];
      if (a !== undefined && b !== undefined) {
        pairs.push([a, b]);
      }
    }
  } else if (geometry.type === 'conic') {
    pairs.push([geometry.start, geometry.apex], [geometry.end, geometry.apex]);
  }
  return pairs;
}

/** Whether a geometry is a line that joins two points, in either direction. */
export function isLineBetween(geometry: ViewGeometry, [a, b]: readonly [NameId, NameId]): boolean {
  return (
    geometry.type === 'line' &&
    ((geometry.start === a && geometry.end === b) || (geometry.start === b && geometry.end === a))
  );
}

/**
 * The lines of a sketch that join a pair of {@link legPairs} of a curve: its legs, and lines the user drew there.
 *
 * # Cost
 * O(entities · pairs).
 */
export function linesOnLegs(curve: ViewGeometry, sketch: Revived<SketchView>): readonly NameId[] {
  const pairs = legPairs(curve);
  return sketch.entities
    .filter(({ geometry }) => pairs.some((pair) => isLineBetween(geometry, pair)))
    .map(({ name }) => name);
}

/**
 * Whether a construction line joins a pair from {@link legPairs} in either direction. Checks one specified
 * curve or all curves in the sketch.
 *
 * # Cost
 * O(points of the curve) for one geometry, O(entities with their points) for the sketch.
 */
export function isLeg(entity: Revived<SketchEntityView>, source: Revived<SketchView> | ViewGeometry): boolean {
  const { geometry } = entity;
  if (!entity.construction || geometry.type !== 'line') {
    return false;
  }
  const joins = (curve: ViewGeometry) => legPairs(curve).some((pair) => isLineBetween(geometry, pair));
  return 'entities' in source ? source.entities.some((curve) => joins(curve.geometry)) : joins(source);
}

/** What a pair of points is found by, whichever comes first. */
function pairKey([a, b]: readonly [NameId, NameId]): string {
  return a < b ? `${a} ${b}` : `${b} ${a}`;
}

/**
 * The legs of all curves of a sketch (see {@link isLeg}).
 *
 * # Cost
 * O(entities and their points).
 */
export function legsOf(sketch: Revived<SketchView>): ReadonlySet<NameId> {
  const joined = new Set(sketch.entities.flatMap(({ geometry }) => legPairs(geometry)).map(pairKey));
  const legs = sketch.entities.filter(
    ({ geometry, construction }) =>
      construction && geometry.type === 'line' && joined.has(pairKey([geometry.start, geometry.end])),
  );
  return new Set(legs.map(({ name }) => name));
}

/**
 * The ends of an open spline that have no handle point, as the fit points there: the first, then the last; none for a
 * closed spline.
 *
 * # Cost
 * O(1).
 */
export function endsWithoutHandle(geometry: SplineGeometry): readonly NameId[] {
  const { ends, points } = geometry;
  if (ends.type === 'closed') {
    return [];
  }
  const first = ends.start === null ? points[0] : undefined;
  const last = ends.end === null ? points[points.length - 1] : undefined;
  return [first, last].filter((point) => point !== undefined);
}

/**
 * The points an entity is built on, in the order of its geometry: of a spline its fit points, then its handle points,
 * as the kernel counts them; of a spline by control points its control points; of a conic its ends, its apex and its
 * shoulder.
 */
export function entityPoints(geometry: ViewGeometry): readonly NameId[] {
  switch (geometry.type) {
    case 'point':
      return [geometry.point];
    case 'line':
      return [geometry.start, geometry.end];
    case 'circle':
      return [geometry.center];
    case 'arc':
      return [geometry.center, geometry.start, geometry.mid, geometry.end];
    case 'ellipse':
      return [geometry.center, geometry.major, geometry.minor];
    case 'ellipticalArc':
      return [geometry.center, geometry.major, geometry.minor, geometry.start, geometry.mid, geometry.end];
    case 'conic':
      return [geometry.start, geometry.end, geometry.apex, geometry.shoulder];
    case 'interpolatingSpline':
      return [...geometry.points, ...splineHandles(geometry)];
    case 'controlPointSpline':
      return geometry.points;
    case 'text':
      return [geometry.origin, geometry.top];
    case 'fixedCurve':
      return geometry.ends ?? [];
    case 'fixedPlane':
      return [];
  }
}

/**
 * The entities that are the steps of a pattern: a construction line per direction, or the construction arc of its turn;
 * none of a pattern along a curve, which has none.
 */
export function stepsOf({ layout }: Revived<SketchPatternView>): readonly NameId[] {
  const steps = () => {
    switch (layout.type) {
      case 'linear':
        return [layout.first.step, layout.second?.step];
      case 'circular':
      case 'circularAboutLine':
        return [layout.turn];
      case 'alongCurve':
        return [];
    }
  };
  return steps().flatMap((step) => (step ? [step.entity] : []));
}

/**
 * The two curves that meet at a point with an end of each (see `curveEnds`), in the order of the sketch, where nothing
 * else is built on the point; none if there are none or others. Construction geometry on the point counts only where it
 * is one of the two (the diagonals of a rectangle about its centre end at its corners), the step of a pattern and the
 * leg of a curve (see `legsOf`) never. Two separate ends that lie on each other are one such point as well, where the
 * kernel pairs them (`cornerPartner`). Where more than two meet and some are not the user's (`followsTheModel`), e.g.
 * the boundary of the faces at a corner of theirs, one of those and another one stand for the corner: no tool cuts it
 * back, and the kernel says why.
 *
 * # Cost
 * O(entities with their points).
 */
export function cornerCurves(point: NameId, lookup: SketchLookup): readonly [NameId, NameId] | null {
  const partner = lookup.point(point)?.cornerPartner;
  const ends = partner === undefined ? [point] : [point, partner];
  const none = new Set([...lookup.sketch.patterns.flatMap(stepsOf), ...legsOf(lookup.sketch)]);
  const all = lookup.sketch.entities.filter(
    ({ name, geometry }) => !none.has(name) && entityPoints(geometry).some((own) => ends.includes(own)),
  );
  const drawn = all.filter(({ construction }) => !construction);
  const on = drawn.length === 2 ? drawn : all;
  const theirs = on.length > 2 ? on.find((entity) => followsTheModel(entity, lookup)) : undefined;
  const [first, second] = theirs ? [theirs, ...on.filter((entity) => entity !== theirs)] : on;
  const meet = on.every(({ geometry }) => curveEnds(geometry)?.some((end) => ends.includes(end)) === true);
  return first && second && (on.length === 2 || theirs) && meet ? [first.name, second.name] : null;
}

/**
 * Whether an entity is not the user's to change: it is the image of something of the model (see `isEditable`), or a
 * copy on another turn.
 */
function followsTheModel({ name, copy }: Revived<SketchEntityView>, lookup: SketchLookup): boolean {
  return !isEditable(name, lookup) || copy !== null;
}

/**
 * Whether a tool can cut two curves back from their corner (see `cornerCurves`): each is a line, an arc or a conic, and
 * neither is the image of something of the model or a copy on another turn. The kernel checks the angle and the lengths
 * on preview.
 *
 * # Cost
 * O(1).
 */
export function canBeCutBack(curves: readonly NameId[], lookup: SketchLookup): boolean {
  return curves.every((name) => {
    const entity = lookup.entity(name);
    return entity !== null && SEGMENTS.has(entity.geometry.type) && !followsTheModel(entity, lookup);
  });
}

/** The entity types that can be cut back from a corner. */
const SEGMENTS: ReadonlySet<string> = new Set(['line', 'arc', 'conic']);

/** The entity types without a curve: a point, a text (whose strokes are no curve of the sketch) and a fixed plane. */
const WITHOUT_CURVE: ReadonlySet<string> = new Set(['point', 'text', 'fixedPlane']);

/** Whether `name` is an entity of the sketch that is a curve, e.g. for a tangent chain. */
export function isCurveEntity(lookup: SketchLookup, name: NameId): boolean {
  const entity = lookup.entity(name);
  return entity !== null && !WITHOUT_CURVE.has(entity.geometry.type);
}

/**
 * How full the conic is that the kernel previews of the tool, the fraction of the way from its chord to its apex at
 * which it passes; none while it previews none.
 *
 * # Cost
 * O(entities).
 */
export function previewedFullness({ sketch }: SketchLookup): number | null {
  const conic = sketch.entities.find(({ name, fullness }) => fullness !== undefined && sketch.previewed.includes(name));
  return conic?.fullness ?? null;
}

/** The text entity the selection is, if it is one alone. */
export function selectedText(selection: readonly NameId[], lookup: SketchLookup): TextView | null {
  const [name] = selection;
  const entity = name === undefined || selection.length > 1 ? null : lookup.entity(name);
  return entity?.geometry.type === 'text' ? { ...entity, geometry: entity.geometry } : null;
}

/** The fewest fit points of an open spline: its two ends. */
export const OPEN_SPLINE_POINTS = 2;

/** The fewest fit points of a closed spline: a closed curve through two points would run back and forth. */
export const CLOSED_SPLINE_POINTS = 3;

/**
 * The lowest degree of a spline by control points with more than one span: every curve of the kernel is C2, which a
 * B-spline is at a simple inner knot only from the degree 3 on, so that one of degree 1 or 2 is a single span.
 */
export const SPANNING_DEGREE = 3;

/**
 * The fewest control points of a closed spline: a periodic B-spline is C2 at every knot from the spanning degree on,
 * with degree + 1 points.
 */
export const CLOSED_CONTROL_POINTS = SPANNING_DEGREE + 1;

/**
 * The most control points a spline by control points of a degree has, as the kernel takes it: degree + 1 below the
 * spanning degree (a single span), any number from it on.
 *
 * # Preconditions
 * `degree` ≥ 1.
 */
export function mostControlPoints(degree: number): number {
  return degree < SPANNING_DEGREE ? degree + 1 : Infinity;
}

/**
 * The degree of a spline by `points` control points that is drawn with the degree `chosen`: the chosen one, but at
 * most the number of points less one, the most one span of a B-spline over them has (two points give a line, three a
 * parabola), as the kernel lowers the degree of a spline that loses points.
 *
 * # Preconditions
 * `chosen` ≥ 1, `points` ≥ 2.
 */
export function controlPointDegree(chosen: number, points: number): number {
  return Math.min(chosen, points - 1);
}

/** Whether an entity is a spline, through points or by control points. */
export function isSpline(geometry: ViewGeometry): boolean {
  return geometry.type === 'interpolatingSpline' || geometry.type === 'controlPointSpline';
}

/**
 * Whether an entity is a freeform curve: a spline, or a fixed curve, which becomes a spline by control points where the
 * user changes it (see `isEditable`).
 */
export function isFreeform(geometry: ViewGeometry): boolean {
  return isSpline(geometry) || geometry.type === 'fixedCurve';
}

/**
 * Whether an entity lets go of points that are deleted, as the kernel decides it for `removePoint`: a spline does as
 * long as enough fit points are left to go on through, and always of its handles, without which its ends are natural;
 * a spline by control points as long as enough of them are left (its degree drops where they are too few for it); a
 * point entity is nothing besides its point and is deleted with it; every other kind needs each of its points.
 *
 * # Cost
 * O(points of the entity).
 */
export function letsGoOf(points: ReadonlySet<NameId>, geometry: ViewGeometry): boolean {
  const own = entityPoints(geometry);
  const left = own.filter((point) => !points.has(point)).length;
  switch (geometry.type) {
    case 'point':
      return true;
    case 'interpolatingSpline': {
      const fitLeft = geometry.points.filter((point) => !points.has(point)).length;
      return fitLeft >= (geometry.ends.type === 'closed' ? CLOSED_SPLINE_POINTS : OPEN_SPLINE_POINTS);
    }
    case 'controlPointSpline':
      return left >= (geometry.closed ? CLOSED_CONTROL_POINTS : OPEN_SPLINE_POINTS);
    case 'line':
    case 'circle':
    case 'arc':
    case 'ellipse':
    case 'ellipticalArc':
    case 'conic':
    case 'text':
    case 'fixedCurve':
    case 'fixedPlane':
      return left === own.length;
  }
}

/**
 * Whether an entity is of a kind that can be extended beyond its ends: a line, an arc, an open spline or an open fixed
 * curve, which becomes one (see `isEditable` for which of them can be changed).
 */
export function isExtendable(geometry: ViewGeometry): boolean {
  switch (geometry.type) {
    case 'line':
    case 'arc':
      return true;
    case 'interpolatingSpline':
    case 'controlPointSpline':
    case 'fixedCurve':
      return hasTwoEnds(geometry);
    case 'point':
    case 'circle':
    case 'ellipse':
    case 'ellipticalArc':
    case 'conic':
    case 'text':
    case 'fixedPlane':
      return false;
  }
}

/**
 * The start and end point of a curve with two ends, as the kernel counts them: of a line, an arc of a circle or an
 * ellipse, a conic, an open spline (through points its first and last fit point, by control points its first and last
 * control point, where it is clamped) and an open fixed curve; none of a closed curve, a point entity, a text and a
 * plane.
 */
export function curveEnds(geometry: ViewGeometry): readonly [NameId, NameId] | null {
  switch (geometry.type) {
    case 'line':
    case 'arc':
    case 'ellipticalArc':
    case 'conic':
      return [geometry.start, geometry.end];
    case 'interpolatingSpline':
    case 'controlPointSpline': {
      const { points } = geometry;
      const closed = geometry.type === 'interpolatingSpline' ? geometry.ends.type === 'closed' : geometry.closed;
      const [first] = points;
      const last = points.at(-1);
      return closed || first === undefined || last === undefined ? null : [first, last];
    }
    case 'fixedCurve':
      return geometry.ends;
    case 'point':
    case 'circle':
    case 'ellipse':
    case 'text':
    case 'fixedPlane':
      return null;
  }
}

/** Whether an entity is a curve with two ends, between which it can be split. */
export function hasTwoEnds(geometry: ViewGeometry): boolean {
  return curveEnds(geometry) !== null;
}

/**
 * The end point two curves share: the start of `a` if `b` begins or ends there, otherwise the end of `a` if it does;
 * none if they share no end point or one of them has no ends (see `curveEnds`).
 */
export function sharedEnd(a: ViewGeometry, b: ViewGeometry): NameId | null {
  const endsOfA = curveEnds(a);
  const endsOfB = curveEnds(b);
  return endsOfA?.find((end) => endsOfB?.includes(end) === true) ?? null;
}

/**
 * The point two curves of the sketch have in common by its structure, as the kernel finds it for a relation at a point
 * of both: the first point on `a` that is on `b` as well, where the points on a curve are its ends, the points between
 * them that it is built on, and the points a constraint holds on it (a point on the curve, the middle of a line, a
 * point at a fraction of a curve). Of a conic only an end counts, as only there its points give its tangent. None if
 * the sketch puts no point on both, however near they pass each other.
 *
 * # Cost
 * O(points of the curves + constraints).
 */
export function commonPoint(a: NameId, b: NameId, lookup: SketchLookup): NameId | null {
  const onB = new Set(pointsOn(b, lookup));
  const isTold = (curve: NameId, point: NameId) => {
    const geometry = lookup.entity(curve)?.geometry;
    return geometry?.type !== 'conic' || curveEnds(geometry)?.includes(point) === true;
  };
  return pointsOn(a, lookup).find((point) => onB.has(point) && isTold(a, point) && isTold(b, point)) ?? null;
}

/** The points on a curve of the sketch by its structure (see `commonPoint`), its ends first. */
function pointsOn(curve: NameId, lookup: SketchLookup): readonly NameId[] {
  const geometry = lookup.entity(curve)?.geometry;
  const own = geometry === undefined ? [] : [...(curveEnds(geometry) ?? []), ...pointsBetweenEnds(geometry)];
  const held = lookup.sketch.constraints.flatMap(({ constraint }) =>
    (constraint.type === 'pointOnCurve' || constraint.type === 'curveFraction' || constraint.type === 'midpoint') &&
    constraint.curve === curve
      ? [constraint.point]
      : [],
  );
  return [...own, ...held];
}

/** The points of the geometry of a curve with two ends that lie on it between them. */
function pointsBetweenEnds(geometry: ViewGeometry): readonly NameId[] {
  switch (geometry.type) {
    case 'arc':
    case 'ellipticalArc':
      return [geometry.mid];
    case 'conic':
      return [geometry.shoulder];
    case 'interpolatingSpline':
      return geometry.points.slice(1, -1);
    case 'controlPointSpline':
    case 'point':
    case 'line':
    case 'circle':
    case 'ellipse':
    case 'text':
    case 'fixedCurve':
    case 'fixedPlane':
      return [];
  }
}

/**
 * The curves with two ends a point of the sketch lies on between them, as far as the sketch says so: those a
 * `PointOnCurve` or a `Midpoint` keeps it on, the arc it is the middle of, the conic it is the shoulder of, and the
 * spline it is a fit point of; each once. Only those that can be cut (see `isEditable`).
 *
 * # Cost
 * O(entities with their points + constraints).
 */
export function piecesThrough(point: NameId, lookup: SketchLookup): readonly NameId[] {
  const pieces = new Set<NameId>();
  for (const { constraint } of lookup.sketch.constraints) {
    if ((constraint.type === 'pointOnCurve' || constraint.type === 'midpoint') && constraint.point === point) {
      pieces.add(constraint.curve);
    }
  }
  for (const { name, geometry } of lookup.sketch.entities) {
    if (pointsBetweenEnds(geometry).includes(point)) {
      pieces.add(name);
    }
  }
  return [...pieces].filter((name) => {
    const entity = lookup.entity(name);
    return entity !== null && isEditable(name, lookup) && hasTwoEnds(entity.geometry);
  });
}

/** The kinds of entities that are ellipses or arcs of them. */
export function isElliptical(geometry: ViewGeometry): boolean {
  return geometry.type === 'ellipse' || geometry.type === 'ellipticalArc';
}

/** The kinds of entities that are curves with a radius. */
export function isRound(geometry: ViewGeometry): boolean {
  return geometry.type === 'circle' || geometry.type === 'arc';
}

/**
 * The names of the objects a constraint refers to (points, entities, objects of the model before the sketch), in the
 * order of its fields; never its value or its other settings.
 *
 * # Preconditions
 * None.
 */
export function constrainedNames(constraint: ViewConstraint): readonly NameId[] {
  switch (constraint.type) {
    case 'horizontalLine':
    case 'verticalLine':
    case 'depthLine':
      return [constraint.line];
    case 'horizontalPoints':
    case 'verticalPoints':
    case 'depthPoints':
    case 'concentric':
    case 'equalRadius':
    case 'pointPointDistance':
    case 'horizontalDistance':
    case 'verticalDistance':
    case 'depthDistance':
      return [constraint.a, constraint.b];
    case 'parallel':
    case 'collinear':
    case 'equalLength':
    case 'lineLineDistance':
    case 'angle':
      return [constraint.lineA, constraint.lineB];
    case 'perpendicular':
    case 'tangent':
    case 'curvatureContinuous':
    case 'g3':
      return [constraint.curveA, constraint.curveB];
    case 'pointLineDistance':
      return [constraint.point, constraint.line];
    case 'symmetric':
      return [constraint.a, constraint.b, constraint.line];
    case 'pointOnCurve':
    case 'midpoint':
      return [constraint.point, constraint.curve];
    case 'pointOnPlane':
      return [constraint.point, constraint.plane];
    case 'lineOnPlane':
      return [constraint.line, constraint.plane];
    case 'fix':
      return [constraint.point];
    case 'radius':
    case 'diameter':
      return [constraint.circle];
    case 'arcAngle':
      return [constraint.arc];
    case 'rho':
      return [constraint.conic];
    case 'equalDistance':
    case 'distanceRatio':
      return [constraint.a, constraint.b, constraint.c, constraint.d];
    case 'curveFraction':
      return [constraint.point, constraint.curve];
  }
}

/**
 * The curve or, of a vertex or a point of an earlier sketch, the point that the sketch took from the object `source` of the
 * model alone (Convert of one object, as a relation that names it makes it); none if it took none, or several.
 *
 * # Cost
 * O(derivations + entities + points).
 */
function takenFrom(source: NameId, { sketch }: SketchLookup): NameId | null {
  const taking = sketch.derivations.find(
    ({ kind, sources }) => kind.type === 'convert' && sources.length === 1 && sources[0] === source,
  );
  const of = ({ derivation }: { readonly derivation: NameId | null }) =>
    taking !== undefined && derivation === taking.name;
  const curves = sketch.entities.filter(of);
  const [only, second] = curves.length > 0 ? curves : sketch.points.filter(of);
  return only && !second ? only.name : null;
}

/**
 * The point or entity a reference names in the sketch as it is: itself, its copy on another turn, for an object of the
 * model what the sketch took from it (see `takenFrom`), and for a point of a curve of the model that point of the curve
 * taken; none where the sketch holds no such object yet, and for a reference into a batch.
 */
function objectNow(ref: Ref, lookup: SketchLookup): NameId | null {
  switch (ref.type) {
    case 'name':
      return lookup.outside(ref.name) === null ? ref.name : takenFrom(ref.name, lookup);
    case 'onTurn': {
      const original = objectNow(ref.of, lookup);
      const isCopy = ({ copy }: Pick<Revived<SketchPointView>, 'copy'>) =>
        copy !== null && copy.of === original && copy.turn === ref.turn;
      return (lookup.sketch.points.find(isCopy) ?? lookup.sketch.entities.find(isCopy))?.name ?? null;
    }
    case 'pointOf': {
      const curve = takenFrom(ref.curve, lookup);
      const geometry = curve === null ? undefined : lookup.entity(curve)?.geometry;
      if (geometry?.type === 'arc') {
        return geometry[ref.role];
      }
      return geometry?.type === 'circle' && ref.role === 'center' ? geometry.center : null;
    }
    case 'created':
    case 'pierce':
      return null;
  }
}

/**
 * Whether the sketch already has a geometric relation: a constraint of the same kind on the same objects, in any order,
 * as every kind means the same whichever of its points or curves is named first. A second one would say nothing, and
 * stay behind where the user deletes the first.
 *
 * # Cost
 * O(constraints + derivations + entities + points).
 */
export function hasRelation(relation: OpConstraint, lookup: SketchLookup): boolean {
  if ('value' in relation) {
    return false;
  }
  const refs = Object.values(relation).filter((field) => typeof field === 'object');
  const names = refs.map((ref) => objectNow(ref, lookup));
  return lookup.sketch.constraints.some(({ constraint }) => {
    const constrained = constrainedNames(constraint);
    return (
      constraint.type === relation.type &&
      constrained.length === names.length &&
      constrained.every((name) => names.includes(name)) &&
      names.every((name) => name !== null && constrained.includes(name))
    );
  });
}

/**
 * The points of what the sketch draws in its frame, in world coordinates: its points and those along its curves. The
 * origin counts only as a point of a curve, as every sketch has it, also one drawn far from it.
 *
 * # Cost
 * O(n) for the n points and points along the curves.
 */
export function drawnPoints(sketch: Revived<SketchView>): readonly Vec3[] {
  const points = sketch.points.filter((point) => point.name !== sketch.origin).map((point): Vec3 => point.position);
  const curves = sketch.entities.flatMap((entity) =>
    entity.polylines.flatMap((polyline) =>
      Array.from({ length: polyline.length / 3 }, (_, i): Vec3 => [
        polyline[3 * i] ?? 0,
        polyline[3 * i + 1] ?? 0,
        polyline[3 * i + 2] ?? 0,
      ]),
    ),
  );
  return [...points, ...curves].map((point) => frameToWorld(sketch.frame, point));
}
