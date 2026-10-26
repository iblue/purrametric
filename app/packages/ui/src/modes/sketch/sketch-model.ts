// Access to the open sketch as the kernel sent it: its points, entities and constraints by name, and the points an
// entity is built on.
import type {
  NameId,
  Revived,
  SketchConstraintView,
  SketchEntityView,
  SketchPointView,
  SketchView,
} from '@purrametric/protocol';
import type { Op, SketchPosition } from '@purrametric/store';

/** The geometry of an entity of the sketch as the kernel sends it, on the names of its points. */
export type ViewGeometry = Revived<SketchEntityView>['geometry'];

/** A constraint of the sketch as the kernel sends it, on names. */
export type ViewConstraint = Revived<SketchConstraintView>['constraint'];

/** The geometry of an entity in an operation, on references to its points. */
export type OpGeometry = Extract<Op, { readonly type: 'addEntity' }>['geometry'];

/** A constraint in an operation, on references. */
export type OpConstraint = Extract<Op, { readonly type: 'addConstraint' }>['constraint'];

/** The objects of a sketch by name. */
export interface SketchLookup {
  readonly sketch: Revived<SketchView>;
  point(name: NameId): Revived<SketchPointView> | null;
  entity(name: NameId): Revived<SketchEntityView> | null;
  constraint(name: NameId): Revived<SketchConstraintView> | null;
  /** The position of a point, or none if the sketch has no such point. */
  position(name: NameId): SketchPosition | null;
  /** The sketch's origin, a point fixed at (0, 0). */
  readonly origin: NameId;
}

/**
 * Indexes a sketch by name.
 *
 * # Cost
 * O(points + entities + constraints) once; every lookup O(1).
 */
export function lookupSketch(sketch: Revived<SketchView>): SketchLookup {
  const points = new Map(sketch.points.map((point) => [point.name, point]));
  const entities = new Map(sketch.entities.map((entity) => [entity.name, entity]));
  const constraints = new Map(sketch.constraints.map((constraint) => [constraint.name, constraint]));
  return {
    sketch,
    point: (name) => points.get(name) ?? null,
    entity: (name) => entities.get(name) ?? null,
    constraint: (name) => constraints.get(name) ?? null,
    position: (name) => points.get(name)?.position ?? null,
    origin: sketch.origin,
  };
}

/** The points an entity is built on, in the order of its geometry. */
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
  }
}

/** The kinds of entities that are curves with a radius. */
export function isRound(geometry: ViewGeometry): boolean {
  return geometry.type === 'circle' || geometry.type === 'arc';
}
