// Batches of operations on the open sketch, as the sketcher's tools build them. A batch is one request and one step
// of the sketch's history; it applies completely or not at all. Later operations of a batch refer to objects that
// earlier ones create, by the operation's position in the batch (a rectangle is one batch of points, lines and
// constraints).
import type { NameId, RequestError, Revived, SketchOp, SketchRef, SketchView } from '@purrametric/protocol';

/** A position in the sketch's own coordinates (its plane is z = 0), millimetres. */
export type SketchPosition = readonly [number, number, number];

/** A reference to an object of the sketch in an operation. */
export type Ref = Revived<SketchRef>;

/** An operation on the open sketch, as the store sends it. */
export type Op = Revived<SketchOp>;

/** The reference to an existing object. */
export function named(name: NameId): Ref {
  return { type: 'name', name };
}

/**
 * The reference to an existing point or entity as seen `turn` turns on in the flat of a Surface Sketch: its copy there,
 * which the kernel makes and keeps; the object itself for turn 0, as in every other sketch.
 */
export function turned(name: NameId, turn: number): Ref {
  return turn === 0 ? named(name) : { type: 'onTurn', name, turn };
}

/**
 * Collects the operations of one batch.
 *
 * Invariant: every reference `add` returned points to an operation of this batch before any later one.
 */
export class SketchBatch {
  readonly #ops: Op[] = [];

  /** The operations, in order. */
  get ops(): readonly Op[] {
    return this.#ops;
  }

  /**
   * Appends an operation and returns the reference to an object it creates (a point, an entity or a constraint): the
   * first, or the one at `index` in the order in which it creates them. Operations that create nothing are added the
   * same way and their reference is not used.
   *
   * # Preconditions
   * References in `op` to objects of this batch were returned by earlier calls; the operation creates more than
   * `index` objects if the reference is used.
   */
  add(op: Op, index = 0): Ref {
    this.#ops.push(op);
    return { type: 'created', op: this.#ops.length - 1, index };
  }
}

/**
 * The reference to the same object after its batch was applied: a reference to a created object becomes its name.
 *
 * # Preconditions
 * `created` is `SketchView.created` of the reply to the reference's batch.
 *
 * # Errors
 * Returns none if the reply does not list the object (a batch the kernel applied differently than built).
 */
export function resolveRef(ref: Ref, created: Revived<SketchView>['created']): Ref | null {
  if (ref.type !== 'created') {
    return ref;
  }
  const name = created[ref.op]?.[ref.index];
  return name === undefined ? null : named(name);
}

/** How a request on the open sketch ended. */
export type SketchOpResult =
  | { readonly kind: 'ok'; readonly sketch: Revived<SketchView> }
  /** The kernel refused it; the sketch shows what it showed before. The store has told the user unless it was asked not to. */
  | { readonly kind: 'refused'; readonly error: Revived<RequestError> }
  /** No kernel answered, or the reply was not a sketch; the store has told the user. */
  | { readonly kind: 'failed' }
  /** A newer request with the same replace tag took its place. */
  | { readonly kind: 'superseded' };
