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
   * Appends an operation and returns the reference to the first object it creates (a point, an entity or a
   * constraint; operations that create nothing are added the same way and their reference is not used).
   *
   * # Preconditions
   * References in `op` to objects of this batch were returned by earlier calls.
   */
  add(op: Op): Ref {
    this.#ops.push(op);
    return { type: 'created', op: this.#ops.length - 1, index: 0 };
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
  if (ref.type === 'name') {
    return ref;
  }
  const name = created[ref.op]?.[ref.index];
  return name === undefined ? null : named(name);
}

/** How the preview of a batch on the open sketch ended. */
export type SketchPreviewResult =
  /** The store shows the sketch with the batch applied. */
  | { readonly kind: 'shown' }
  /** The kernel refused the batch; the sketch shows what it showed before. */
  | { readonly kind: 'refused'; readonly error: Revived<RequestError> }
  /** A newer preview, or the end of the preview, took its place. */
  | { readonly kind: 'superseded' }
  /** No kernel answered; the store has told the user. */
  | { readonly kind: 'failed' };

/** How a request on the open sketch ended. */
export type SketchOpResult =
  | { readonly kind: 'ok'; readonly sketch: Revived<SketchView> }
  /** The kernel refused it, or no kernel answered; the store has told the user. */
  | { readonly kind: 'failed' }
  /** A newer request with the same replace tag took its place. */
  | { readonly kind: 'superseded' };
