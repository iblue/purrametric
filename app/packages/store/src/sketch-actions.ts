// Drawing actions on the open sketch, as the sketcher's tools produce them, and their translation into the kernel's
// sketch operations. A tool creates points and entities before it knows their names (the kernel names them), so an
// action refers to an object it creates by a ticket; the runner sends the operations one after the other and
// resolves each ticket to the name the kernel returned for it.
import type { ConstraintSpec, EntitySpec, NameId, Revived, SketchOp, SketchView } from '@purrametric/protocol';

/** A position in the sketch's own coordinates (its plane is z = 0), millimetres. */
export type SketchPosition = readonly [number, number, number];

/** Stands for the name of an object an action creates, before the kernel named it. */
export interface Ticket {
  readonly ticket: number;
}

/** An object of the sketch: one that exists, by its name, or one an action creates, by its ticket. */
export type SketchRef = { readonly name: NameId } | Ticket;

/** An entity to create, on references to its points. */
export type EntityDraft =
  | { readonly type: 'point'; readonly point: SketchRef }
  | { readonly type: 'line'; readonly start: SketchRef; readonly end: SketchRef }
  | { readonly type: 'circle'; readonly center: SketchRef; readonly radius: number }
  | {
      readonly type: 'arc';
      readonly center: SketchRef;
      readonly start: SketchRef;
      readonly mid: SketchRef;
      readonly end: SketchRef;
    };

/** A constraint the drawing tools add on objects they create (the others are complete specs). */
export type ConstraintDraft =
  | { readonly type: 'horizontalLine'; readonly line: SketchRef }
  | { readonly type: 'verticalLine'; readonly line: SketchRef }
  | { readonly type: 'pointOnCurve'; readonly point: SketchRef; readonly curve: SketchRef }
  | { readonly type: 'midpoint'; readonly point: SketchRef; readonly line: SketchRef }
  | { readonly type: 'spec'; readonly constraint: Revived<ConstraintSpec> };

/** One step of a drawing. */
export type SketchAction =
  /** A new point; its name resolves `ticket`. */
  | { readonly type: 'addPoint'; readonly ticket: Ticket; readonly position: SketchPosition }
  /** A new entity; its name resolves `ticket`, if given. */
  | {
      readonly type: 'addEntity';
      readonly ticket: Ticket | null;
      readonly geometry: EntityDraft;
      readonly construction: boolean;
    }
  | { readonly type: 'addConstraint'; readonly constraint: ConstraintDraft }
  /** An operation on existing objects only. */
  | { readonly type: 'operation'; readonly op: Revived<SketchOp> };

/** How a sketch operation ended. */
export type SketchOpResult =
  | { readonly kind: 'ok'; readonly sketch: Revived<SketchView> }
  /** The kernel refused it, or no kernel answered; the store has told the user. */
  | { readonly kind: 'failed' }
  /** A newer operation with the same replace tag took its place. */
  | { readonly kind: 'superseded' };

/** Sends one operation to the open sketch. */
export type SendSketchOp = (op: Revived<SketchOp>) => Promise<SketchOpResult>;

/** Thrown inside the runner when an action refers to a ticket that is not resolved. */
class UnresolvedTicket extends Error {
  override readonly name = 'UnresolvedTicket';
}

/**
 * Runs drawing actions as sketch operations, in order, and remembers the names of the tickets they resolve, so that
 * later actions (also of later runs) can refer to them.
 *
 * Invariant: every ticket in `#names` was resolved by the kernel in the current open sketch.
 */
export class SketchActionRunner {
  readonly #names = new Map<number, NameId>();
  #nextTicket = 1;

  /** A new ticket, unique for the runner's lifetime. */
  ticket(): Ticket {
    return { ticket: this.#nextTicket++ };
  }

  /** The name a ticket was resolved to, or none yet. */
  resolved(ticket: Ticket): NameId | null {
    return this.#names.get(ticket.ticket) ?? null;
  }

  /** Forgets the resolved tickets, e.g. when another sketch opens. */
  reset(): void {
    this.#names.clear();
  }

  /**
   * Sends the actions one by one and stops at the first that fails.
   *
   * # Preconditions
   * None.
   *
   * # Errors
   * Resolves with the result of the failed operation, or `failed` without sending anything for an action that refers
   * to a ticket no earlier action resolved (because the action that should have failed before).
   *
   * # Cost
   * One request per action.
   */
  async run(actions: readonly SketchAction[], send: SendSketchOp): Promise<SketchOpResult> {
    let last: SketchOpResult = { kind: 'failed' };
    for (const action of actions) {
      let op: Revived<SketchOp>;
      try {
        op = this.#operation(action);
      } catch (error) {
        if (error instanceof UnresolvedTicket) {
          return { kind: 'failed' };
        }
        throw error;
      }
      // Each operation needs the names its predecessors created, so they cannot be sent together.
      // oxlint-disable-next-line no-await-in-loop
      last = await send(op);
      if (last.kind !== 'ok') {
        return last;
      }
      const ticket = action.type === 'addPoint' || action.type === 'addEntity' ? action.ticket : null;
      const created = last.sketch.created[0];
      if (ticket && created !== undefined) {
        this.#names.set(ticket.ticket, created);
      }
    }
    return last;
  }

  /** The sketch operation of an action, with its references resolved. */
  #operation(action: SketchAction): Revived<SketchOp> {
    switch (action.type) {
      case 'addPoint':
        return { type: 'addPoint', position: action.position };
      case 'addEntity':
        return { type: 'addEntity', geometry: this.#entity(action.geometry), construction: action.construction };
      case 'addConstraint':
        return { type: 'addConstraint', constraint: this.#constraint(action.constraint) };
      case 'operation':
        return action.op;
    }
  }

  #entity(draft: EntityDraft): Revived<EntitySpec> {
    switch (draft.type) {
      case 'point':
        return { type: 'point', point: this.#name(draft.point) };
      case 'line':
        return { type: 'line', start: this.#name(draft.start), end: this.#name(draft.end) };
      case 'circle':
        return { type: 'circle', center: this.#name(draft.center), radius: draft.radius };
      case 'arc':
        return {
          type: 'arc',
          center: this.#name(draft.center),
          start: this.#name(draft.start),
          mid: this.#name(draft.mid),
          end: this.#name(draft.end),
        };
    }
  }

  #constraint(draft: ConstraintDraft): Revived<ConstraintSpec> {
    switch (draft.type) {
      case 'horizontalLine':
        return { type: 'horizontalLine', line: this.#name(draft.line) };
      case 'verticalLine':
        return { type: 'verticalLine', line: this.#name(draft.line) };
      case 'pointOnCurve':
        return { type: 'pointOnCurve', point: this.#name(draft.point), curve: this.#name(draft.curve) };
      case 'midpoint':
        return { type: 'midpoint', point: this.#name(draft.point), line: this.#name(draft.line) };
      case 'spec':
        return draft.constraint;
    }
  }

  #name(ref: SketchRef): NameId {
    if ('name' in ref) {
      return ref.name;
    }
    const name = this.#names.get(ref.ticket);
    if (name === undefined) {
      throw new UnresolvedTicket(`ticket ${ref.ticket} is not resolved`);
    }
    return name;
  }
}
