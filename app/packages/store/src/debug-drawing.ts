// Drawing a variable of the stopped kernel: which function of the debug server draws a value of its type, the call the
// debugger evaluates for it, and the envelope it reads back from memory. The functions take the value's address (an ID
// its index and the address of a world) and return the address of the envelope of a DebugView; the tables of them are
// generated from the debug server.
import {
  DEBUG_LENGTH_FUNCTION,
  DEBUG_OBJECT_RENDERERS,
  DEBUG_RENDERERS,
  type DebugView,
  decodeEnvelope,
  type Revived,
} from '@purrametric/protocol';

/** The prefixes of the debugger's names of pointer and reference types: the value is the address already. */
const POINTER_PREFIXES = ['&mut ', '&', '*const ', '*mut '] as const;

/** The call that draws the value of an expression, in the language of the kernel, or none if no function draws it. */
export interface DrawingCall {
  /** The call of the drawing function, e.g. `pm_server::debug::pm_debug_curve(&curve)`. */
  readonly draw: string;
  /** The call that gives the length of the envelope the drawing returned. */
  readonly length: string;
}

/** The type of a world, in which an ID is drawn. */
export const WORLD_TYPE = 'pm_topology::world::World';

/** An ID as its pretty printer writes it, e.g. `EdgeId(16)`, with its index. */
const ID_TEXT = /^[A-Za-z]+Id\((\d+)\)$/;

/** A variable as the debugger names it: an expression in a frame and its type. */
export interface NamedVariable {
  readonly expression: string;
  readonly type: string;
}

/** A type without the prefix of a pointer or reference, and whether it had one. */
function pointee(type: string): { readonly base: string; readonly pointer: boolean } {
  const prefix = POINTER_PREFIXES.find((p) => type.startsWith(p));
  return prefix === undefined ? { base: type, pointer: false } : { base: type.slice(prefix.length), pointer: true };
}

/** The address of a variable: the variable itself for a pointer or a reference, else `&expression`. */
function addressOf(variable: NamedVariable): string {
  return pointee(variable.type).pointer ? variable.expression : `&${variable.expression}`;
}

/**
 * Whether a type is an ID, whose object is drawn in a world (see `DEBUG_OBJECT_RENDERERS`).
 *
 * # Preconditions
 * `type` is a type as the debugger names it; a pointer or a reference to an ID counts as the ID.
 */
export function isIdType(type: string): boolean {
  return DEBUG_OBJECT_RENDERERS[pointee(type).base] !== undefined;
}

/**
 * The call that draws a variable of type `type` named by `expression`, or none if no function draws its type. A value
 * is passed by its address (see `addressOf`). An ID is passed by its index, which `expression` gives as the ID is
 * written (e.g. `EdgeId(16)`, see `drawingKey`), together with the address of `world`, the world it is drawn in; there
 * is no call for an ID without a world.
 *
 * # Preconditions
 * `expression` names the variable in the frame the call is evaluated in, or is the ID for an ID; `world`, if given,
 * names a world there.
 */
export function drawingCall(type: string, expression: string, world: NamedVariable | null = null): DrawingCall | null {
  const { base } = pointee(type);
  const length = `${DEBUG_LENGTH_FUNCTION}()`;
  const object = DEBUG_OBJECT_RENDERERS[base];
  if (object !== undefined) {
    const index = ID_TEXT.exec(expression)?.[1];
    return index === undefined || world === null ? null : { draw: `${object}(${index}, ${addressOf(world)})`, length };
  }
  const draw = DEBUG_RENDERERS[base];
  return draw === undefined ? null : { draw: `${draw}(${addressOf({ expression, type })})`, length };
}

/**
 * What a variable is drawn as, its key among the drawn variables, or none if it cannot be drawn: an ID by the ID as
 * its pretty printer writes it in `value` (so also an ID in a container, which has no expression), drawn anew in the
 * world of every frame; any other drawable value by its `expression`.
 *
 * # Preconditions
 * None.
 */
export function drawingKey(type: string, expression: string | null, value: string | null): string | null {
  if (isIdType(type)) {
    return value !== null && ID_TEXT.test(value) ? value : null;
  }
  return expression !== null && DEBUG_RENDERERS[pointee(type).base] !== undefined ? expression : null;
}

/**
 * The first variable among `variables` that is a world or a pointer or reference to one, or none.
 *
 * # Preconditions
 * The types are as the debugger names them.
 */
export function worldAmong(variables: readonly NamedVariable[]): NamedVariable | null {
  return variables.find((v) => pointee(v.type).base === WORLD_TYPE) ?? null;
}

/** A name of a field the debugger can access as it is: an identifier of the language. */
const FIELD = /^[A-Za-z_][A-Za-z0-9_]*$/;

/**
 * The expression of a member of a variable, from the variable's expression and type and the member's name as the
 * debugger lists it, or none where the name is no field (an element of a list, a value of a pretty printer). The
 * debugger gives no expression of its own for members, so it is built here: `parent.field`, through a pointer or a
 * reference `(*parent).field`.
 *
 * # Preconditions
 * None.
 */
export function memberExpression(parent: string, parentType: string, name: string): string | null {
  if (!FIELD.test(name)) {
    return null;
  }
  return pointee(parentType).pointer ? `(*${parent}).${name}` : `${parent}.${name}`;
}

/** The first hexadecimal address in a value as the debugger writes it, e.g. `(*mut u8) 0x7ffff0001190`. */
const ADDRESS = /0x[0-9a-f]+/i;

/**
 * The address in the result of an evaluated drawing call, or none.
 *
 * # Preconditions
 * None.
 */
export function addressIn(result: string): string | null {
  return ADDRESS.exec(result)?.[0] ?? null;
}

/**
 * The drawn values of an envelope the debugger read from memory, as base64.
 *
 * # Errors
 * Throws `EnvelopeError` when the bytes are no envelope: the read was cut short.
 */
export function decodeDrawing(base64: string): Revived<DebugView> {
  const bytes = Uint8Array.from(atob(base64), (c) => c.charCodeAt(0));
  return decodeEnvelope<DebugView>(bytes.buffer);
}
