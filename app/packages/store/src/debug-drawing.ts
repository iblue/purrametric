// Drawing a variable of the stopped kernel: which function of the debug server draws a value of its type, the call the
// debugger evaluates for it, and the envelope it reads back from memory. The functions take the value's address and
// return the address of the envelope of a DebugView; the table of them is generated from the debug server.
import {
  DEBUG_LENGTH_FUNCTION,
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

/**
 * The call that draws a variable of type `type` named by `expression`: the variable's address is the variable itself
 * for a pointer or a reference to a drawable type, else `&expression`.
 *
 * # Preconditions
 * `expression` names the variable in the frame the call is evaluated in.
 */
export function drawingCall(type: string, expression: string): DrawingCall | null {
  const prefix = POINTER_PREFIXES.find((p) => type.startsWith(p));
  const base = prefix === undefined ? type : type.slice(prefix.length);
  const draw = DEBUG_RENDERERS[base];
  if (draw === undefined) {
    return null;
  }
  const address = prefix === undefined ? `&${expression}` : expression;
  return { draw: `${draw}(${address})`, length: `${DEBUG_LENGTH_FUNCTION}()` };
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
  const pointer = POINTER_PREFIXES.some((p) => parentType.startsWith(p));
  return pointer ? `(*${parent}).${name}` : `${parent}.${name}`;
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
