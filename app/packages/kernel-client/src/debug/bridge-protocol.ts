// The contract between the debug bridge of the development server and the pages: the event of Vite's WebSocket that
// carries DAP messages, the bridge's own request, where it serves the kernel's sources, and the guards that tell the
// kinds of DAP messages apart. A module without imports other than types, so that the bridge, which Node loads with
// the development server's configuration, can import it as it is.
import type { DebugProtocol } from '@vscode/debugprotocol';

/** The custom event of Vite's WebSocket that carries DAP messages, in both directions. */
export const DAP_EVENT = 'pm:dap';

/**
 * The bridge's own request, which it answers without the debugger: whether a debugger runs the kernel and, if it is
 * stopped, in which thread. A page that opens while the kernel is stopped learns it from here.
 */
export const SESSION_REQUEST = 'pmSession';

/** The answer to [`SESSION_REQUEST`]. */
export interface SessionBody {
  /** Whether the development server runs the kernel under a debugger. */
  readonly available: boolean;
  /** The thread the kernel stopped in, or none while it runs (or without a debugger). */
  readonly stoppedThread: number | null;
  /**
   * Whether the kernel under gdb has ended, e.g. because it could not listen on its port; its output in the terminal
   * of the development server says why.
   */
  readonly exited: boolean;
  /** The breakpoints gdb has, as the last `setBreakpoints` of any page left them, per source. */
  readonly breakpoints: readonly SourceBreakpoints[];
  /** The kernel's directory, absolute: the root of the sources the bridge serves. */
  readonly kernel: string;
}

/** The lines of one source file with a breakpoint. */
export interface SourceBreakpoints {
  /** The file, as gdb names it. */
  readonly path: string;
  /** The lines, ascending, starting at 1. */
  readonly lines: readonly number[];
}

/** The path under which the bridge serves source files; the query parameter [`SOURCE_PARAMETER`] names the file. */
export const SOURCE_PATH = '/debug/source';

/** The query parameter of a source request: the file, absolute or relative to the kernel's directory. */
export const SOURCE_PARAMETER = 'path';

/** Whether a parsed JSON value is a DAP message: an object with a sequence number and a type. */
export function isProtocolMessage(value: unknown): value is DebugProtocol.ProtocolMessage {
  return (
    typeof value === 'object' &&
    value !== null &&
    'seq' in value &&
    typeof value.seq === 'number' &&
    'type' in value &&
    typeof value.type === 'string'
  );
}

/** Whether a DAP message is a request. */
export function isRequest(message: DebugProtocol.ProtocolMessage): message is DebugProtocol.Request {
  return message.type === 'request';
}

/** Whether a DAP message is a response. */
export function isResponse(message: DebugProtocol.ProtocolMessage): message is DebugProtocol.Response {
  return message.type === 'response';
}

/** Whether a DAP message is an event. */
export function isEvent(message: DebugProtocol.ProtocolMessage): message is DebugProtocol.Event {
  return message.type === 'event';
}
