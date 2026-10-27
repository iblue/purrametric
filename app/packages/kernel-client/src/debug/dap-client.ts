// The client side of a debugger of the native kernel: requests of the Debug Adapter Protocol (DAP) with their
// responses, and the debugger's events, over a channel to the debug bridge of the development server, which runs the
// kernel's debug server under gdb. The client knows no channel of its own; the composition hands it one.
import type { DebugProtocol } from '@vscode/debugprotocol';

import { isEvent, isResponse, SESSION_REQUEST, type SessionBody } from './bridge-protocol';

/** Carries DAP messages between the client and the debug bridge. */
export interface DapChannel {
  /** Sends a message to the bridge. */
  send(message: DebugProtocol.ProtocolMessage): void;
  /** Calls `listener` with every message of the bridge until the returned function is called. */
  listen(listener: (message: DebugProtocol.ProtocolMessage) => void): () => void;
}

/**
 * The requests the client sends: per command its arguments and the body of its response; `undefined` for a response
 * without a body, which the protocol's types leave as `any`.
 */
export interface DapRequests {
  readonly [SESSION_REQUEST]: readonly [Record<string, never>, SessionBody];
  readonly threads: readonly [Record<string, never>, DebugProtocol.ThreadsResponse['body']];
  readonly stackTrace: readonly [DebugProtocol.StackTraceArguments, DebugProtocol.StackTraceResponse['body']];
  readonly scopes: readonly [DebugProtocol.ScopesArguments, DebugProtocol.ScopesResponse['body']];
  readonly variables: readonly [DebugProtocol.VariablesArguments, DebugProtocol.VariablesResponse['body']];
  readonly setBreakpoints: readonly [
    DebugProtocol.SetBreakpointsArguments,
    DebugProtocol.SetBreakpointsResponse['body'],
  ];
  readonly continue: readonly [DebugProtocol.ContinueArguments, DebugProtocol.ContinueResponse['body']];
  readonly pause: readonly [DebugProtocol.PauseArguments, undefined];
  readonly next: readonly [DebugProtocol.NextArguments, undefined];
  readonly stepIn: readonly [DebugProtocol.StepInArguments, undefined];
  readonly stepOut: readonly [DebugProtocol.StepOutArguments, undefined];
  readonly evaluate: readonly [DebugProtocol.EvaluateArguments, DebugProtocol.EvaluateResponse['body']];
  readonly readMemory: readonly [DebugProtocol.ReadMemoryArguments, DebugProtocol.ReadMemoryResponse['body']];
}

/** A command of [`DapRequests`]. */
export type DapCommand = keyof DapRequests;

/**
 * A request the debugger refused. Invariant: `detail` is the debugger's message for developers, shown as it is by the
 * debug tools.
 */
export class DapError extends Error {
  override readonly name = 'DapError';

  /**
   * Creates the error.
   *
   * # Preconditions
   * None.
   */
  constructor(
    readonly command: string,
    readonly detail: string,
  ) {
    super(`${command}: ${detail}`);
  }
}

/** A request waiting for its response. */
interface Pending {
  readonly command: string;
  /** Takes the successful response. */
  readonly resolve: (response: DebugProtocol.Response) => void;
  readonly reject: (error: Error) => void;
}

/**
 * The client. Invariant: every request sent and not yet answered is in `pending` under its sequence number; numbers
 * are given out in order from 1.
 */
export class DapClient {
  private seq = 0;
  private readonly pending = new Map<number, Pending>();
  private readonly listeners = new Set<(event: DebugProtocol.Event) => void>();
  private readonly stop: () => void;

  /**
   * Creates the client on a channel and listens to it until disposed.
   *
   * # Preconditions
   * The channel is used by no other client.
   */
  constructor(private readonly channel: DapChannel) {
    this.stop = channel.listen((message) => {
      this.receive(message);
    });
  }

  /**
   * Sends a request and resolves with the body of its response.
   *
   * # Errors
   * Rejects with `DapError` when the debugger refuses the request, and when the client is disposed before the response
   * arrives.
   */
  request<C extends DapCommand>(command: C, args: DapRequests[C][0]): Promise<DapRequests[C][1]> {
    this.seq += 1;
    const seq = this.seq;
    const message: DebugProtocol.Request = { seq, type: 'request', command, arguments: args };
    return new Promise((resolve, reject) => {
      this.pending.set(seq, {
        command,
        resolve: (response) => {
          const body: unknown = response.body;
          // The trust boundary of the debug adapter protocol: the bridge answers each request with the response of
          // its command, whose body has the type `DapRequests` names for it. Validating every body at runtime would
          // repeat the protocol's types as a second schema.
          // oxlint-disable-next-line typescript/no-unsafe-type-assertion
          resolve(body as DapRequests[C][1]);
        },
        reject,
      });
      this.channel.send(message);
    });
  }

  /** Calls `listener` with every event of the debugger until the returned function is called. */
  onEvent(listener: (event: DebugProtocol.Event) => void): () => void {
    this.listeners.add(listener);
    return () => {
      this.listeners.delete(listener);
    };
  }

  /** Stops listening; requests still waiting reject. */
  dispose(): void {
    this.stop();
    for (const [, pending] of this.pending) {
      pending.reject(new DapError(pending.command, 'the client was disposed'));
    }
    this.pending.clear();
    this.listeners.clear();
  }

  private receive(message: DebugProtocol.ProtocolMessage): void {
    if (isResponse(message)) {
      const pending = this.pending.get(message.request_seq);
      if (pending === undefined) {
        return;
      }
      this.pending.delete(message.request_seq);
      if (message.success) {
        pending.resolve(message);
      } else {
        pending.reject(new DapError(message.command, message.message ?? 'failed'));
      }
    } else if (isEvent(message)) {
      for (const listener of this.listeners) {
        listener(message);
      }
    }
  }
}
