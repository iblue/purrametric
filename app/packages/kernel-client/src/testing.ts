// Test doubles for the kernel's side of the protocol and for the debug bridge, for the tests of this package and of
// the packages above it.
// Only test files import this module (the lint rules forbid it elsewhere): the application never runs without a real
// kernel.
import { encodeEnvelope, type NameNode, type ReplyBody, type Request, type RequestError } from '@purrametric/protocol';

import type { DebugProtocol } from '@vscode/debugprotocol';

import { isRecord, isRequest } from './debug/bridge-protocol';
import type { DapChannel } from './debug/dap-client';
import { deferred, type Deferred } from './deferred';
import { type CancellableTransport, TransportError, type TransportFailure } from './transport';

/** What the scripted kernel answers to a request. */
export type ScriptedAnswer =
  | {
      readonly kind: 'ok';
      readonly body: ReplyBody;
      readonly names?: readonly NameNode[];
      readonly buffers?: Uint8Array;
    }
  | { readonly kind: 'failed'; readonly error: RequestError; readonly names?: readonly NameNode[] }
  /** No reply: the exchange rejects. */
  | { readonly kind: 'transport'; readonly failure: TransportFailure }
  /** The reply waits until the test calls `release`. */
  | { readonly kind: 'hold'; readonly answer: ScriptedAnswer };

/** Answers requests; called once per exchange with the decoded request. */
export type Script = (request: Request) => ScriptedAnswer;

/**
 * A cancellable transport whose kernel is a script. It records every request and can hold replies, so that tests
 * control the order of events.
 *
 * Invariant: at most one exchange is held, as the client sends one request at a time.
 */
export class ScriptedTransport implements CancellableTransport {
  /** Every request received, in order. */
  readonly requests: Request[] = [];
  #script: Script;
  #held: { readonly request: Request; readonly answer: ScriptedAnswer; readonly done: Deferred<ArrayBuffer> } | null =
    null;

  /**
   * Creates the transport with its script.
   *
   * # Preconditions
   * None.
   */
  constructor(script: Script) {
    this.#script = script;
  }

  /** Replaces the script for the following requests. */
  setScript(script: Script): void {
    this.#script = script;
  }

  /** Whether a reply is held. */
  get holding(): boolean {
    return this.#held !== null;
  }

  /** The requests of one kind, in order. */
  requestsOf<T extends Request['body']['type']>(type: T): Extract<Request['body'], { type: T }>[] {
    return this.requests
      .map((request) => request.body)
      .filter((body): body is Extract<Request['body'], { type: T }> => body.type === type);
  }

  /** Decodes the request and answers it by the script. */
  exchange(bytes: Uint8Array<ArrayBuffer>): Promise<ArrayBuffer> {
    const parsed: unknown = JSON.parse(new TextDecoder().decode(bytes));
    // The client encodes exactly a Request; the test double trusts it as the kernel would after deserializing.
    // oxlint-disable-next-line typescript/no-unsafe-type-assertion
    const request = parsed as Request;
    this.requests.push(request);
    return this.#answer(request, this.#script(request));
  }

  /**
   * Sends the held reply.
   *
   * # Preconditions
   * A reply is held.
   */
  release(): void {
    const held = this.#held;
    if (!held) {
      throw new Error('no reply is held');
    }
    this.#held = null;
    this.#answer(held.request, held.answer).then(held.done.resolve, held.done.reject);
  }

  /**
   * Whether `cancel` stops the held request in place, as the native kernel does: the exchange then resolves with the
   * error `stopped` and the session lives on. Otherwise the exchange rejects as cancelled, as when the worker is ended.
   */
  stopsInPlace = false;

  /**
   * Whether a stop reaches the kernel while the reply is held. One that does not leaves the reply held until `release`,
   * as where the kernel is done and the reply is slow to arrive.
   */
  stopArrives = true;

  /** Ends the held exchange as `stopsInPlace` and `stopArrives` say. */
  cancel(): void {
    if (!this.stopArrives) {
      return;
    }
    const held = this.#held;
    this.#held = null;
    if (!held) {
      return;
    }
    if (this.stopsInPlace) {
      this.#answer(held.request, { kind: 'failed', error: { type: 'stopped' } }).then(
        held.done.resolve,
        held.done.reject,
      );
      return;
    }
    held.done.reject(new TransportError('cancelled', 'cancelled in a test'));
  }

  /** How often the client renewed the session. */
  renewals = 0;

  /** Counts the renewal; the script decides what the new session answers. */
  renewSession(): void {
    this.renewals++;
  }

  /** Nothing to release. */
  dispose(): void {}

  #answer(request: Request, answer: ScriptedAnswer): Promise<ArrayBuffer> {
    if (answer.kind === 'hold') {
      const done = deferred<ArrayBuffer>();
      this.#held = { request, answer: answer.answer, done };
      return done.promise;
    }
    if (answer.kind === 'transport') {
      return Promise.reject(new TransportError(answer.failure, 'scripted failure'));
    }
    const result = answer.kind === 'ok' ? { type: 'ok', body: answer.body } : { type: 'failed', error: answer.error };
    const buffers = answer.kind === 'ok' ? answer.buffers : undefined;
    return Promise.resolve(encodeEnvelope({ id: request.id, names: answer.names ?? [], result }, buffers));
  }
}

/**
 * Answers a request with the body of its response, or with a [`Refusal`] for some arguments; a string in place of the
 * handler is the message of a refusal of every request of the command.
 */
export type DebugHandler = (args: Readonly<Record<string, unknown>>) => unknown;

/** What a handler returns to refuse a request, e.g. an expression the debugger does not know. */
export class Refusal {
  constructor(readonly message: string) {}
}

/** The debug bridge with gdb behind it, answering requests by command and recording them. */
export class ScriptedDebugBridge implements DapChannel {
  readonly requests: DebugProtocol.Request[] = [];
  private listener: ((message: DebugProtocol.ProtocolMessage) => void) | null = null;

  constructor(private readonly handlers: Record<string, DebugHandler | string>) {}

  send(message: DebugProtocol.ProtocolMessage): void {
    if (!isRequest(message)) {
      return;
    }
    const request = message;
    this.requests.push(request);
    const handler = this.handlers[request.command];
    const args: unknown = request.arguments;
    const body: unknown = typeof handler === 'function' ? handler(isRecord(args) ? args : {}) : undefined;
    let refusal: string | null = null;
    if (typeof handler !== 'function') {
      refusal = handler ?? `no handler for ${request.command}`;
    } else if (body instanceof Refusal) {
      refusal = body.message;
    }
    const response: DebugProtocol.Response =
      refusal === null
        ? { seq: 0, type: 'response', request_seq: request.seq, command: request.command, success: true, body }
        : {
            seq: 0,
            type: 'response',
            request_seq: request.seq,
            command: request.command,
            success: false,
            message: refusal,
          };
    queueMicrotask(() => this.listener?.(response));
  }

  listen(listener: (message: DebugProtocol.ProtocolMessage) => void): () => void {
    this.listener = listener;
    return () => {
      this.listener = null;
    };
  }

  /** Sends an event of gdb to the page. */
  emit(event: string, body: unknown): void {
    const message: DebugProtocol.Event = { seq: 0, type: 'event', event, body };
    this.listener?.(message);
  }

  /** The commands of the requests so far, in order. */
  commands(): string[] {
    return this.requests.map((r) => r.command);
  }
}

/** Bytes as base64, as a debugger answers a read of memory. */
export function base64(bytes: ArrayBuffer): string {
  return btoa(String.fromCharCode(...new Uint8Array(bytes)));
}

/**
 * Lets everything queued without the test run: the answers of a scripted kernel and of the bridge arrive in
 * microtasks, and the queue of microtasks, also those queued meanwhile, runs empty before the next task.
 */
export async function settle(): Promise<void> {
  await new Promise((resolve) => setTimeout(resolve, 0));
}
