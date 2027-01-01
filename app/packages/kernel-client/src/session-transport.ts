// The native kernel, which hosts one session per id in its own process: behind the debug server over HTTP, or inside
// the desktop app over the IPC of its webview. Every exchange carries the session's id and its number; the host keeps
// the part under the id. The channel is what differs between the two; the session, the numbering and the stop are
// the same.
//
// Cancelling sends a stop for the pending exchange. The kernel stops the request at its next check and answers it with
// the error `stopped`; the session lives on, unchanged by it.
import { type CancellableTransport, TransportError } from './transport';

/** Creates the id of a new session, e.g. `randomSessionId`. */
export type NewSessionId = () => string;

/**
 * The random bytes of a session id: 128 bits, as many as a UUID carries, so that two transports never draw the same id.
 */
const SESSION_ID_BYTES = 16;

/** The radix of the hexadecimal digits a session id is written in. */
const HEX_RADIX = 16;

/** The digits of one byte in hexadecimal. */
const HEX_DIGITS_PER_BYTE = 2;

/**
 * Draws a new session id: `SESSION_ID_BYTES` random bytes from `crypto.getRandomValues`, as lowercase hexadecimal.
 * Unlike `crypto.randomUUID`, which a browser offers only to secure contexts, it also works on a page served over plain
 * HTTP from another machine.
 *
 * # Preconditions
 * Runs where the Web Crypto API is available (browsers, webviews, Node).
 */
export function randomSessionId(): string {
  const bytes = crypto.getRandomValues(new Uint8Array(SESSION_ID_BYTES));
  return Array.from(bytes, (byte) => byte.toString(HEX_RADIX).padStart(HEX_DIGITS_PER_BYTE, '0')).join('');
}

/** Carries exchanges and stops to a native kernel that hosts sessions by id. */
export interface SessionChannel {
  /**
   * Sends the request of exchange `exchange` of session `session` and resolves with the envelope of its reply.
   *
   * # Preconditions
   * None.
   *
   * # Errors
   * Rejects with a `TransportError` of `unreachable` where the kernel cannot be reached or does not answer, and once
   * `signal` aborts.
   */
  send(session: string, exchange: number, request: Uint8Array<ArrayBuffer>, signal: AbortSignal): Promise<ArrayBuffer>;
  /**
   * Asks the kernel to stop the exchanges of session `session` up to `exchange`.
   *
   * # Preconditions
   * None.
   *
   * # Errors
   * Rejects where the stop does not reach the kernel; it then stops nothing.
   */
  stop(session: string, exchange: number, signal: AbortSignal): Promise<void>;
  /**
   * Releases the retired session on a host that outlives the page.
   *
   * # Preconditions
   * No further exchange will use this session. `exchange` is the last exchange number issued.
   *
   * # Errors
   * Rejects if the host is unreachable. The retiring page cannot retry the request.
   */
  release?(session: string, exchange: number): Promise<void>;
}

/**
 * Sends requests to a native kernel through a channel.
 *
 * Invariants: `#session` names the current session; the kernel keeps the part under it. It changes only in
 * `renewSession`. `#exchanges` is the number of the last exchange sent; the numbers grow by one per exchange, over
 * every session of the transport, so that a stop never names a later exchange. `#pending` is the number of the
 * exchange that waits for its reply, if one does.
 */
export class SessionTransport implements CancellableTransport {
  /** The native kernel stops a request and keeps the session. */
  readonly stopsInPlace = true;
  readonly #channel: SessionChannel;
  readonly #newSession: NewSessionId;
  #session: string;
  readonly #abort = new AbortController();
  #exchanges = 0;
  #pending: number | null = null;

  /**
   * Creates the transport with a new session.
   *
   * # Preconditions
   * `newSession` returns ids no other transport uses (e.g. `randomSessionId`).
   */
  constructor(channel: SessionChannel, newSession: NewSessionId) {
    this.#channel = channel;
    this.#newSession = newSession;
    this.#session = newSession();
  }

  /** Takes a new session id; the kernel starts the session with the next request. */
  renewSession(): void {
    this.#release();
    this.#session = this.#newSession();
  }

  /**
   * Sends the request and resolves with the envelope of its reply.
   *
   * # Errors
   * Rejects with `unreachable` where the channel does, and after `dispose`.
   */
  async exchange(request: Uint8Array<ArrayBuffer>): Promise<ArrayBuffer> {
    const exchange = ++this.#exchanges;
    this.#pending = exchange;
    try {
      return await this.#channel.send(this.#session, exchange, request, this.#abort.signal);
    } finally {
      this.#pending = null;
    }
  }

  /**
   * Asks the kernel to stop the pending exchange. The exchange resolves with the kernel's reply: the error `stopped`,
   * or its normal reply if the request ended before the stop arrived. A stop that does not reach the kernel changes
   * nothing: the exchange ends by itself. Does nothing without a pending exchange.
   */
  cancel(): void {
    const exchange = this.#pending;
    if (exchange === null) {
      return;
    }
    this.#channel.stop(this.#session, exchange, this.#abort.signal).catch(() => {
      // A stop that did not arrive stops nothing; the exchange it was meant for still ends with a reply.
    });
  }

  /** Aborts pending exchanges and releases the host's session once. */
  dispose(): void {
    if (!this.#abort.signal.aborted) {
      this.#abort.abort();
      this.#release();
    }
  }

  #release(): void {
    this.#channel.release?.(this.#session, this.#exchanges).catch(() => {
      // The retired session may already have disappeared with its host.
    });
  }
}

/** The error of an exchange whose transport was disposed while it waited. */
function aborted(): TransportError {
  return new TransportError('unreachable', 'the transport was disposed');
}

/**
 * `promise`, or a rejection with `unreachable` as soon as `signal` aborts, for a channel whose calls cannot be
 * aborted themselves: what they resolve with afterwards is dropped.
 *
 * # Preconditions
 * None.
 */
export function abortable<T>(promise: Promise<T>, signal: AbortSignal): Promise<T> {
  if (signal.aborted) {
    return Promise.reject(aborted());
  }
  return new Promise((resolve, reject) => {
    const onAbort = () => reject(aborted());
    signal.addEventListener('abort', onAbort, { once: true });
    promise.then(
      (value) => {
        signal.removeEventListener('abort', onAbort);
        resolve(value);
      },
      (error: unknown) => {
        signal.removeEventListener('abort', onAbort);
        reject(error instanceof Error ? error : new Error(String(error)));
      },
    );
  });
}
