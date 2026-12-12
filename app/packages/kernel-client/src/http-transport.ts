// The native kernel behind an HTTP server, for debugging: every request is a POST with the JSON of the request as body,
// the session's id and the number of the exchange in headers; the response body is the envelope. The server keeps
// one session per id.
//
// Cancelling posts a stop for the pending exchange to a second endpoint. The kernel stops the request at its next
// check and answers it with the error `stopped`; the session lives on, unchanged by it.
import { type CancellableTransport, TransportError } from './transport';

/** The path of the kernel's endpoint, relative to the page's origin. */
export const KERNEL_ENDPOINT = '/api/kernel';

/** The path that stops the exchanges of a session up to a number, relative to the page's origin. */
export const STOP_ENDPOINT = '/api/kernel/stop';

/** The header that names the session. */
export const SESSION_HEADER = 'X-Session';

/** The header with the number of an exchange: of a request, or the last exchange a stop stops. */
export const EXCHANGE_HEADER = 'X-Exchange';

/** The subset of `fetch` the transport uses, so that tests can replace it. */
export type Fetch = (url: string, init: RequestInit) => Promise<Response>;

/** Creates the id of a new session, e.g. `crypto.randomUUID`. */
export type NewSessionId = () => string;

/**
 * Sends requests to the native kernel over HTTP.
 *
 * Invariants: `#session` names the current session; the server keeps the part under it. It changes only in
 * `renewSession`. `#exchanges` is the number of the last exchange sent; the numbers grow by one per exchange, over
 * every session of the transport, so that a stop never names a later exchange. `#pending` is the number of the
 * exchange that waits for its reply, if one does.
 */
export class HttpTransport implements CancellableTransport {
  readonly #fetch: Fetch;
  readonly #newSession: NewSessionId;
  #session: string;
  readonly #abort = new AbortController();
  #exchanges = 0;
  #pending: number | null = null;

  /**
   * Creates the transport with a new session.
   *
   * # Preconditions
   * `newSession` returns ids no other transport uses (UUIDs).
   */
  constructor(fetch: Fetch, newSession: NewSessionId) {
    this.#fetch = fetch;
    this.#newSession = newSession;
    this.#session = newSession();
  }

  /** Takes a new session id; the server starts the session with the next request. */
  renewSession(): void {
    this.#session = this.#newSession();
  }

  /**
   * Posts the request and resolves with the response body.
   *
   * # Errors
   * Rejects with `unreachable` on a network error, an HTTP status other than success, or after `dispose`.
   */
  async exchange(request: Uint8Array<ArrayBuffer>): Promise<ArrayBuffer> {
    const exchange = ++this.#exchanges;
    this.#pending = exchange;
    try {
      let response: Response;
      try {
        response = await this.#fetch(KERNEL_ENDPOINT, {
          method: 'POST',
          headers: {
            'Content-Type': 'application/json',
            [SESSION_HEADER]: this.#session,
            [EXCHANGE_HEADER]: String(exchange),
          },
          body: request,
          signal: this.#abort.signal,
        });
      } catch (error) {
        throw new TransportError('unreachable', String(error));
      }
      if (!response.ok) {
        throw new TransportError('unreachable', `HTTP ${response.status}`);
      }
      return await response.arrayBuffer();
    } finally {
      this.#pending = null;
    }
  }

  /**
   * Asks the kernel to stop the pending exchange. The exchange resolves with the kernel's reply: the error `stopped`,
   * or its normal reply if the request ended before the stop arrived. A stop that does not reach the kernel (a
   * network error) changes nothing: the exchange ends by itself. Does nothing without a pending exchange.
   */
  cancel(): void {
    const exchange = this.#pending;
    if (exchange === null) {
      return;
    }
    this.#fetch(STOP_ENDPOINT, {
      method: 'POST',
      headers: { [SESSION_HEADER]: this.#session, [EXCHANGE_HEADER]: String(exchange) },
      signal: this.#abort.signal,
    }).catch(() => {
      // A stop that did not arrive stops nothing; the exchange it was meant for still ends with a reply.
    });
  }

  /** Aborts pending requests; they reject with `unreachable`. */
  dispose(): void {
    this.#abort.abort();
  }
}
