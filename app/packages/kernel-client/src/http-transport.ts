// The native kernel behind an HTTP server, for debugging: every request is a POST with the JSON of the request as body
// and the session's id in a header; the response body is the envelope. The server keeps one session per id.
//
// An HTTP request cannot stop the kernel once it runs, so this transport is not cancellable.
import { type Transport, TransportError } from './transport';

/** The path of the kernel's endpoint, relative to the page's origin. */
export const KERNEL_ENDPOINT = '/api/kernel';

/** The header that names the session. */
export const SESSION_HEADER = 'X-Session';

/** The subset of `fetch` the transport uses, so that tests can replace it. */
export type Fetch = (url: string, init: RequestInit) => Promise<Response>;

/** Creates the id of a new session, e.g. `crypto.randomUUID`. */
export type NewSessionId = () => string;

/**
 * Sends requests to the native kernel over HTTP.
 *
 * Invariant: `#session` names the current session; the server keeps the part under it. It changes only in
 * `renewSession`.
 */
export class HttpTransport implements Transport {
  readonly #fetch: Fetch;
  readonly #newSession: NewSessionId;
  #session: string;
  readonly #abort = new AbortController();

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
    let response: Response;
    try {
      response = await this.#fetch(KERNEL_ENDPOINT, {
        method: 'POST',
        headers: { 'Content-Type': 'application/json', [SESSION_HEADER]: this.#session },
        body: request,
        signal: this.#abort.signal,
      });
    } catch (error) {
      throw new TransportError('unreachable', String(error));
    }
    if (!response.ok) {
      throw new TransportError('unreachable', `HTTP ${response.status}`);
    }
    return response.arrayBuffer();
  }

  /** Aborts pending requests; they reject with `unreachable`. */
  dispose(): void {
    this.#abort.abort();
  }
}
