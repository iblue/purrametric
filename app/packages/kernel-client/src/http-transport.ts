// The channel to the native kernel behind its debug server: every exchange is a POST with the JSON of the request as
// body and the session's id and the number of the exchange in headers; the response body is the envelope. A stop is a
// POST to a second endpoint with the same headers. A release lets the host discard a closed page's history.
import type { SessionChannel } from './session-transport';
import { TransportError } from './transport';

/** The path of the kernel's endpoint, relative to the page's origin. */
export const KERNEL_ENDPOINT = '/api/kernel';

/** The path that stops the exchanges of a session up to a number, relative to the page's origin. */
export const STOP_ENDPOINT = '/api/kernel/stop';

/** The path that releases the memory of a retired page, relative to the page's origin. */
export const RELEASE_ENDPOINT = '/api/kernel/release';

/** The header that names the session. */
export const SESSION_HEADER = 'X-Session';

/** The header with the number of an exchange: of a request, or the last exchange a stop stops. */
export const EXCHANGE_HEADER = 'X-Exchange';

/** The subset of `fetch` the channel uses, so that tests can replace it. */
export type Fetch = (url: string, init: RequestInit) => Promise<Response>;

/**
 * The channel over HTTP to the debug server on the page's origin.
 *
 * # Preconditions
 * None.
 */
export function httpChannel(fetch: Fetch): SessionChannel {
  return {
    async send(session, exchange, request, signal) {
      let response: Response;
      try {
        response = await fetch(KERNEL_ENDPOINT, {
          method: 'POST',
          headers: {
            'Content-Type': 'application/json',
            [SESSION_HEADER]: session,
            [EXCHANGE_HEADER]: String(exchange),
          },
          body: request,
          signal,
        });
      } catch (error) {
        throw new TransportError('unreachable', String(error));
      }
      if (!response.ok) {
        throw new TransportError('unreachable', `HTTP ${response.status}`);
      }
      return await response.arrayBuffer();
    },
    async release(session, exchange) {
      await fetch(RELEASE_ENDPOINT, {
        method: 'POST',
        headers: { [SESSION_HEADER]: session, [EXCHANGE_HEADER]: String(exchange) },
        keepalive: true,
      });
    },
    async stop(session, exchange, signal) {
      await fetch(STOP_ENDPOINT, {
        method: 'POST',
        headers: { [SESSION_HEADER]: session, [EXCHANGE_HEADER]: String(exchange) },
        signal,
      });
    },
  };
}
