// The interface between the kernel client and the place the kernel runs. A transport carries the bytes of one request
// to the kernel and the envelope of its reply back; it knows nothing of queues, names or the part.

/** Why an exchange failed without a reply of the kernel. */
export type TransportFailure =
  /** The kernel's instance died during the exchange (a panic); the next exchange starts a new session. */
  | 'sessionLost'
  /** The exchange was stopped by `cancel`; the next exchange starts a new session. */
  | 'cancelled'
  /** The kernel could not be reached or started (network error, HTTP error status, missing module). */
  | 'unreachable';

/**
 * Thrown (as the rejection of `exchange`) when an exchange fails without a reply.
 *
 * Invariant: `detail` is meant for the request log of developers and is never shown to the user.
 */
export class TransportError extends Error {
  override readonly name = 'TransportError';

  /**
   * Creates the error.
   *
   * # Preconditions
   * None.
   */
  constructor(
    readonly failure: TransportFailure,
    readonly detail: string,
  ) {
    super(`${failure}: ${detail}`);
  }
}

/** Carries requests to one kernel. */
export interface Transport {
  /**
   * Sends the JSON of one `Request` and resolves with the envelope of its reply.
   *
   * # Preconditions
   * No other exchange of this transport is pending: the kernel client sends one request at a time.
   *
   * # Errors
   * Rejects with a `TransportError` when no reply arrives.
   */
  exchange(request: Uint8Array<ArrayBuffer>): Promise<ArrayBuffer>;

  /**
   * Ends the current session: the next exchange starts a new one. The client calls it when the kernel reports that it
   * no longer knows the session.
   *
   * # Preconditions
   * No exchange is pending.
   */
  renewSession(): void;

  /** Releases the transport's resources. Pending exchanges reject with `unreachable`. */
  dispose(): void;
}

/** A transport that can stop the kernel in the middle of a request. */
export interface CancellableTransport extends Transport {
  /** Whether `cancel` leaves the session alive: the kernel stops the request in place. Otherwise it ends the session. */
  readonly stopsInPlace: boolean;

  /**
   * Stops the pending exchange, in one of two ways (`stopsInPlace`), by the place the kernel runs:
   *
   * - The kernel's session ends with it (the worker is ended): the exchange rejects with `cancelled`, and the next
   *   exchange starts a new session.
   * - The kernel stops the request in place (the native kernel): the exchange resolves with the kernel's reply, the
   *   error `stopped`, and the session lives on, unchanged by the request; or with its normal reply if the request
   *   ended before the stop reached the kernel.
   *
   * Does nothing without a pending exchange.
   *
   * # Preconditions
   * None.
   */
  cancel(): void;
}

/** Whether a transport can stop the kernel in the middle of a request. */
export function isCancellable(transport: Transport): transport is CancellableTransport {
  return 'cancel' in transport && typeof transport.cancel === 'function';
}
