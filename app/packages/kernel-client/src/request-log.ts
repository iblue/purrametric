// The log of requests, like a browser's network panel: every request with its times, sizes and how it ended, for the
// debug panel. Entries are immutable values; the log replaces an entry when it changes, so that a view can compare
// them by identity.
import type { RequestBody } from '@purrametric/protocol';

/** Number of entries the log keeps; older ones are dropped. A session of editing rarely needs more to find a bug. */
export const LOG_LIMIT = 200;

/** How a logged request ended, or where it is; `withheld` was never sent (see `RequestOutcome`). */
export type RequestStatus =
  'queued' | 'running' | 'ok' | 'failed' | 'superseded' | 'cancelled' | 'lost' | 'withheld' | 'unavailable';

/** Why the client sent a request on its own. */
export type RequestPurpose = 'user' | 'handshake' | 'autosave' | 'restore' | 'fonts';

/** One request in the log. Times are milliseconds of the client's clock. */
export interface RequestLogEntry {
  /** The number of the request in the session. */
  readonly id: number;
  /** The kind of request. */
  readonly type: RequestBody['type'];
  /** The replace tag, if the request had one. */
  readonly tag: string | null;
  readonly purpose: RequestPurpose;
  readonly status: RequestStatus;
  readonly queuedAt: number;
  readonly sentAt: number | null;
  readonly doneAt: number | null;
  /** Size of the request's JSON in bytes, once sent. */
  readonly requestBytes: number | null;
  /** Size of the reply's envelope in bytes, once received. */
  readonly replyBytes: number | null;
  /** What went wrong, for developers: a transport's detail, or the kernel's error as JSON, with its detail. */
  readonly detail: string | null;
}

/**
 * The newest `LOG_LIMIT` requests.
 *
 * Invariant: `#entries` is ordered by `id` and holds at most `LOG_LIMIT` entries.
 */
export class RequestLog {
  #entries: readonly RequestLogEntry[] = [];

  /** The entries, oldest first. */
  get entries(): readonly RequestLogEntry[] {
    return this.#entries;
  }

  /**
   * Appends an entry, dropping the oldest beyond the limit.
   *
   * # Preconditions
   * `entry.id` is larger than the id of every entry in the log.
   *
   * # Cost
   * O(LOG_LIMIT) for the copy of the list.
   */
  add(entry: RequestLogEntry): void {
    const entries = [...this.#entries, entry];
    this.#entries = entries.length > LOG_LIMIT ? entries.slice(entries.length - LOG_LIMIT) : entries;
  }

  /**
   * Replaces the entry with the id by a changed copy. An entry already dropped stays dropped.
   *
   * # Cost
   * O(LOG_LIMIT).
   */
  update(id: number, change: Partial<Omit<RequestLogEntry, 'id'>>): void {
    this.#entries = this.#entries.map((entry) => (entry.id === id ? { ...entry, ...change } : entry));
  }
}
