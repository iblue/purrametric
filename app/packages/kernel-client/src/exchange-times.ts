// When the exchanges with a kernel over HTTP happened on the network, from the browser's own record of its requests
// (Resource Timing). The client's clock tells only when it sent a request and when it had handled the reply; the record
// tells a reply that came late from one the page came late to.

/** The times of one exchange on the network, in milliseconds of `performance.now`. */
export interface ExchangeTimes {
  /** When the page asked for it. */
  readonly startedAt: number;
  /** When the browser sent it, after it had a connection. */
  readonly requestedAt: number;
  /** When the first byte of the reply arrived. */
  readonly answeredAt: number;
  /** When the last byte of the reply arrived. */
  readonly receivedAt: number;
}

/** What the observer reads of an entry of the browser's record; a `PerformanceResourceTiming` has it. */
export type ResourceTimes = Pick<
  PerformanceResourceTiming,
  'name' | 'startTime' | 'requestStart' | 'responseStart' | 'responseEnd'
>;

/**
 * The times of an exchange from the browser's entry of a request.
 *
 * # Preconditions
 * The entry is of the page's own origin, for which the browser records every time.
 */
export function exchangeTimes(entry: ResourceTimes): ExchangeTimes {
  return {
    startedAt: entry.startTime,
    requestedAt: entry.requestStart,
    answeredAt: entry.responseStart,
    receivedAt: entry.responseEnd,
  };
}

/**
 * Reports the times of every exchange with the endpoint `path` of the page's origin that ends from now on, one call per
 * exchange, soon after its reply arrived.
 *
 * # Returns
 * Ends the reports.
 *
 * # Preconditions
 * Runs in a browser with `PerformanceObserver`.
 *
 * # Cost
 * A comparison of names per request the page makes.
 */
export function observeExchanges(path: string, report: (times: ExchangeTimes) => void): () => void {
  const endpoint = new URL(path, window.location.href).href;
  const observer = new PerformanceObserver((list) => {
    for (const entry of list.getEntriesByName(endpoint, 'resource')) {
      if (entry instanceof PerformanceResourceTiming) {
        report(exchangeTimes(entry));
      }
    }
  });
  observer.observe({ type: 'resource' });
  return () => {
    observer.disconnect();
  };
}
