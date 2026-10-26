// A promise together with the functions that settle it, for results that arrive through events.

/** A promise and its settling functions. Settling twice has no effect, as for every promise. */
export interface Deferred<T> {
  readonly promise: Promise<T>;
  readonly resolve: (value: T) => void;
  readonly reject: (reason: Error) => void;
}

/**
 * Creates a pending promise with its settling functions.
 *
 * # Preconditions
 * None.
 */
export function deferred<T>(): Deferred<T> {
  const settle: { resolve?: (value: T) => void; reject?: (reason: Error) => void } = {};
  const promise = new Promise<T>((resolve, reject) => {
    settle.resolve = resolve;
    settle.reject = reject;
  });
  const { resolve, reject } = settle;
  // The executor of a promise runs synchronously inside its constructor, so both are set here.
  if (!resolve || !reject) {
    throw new Error('promise executor did not run');
  }
  return { promise, resolve, reject };
}
