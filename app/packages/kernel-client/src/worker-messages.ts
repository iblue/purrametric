// The messages between the main thread and the web worker that runs the kernel's WebAssembly module. The worker
// handles one request at a time, so messages carry no numbers.

/** A message to the worker. */
export type ToWorker =
  /** Load and instantiate the module; answered by `ready` or `failed`. */
  | { readonly type: 'start'; readonly wasmUrl: string }
  /** Process the JSON of a request; answered by `reply` or `died`. The bytes are transferred. */
  | { readonly type: 'request'; readonly bytes: ArrayBuffer };

/** A message from the worker. */
export type FromWorker =
  /** The module is instantiated: a new session. */
  | { readonly type: 'ready'; readonly build: string }
  /** The envelope of the reply. The bytes are transferred. */
  | { readonly type: 'reply'; readonly bytes: ArrayBuffer }
  /** The instance died during the request; the worker is useless afterwards. */
  | { readonly type: 'died'; readonly detail: string }
  /** The module could not be loaded or instantiated. */
  | { readonly type: 'failed'; readonly detail: string };
