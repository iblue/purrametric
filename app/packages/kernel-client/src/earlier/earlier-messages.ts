// The messages between the main thread and the web worker that runs the kernel of the earlier application. A worker
// locates one file and is ended: the earlier kernel regenerates the part of the file once, in a session of its own.

/** The message to the worker: load the module at `wasmUrl` and locate the file `content`. */
export interface ToEarlierWorker {
  readonly type: 'locate';
  readonly wasmUrl: string;
  /** The text of a file of the earlier application. */
  readonly content: string;
}

/** The message from the worker, which ends its work. */
export type FromEarlierWorker =
  /** The file with what the earlier kernel added to it, and the commit that kernel was built from. */
  | { readonly type: 'located'; readonly content: string; readonly commit: string }
  /** The earlier kernel does not take the file; `detail` is its reason, a text for developers. */
  | { readonly type: 'refused'; readonly detail: string }
  /** The module could not be loaded, or its instance died; `detail` is for developers. */
  | { readonly type: 'failed'; readonly detail: string };
