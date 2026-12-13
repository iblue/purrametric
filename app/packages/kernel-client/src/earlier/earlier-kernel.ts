// The kernel of the earlier application as the page uses it: it locates a file of that application, in a web worker of
// its own that runs the earlier kernel's WebAssembly module. The module is loaded only when a file is located, and the
// worker ends with the file. It does not depend on how this application's kernel runs.
import { type Deferred, deferred } from '../deferred';
import type { FromEarlierWorker, ToEarlierWorker } from './earlier-messages';

/**
 * Where every app serves the WebAssembly module of the earlier kernel: `earlier/kernel.wasm` of the public directory
 * the apps share, at the root of the page's address.
 */
export const EARLIER_WASM_PATH = '/earlier/kernel.wasm';

/** The part of a `Worker` the earlier kernel uses, so that tests can replace it. */
export interface EarlierWorkerPort {
  postMessage(message: ToEarlierWorker, transfer: Transferable[]): void;
  addEventListener(type: 'message', listener: (event: MessageEvent<FromEarlierWorker>) => void): void;
  addEventListener(type: 'error', listener: (event: Event) => void): void;
  terminate(): void;
}

/** Creates the worker that runs the earlier kernel (`new Worker(...)` on the worker's entry module in production). */
export type CreateEarlierWorker = () => EarlierWorkerPort;

/** How locating a file ended. */
export type Located =
  /** The file with what the earlier kernel added: the text this application's kernel translates. */
  | { readonly kind: 'located'; readonly content: string }
  /** The earlier kernel does not take the file; `detail` is its reason, a text for developers. */
  | { readonly kind: 'refused'; readonly detail: string }
  /** The earlier kernel could not be loaded or died; `detail` is for developers. */
  | { readonly kind: 'failed'; readonly detail: string }
  /** `cancel` ended it. */
  | { readonly kind: 'cancelled' };

/** What locates the files of the earlier application. */
export interface EarlierFiles {
  /** Locates the file `content`; never rejects. */
  locate(content: string): Promise<Located>;
  /** Ends the locating that runs, which resolves `cancelled`; nothing where none runs. */
  cancel(): void;
}

/** A running worker and what waits for it. */
interface Running {
  readonly worker: EarlierWorkerPort;
  readonly outcome: Deferred<Located>;
}

/**
 * Runs the earlier kernel in a web worker, one worker per file.
 *
 * Invariant: `#running` holds the workers that have not ended; a worker that reported, failed or was cancelled is
 * terminated and dropped at once.
 */
export class EarlierKernel implements EarlierFiles {
  readonly #createWorker: CreateEarlierWorker;
  readonly #wasmUrl: string;
  readonly #running = new Set<Running>();

  /**
   * Creates the kernel; nothing is loaded before the first file.
   *
   * # Preconditions
   * `wasmUrl` is the URL of the earlier kernel's module, as the worker fetches it.
   */
  constructor(createWorker: CreateEarlierWorker, wasmUrl: string) {
    this.#createWorker = createWorker;
    this.#wasmUrl = wasmUrl;
  }

  /**
   * Locates the file `content` in a worker of its own.
   *
   * # Cost
   * The module is fetched and compiled for every file (the browser caches its bytes), and the earlier kernel
   * regenerates the part once.
   */
  locate(content: string): Promise<Located> {
    const running: Running = { worker: this.#createWorker(), outcome: deferred<Located>() };
    this.#running.add(running);
    running.worker.addEventListener('message', (event) => {
      const message = event.data;
      this.#end(
        running,
        message.type === 'located' ? { kind: 'located', content: message.content } : toOutcome(message),
      );
    });
    running.worker.addEventListener('error', (event) => {
      const detail = event instanceof ErrorEvent ? event.message : 'the worker of the earlier kernel failed to load';
      this.#end(running, { kind: 'failed', detail });
    });
    running.worker.postMessage({ type: 'locate', wasmUrl: this.#wasmUrl, content }, []);
    return running.outcome.promise;
  }

  /** Ends every worker that runs; their files resolve `cancelled`. */
  cancel(): void {
    // Ending a worker drops it from the set, which a set allows while it is iterated.
    for (const running of this.#running) {
      this.#end(running, { kind: 'cancelled' });
    }
  }

  /** Terminates the worker of `running` and resolves its file with `outcome`; nothing if it ended before. */
  #end(running: Running, outcome: Located): void {
    if (this.#running.delete(running)) {
      running.worker.terminate();
      running.outcome.resolve(outcome);
    }
  }
}

/** The outcome of a worker that did not locate its file. */
function toOutcome(message: Exclude<FromEarlierWorker, { type: 'located' }>): Located {
  return { kind: message.type, detail: message.detail };
}
