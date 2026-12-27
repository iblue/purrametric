// The kernel as WebAssembly in a web worker. One worker is one session; the transport starts a worker on the first
// exchange and a new one after the old one died (a panic) or was ended by `cancel`.
import { type Deferred, deferred } from './deferred';
import { type CancellableTransport, TransportError, type TransportFailure } from './transport';
import type { FromWorker, ToWorker } from './worker-messages';

/** The part of a `Worker` the transport uses, so that tests can replace it. */
export interface WorkerPort {
  postMessage(message: ToWorker, transfer: Transferable[]): void;
  addEventListener(type: 'message', listener: (event: MessageEvent<FromWorker>) => void): void;
  addEventListener(type: 'error', listener: (event: Event) => void): void;
  terminate(): void;
}

/** Creates the worker that runs the kernel (`new Worker(...)` on the worker's entry module in production). */
export type CreateWorker = () => WorkerPort;

/** A started worker and what waits for it. */
interface Session {
  readonly worker: WorkerPort;
  /** Resolves when the module is instantiated, rejects if it cannot be or the worker ends first. */
  readonly ready: Deferred<void>;
  /** The pending exchange, if any. */
  pending: Deferred<ArrayBuffer> | null;
}

/**
 * Runs the kernel in a web worker.
 *
 * Invariant: `#session` is null or a worker whose instance is alive (or still starting); a worker that died or was
 * cancelled is terminated and dropped at once.
 */
export class WorkerTransport implements CancellableTransport {
  /** Only the end of the worker stops a request, and the session lives in it. */
  readonly stopsInPlace = false;
  readonly #createWorker: CreateWorker;
  readonly #wasmUrl: string;
  #session: Session | null = null;
  #build: string | null = null;

  /**
   * Creates the transport; no worker starts before the first exchange.
   *
   * # Preconditions
   * `wasmUrl` is the URL of the kernel's module, as the worker fetches it.
   */
  constructor(createWorker: CreateWorker, wasmUrl: string) {
    this.#createWorker = createWorker;
    this.#wasmUrl = wasmUrl;
  }

  /** The build version of the running instance, for diagnostics, or none before the first start. */
  get build(): string | null {
    return this.#build;
  }

  /**
   * Sends the request to the worker, starting one if none runs.
   *
   * # Errors
   * Rejects with `unreachable` if the module cannot be loaded, `sessionLost` if the instance dies during the request,
   * `cancelled` after `cancel`.
   */
  async exchange(request: Uint8Array<ArrayBuffer>): Promise<ArrayBuffer> {
    const session = this.#session ?? this.#start();
    await session.ready.promise;
    const pending = deferred<ArrayBuffer>();
    session.pending = pending;
    const bytes = request.buffer.slice(request.byteOffset, request.byteOffset + request.byteLength);
    session.worker.postMessage({ type: 'request', bytes }, [bytes]);
    return pending.promise;
  }

  /** Ends the worker; the pending exchange rejects with `cancelled`. */
  cancel(): void {
    this.#end('cancelled', 'cancelled by the user');
  }

  /** Ends the worker: its instance is the session, and the next exchange starts a new one. */
  renewSession(): void {
    this.#end('sessionLost', 'session renewed');
  }

  /** Ends the worker; the pending exchange rejects with `unreachable`. */
  dispose(): void {
    this.#end('unreachable', 'transport disposed');
  }

  /** Starts a worker and its module. */
  #start(): Session {
    const worker = this.#createWorker();
    const session: Session = { worker, ready: deferred<void>(), pending: null };
    worker.addEventListener('message', (event) => {
      const message = event.data;
      switch (message.type) {
        case 'ready':
          this.#build = message.build;
          session.ready.resolve();
          break;
        case 'reply': {
          const pending = session.pending;
          session.pending = null;
          pending?.resolve(message.bytes);
          break;
        }
        case 'died':
          this.#end('sessionLost', message.detail);
          break;
        case 'failed':
          this.#end('unreachable', message.detail);
          break;
      }
    });
    worker.addEventListener('error', (event) => {
      this.#end('unreachable', event instanceof ErrorEvent ? event.message : 'the worker failed to load');
    });
    worker.postMessage({ type: 'start', wasmUrl: this.#wasmUrl }, []);
    this.#session = session;
    return session;
  }

  /** Terminates the worker and rejects its pending exchange. */
  #end(failure: TransportFailure, detail: string): void {
    const session = this.#session;
    if (!session) {
      return;
    }
    this.#session = null;
    session.worker.terminate();
    const error = new TransportError(failure, detail);
    session.ready.reject(error);
    const pending = session.pending;
    session.pending = null;
    pending?.reject(error);
  }
}
