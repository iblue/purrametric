// The production worker for `WorkerTransport`: the module `kernel-worker` in a module worker. Bundlers resolve the
// `new URL(..., import.meta.url)` form at build time and emit the worker as its own chunk.
import type { WorkerPort } from './worker-transport';

/**
 * Starts the web worker that runs the kernel.
 *
 * # Preconditions
 * Runs in a browser that supports module workers.
 */
export function createKernelWorker(): WorkerPort {
  return new Worker(new URL('./kernel-worker.ts', import.meta.url), { type: 'module' });
}
