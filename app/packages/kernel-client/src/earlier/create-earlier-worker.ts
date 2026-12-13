// The production worker for `EarlierKernel`: the module `earlier-worker` in a module worker. Bundlers resolve the
// `new URL(..., import.meta.url)` form at build time and emit the worker as its own chunk.
import type { EarlierWorkerPort } from './earlier-kernel';

/**
 * Starts the web worker that runs the kernel of the earlier application.
 *
 * # Preconditions
 * Runs in a browser that supports module workers.
 */
export function createEarlierWorker(): EarlierWorkerPort {
  return new Worker(new URL('./earlier-worker.ts', import.meta.url), { type: 'module' });
}
