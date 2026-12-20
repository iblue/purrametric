// Which kernel the web app talks to: the kernel as WebAssembly in a web worker (production), or the native kernel
// behind the debug server, which runs under a debugger and logs to the terminal. `?kernel=http` and `?kernel=worker`
// choose; without the parameter the development server decides: `npm run dev:native` sets `VITE_KERNEL=http`, so that
// its pages talk to the kernel it started.
import {
  createKernelWorker,
  httpChannel,
  randomSessionId,
  SessionTransport,
  type Transport,
  WorkerTransport,
} from '@purrametric/kernel-client';

/** The query parameter that chooses the kernel. */
export const KERNEL_PARAMETER = 'kernel';

/** Its value for the native kernel over HTTP. */
export const HTTP_KERNEL = 'http';

/** Its value for the kernel as WebAssembly in a web worker. */
export const WORKER_KERNEL = 'worker';

/**
 * Where the web app serves the kernel's WebAssembly module: the module `npm run build:kernel` puts beside the sources,
 * an asset of this module, so that only a build whose page talks to the kernel as WebAssembly carries it.
 */
export const WASM_URL = new URL('../kernel/pm_wasm.wasm', import.meta.url).href;

/** The kind of transport a page address asks for. */
export type TransportKind = 'http' | 'worker';

/**
 * The transport a page's query string asks for, or `fallback` if it names none.
 *
 * # Preconditions
 * None.
 */
export function transportKind(search: string, fallback: TransportKind): TransportKind {
  const asked = new URLSearchParams(search).get(KERNEL_PARAMETER);
  if (asked === HTTP_KERNEL) {
    return 'http';
  }
  return asked === WORKER_KERNEL ? 'worker' : fallback;
}

/**
 * The transport of a page without the query parameter, from the build's `VITE_KERNEL`: the native kernel where the
 * development server was started with it, else the kernel as WebAssembly.
 *
 * # Preconditions
 * None.
 */
export function defaultKind(configured: string | undefined): TransportKind {
  return configured === HTTP_KERNEL ? 'http' : 'worker';
}

/**
 * Creates the transport for a page's query string, `fallback` where it names none.
 *
 * # Preconditions
 * Runs in a browser: the worker transport needs module workers, the HTTP transport `fetch` and `crypto.getRandomValues`.
 */
export function createTransport(search: string, fallback: TransportKind): Transport {
  if (transportKind(search, fallback) === 'http') {
    return new SessionTransport(
      httpChannel((url, init) => fetch(url, init)),
      randomSessionId,
    );
  }
  return new WorkerTransport(createKernelWorker, WASM_URL);
}
