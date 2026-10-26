// Which kernel the web app talks to: the kernel as WebAssembly in a web worker (production), or with `?kernel=http`
// the native kernel behind the debug server, which runs under a debugger and logs to the terminal.
import { createKernelWorker, HttpTransport, type Transport, WorkerTransport } from '@purrametric/kernel-client';

/** The query parameter that chooses the kernel. */
export const KERNEL_PARAMETER = 'kernel';

/** Its value for the native kernel over HTTP. */
export const HTTP_KERNEL = 'http';

/** Where the web app serves the kernel's WebAssembly module. */
export const WASM_URL = '/kernel/pm_wasm.wasm';

/** The kind of transport a page address asks for. */
export type TransportKind = 'http' | 'worker';

/**
 * The transport a page's query string asks for.
 *
 * # Preconditions
 * None.
 */
export function transportKind(search: string): TransportKind {
  return new URLSearchParams(search).get(KERNEL_PARAMETER) === HTTP_KERNEL ? 'http' : 'worker';
}

/**
 * Creates the transport for a page's query string.
 *
 * # Preconditions
 * Runs in a browser: the worker transport needs module workers, the HTTP transport `fetch` and `crypto`.
 */
export function createTransport(search: string): Transport {
  if (transportKind(search) === 'http') {
    return new HttpTransport(
      (url, init) => fetch(url, init),
      () => crypto.randomUUID(),
    );
  }
  return new WorkerTransport(createKernelWorker, WASM_URL);
}
