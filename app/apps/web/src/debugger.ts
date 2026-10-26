// The debug tools of development builds: the debugger of the native kernel (DAP messages over Vite's WebSocket to the
// debug bridge of the development server, and the kernel's sources it serves) and the kernel's part tests, which the
// development server runs. Production builds have neither, and without `--debug` the bridge answers that no debugger
// runs.
import {
  DAP_EVENT,
  type DapChannel,
  DapClient,
  PartTestsClient,
  SOURCE_PARAMETER,
  SOURCE_PATH,
} from '@purrametric/kernel-client';
import { type App, createDebugger, createPartTests, type Debugger, type PartTests } from '@purrametric/store';
import type { ViteHotContext } from 'vite/types/hot.d.ts';

/** The channel to the bridge over the WebSocket of Vite's hot reloading. */
export function hotChannel(hot: ViteHotContext): DapChannel {
  return {
    send: (message) => hot.send(DAP_EVENT, message),
    listen: (listener) => {
      hot.on(DAP_EVENT, listener);
      return () => hot.off(DAP_EVENT, listener);
    },
  };
}

/**
 * Loads a source of the kernel from the bridge.
 *
 * # Errors
 * Rejects when the bridge does not serve the file.
 */
export async function loadSource(path: string): Promise<string> {
  const response = await fetch(`${SOURCE_PATH}?${new URLSearchParams({ [SOURCE_PARAMETER]: path }).toString()}`);
  if (!response.ok) {
    throw new Error(`the development server does not serve ${path}: ${response.status}`);
  }
  return response.text();
}

/**
 * The debugger of a development build, or none in a production build.
 *
 * # Preconditions
 * Runs in a browser.
 */
export function createDevelopmentDebugger(): Debugger | null {
  const hot = import.meta.hot;
  if (!import.meta.env.DEV || hot === undefined) {
    return null;
  }
  return createDebugger({ client: new DapClient(hotChannel(hot)), loadSource });
}

/**
 * The part tests of a development build, which the development server runs and whose parts open in `app`; none in a
 * production build.
 *
 * # Preconditions
 * Runs in a browser.
 */
export function createDevelopmentPartTests(app: App): PartTests | null {
  if (!import.meta.env.DEV) {
    return null;
  }
  return createPartTests({
    client: new PartTestsClient((url, init) => fetch(url, init)),
    openPart: (content) => app.actions.openPart(content),
    savePart: () => app.actions.savePart(),
  });
}
