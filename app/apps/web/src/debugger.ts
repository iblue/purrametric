// The debug tools of development builds: the debugger of the native kernel (DAP messages over Vite's WebSocket to the
// debug bridge of the development server, and the kernel's sources it serves), the kernel's part tests, which the
// development server runs, and the bug reports it writes. Production builds have none of them, and without `--debug`
// the bridge answers that no debugger runs.
import {
  DAP_EVENT,
  type DapChannel,
  DapClient,
  type DebugProtocol,
  DebugServerClient,
} from '@purrametric/kernel-client';
import {
  type App,
  type BugReporter,
  createBugReporter,
  createDebugger,
  createPartTests,
  type Debugger,
  partName,
  type PartTests,
} from '@purrametric/store';

import { E2E_MODE } from './debug-handle';

/** What the channel uses of Vite's hot reloading (`import.meta.hot`): sending events and listening to them. */
export interface HotEvents {
  send(event: string, message: DebugProtocol.ProtocolMessage): void;
  on(event: string, listener: (message: DebugProtocol.ProtocolMessage) => void): void;
  off(event: string, listener: (message: DebugProtocol.ProtocolMessage) => void): void;
}

/** The channel to the bridge over the WebSocket of Vite's hot reloading. */
export function hotChannel(hot: HotEvents): DapChannel {
  return {
    send: (message) => hot.send(DAP_EVENT, message),
    listen: (listener) => {
      hot.on(DAP_EVENT, listener);
      return () => hot.off(DAP_EVENT, listener);
    },
  };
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
  const server = debugServer();
  return createDebugger({ client: new DapClient(hotChannel(hot)), loadSource: (path) => server.source(path) });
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
    client: debugServer(),
    openPart: (content, test) => app.actions.openPart(content, partName(test)),
    savePart: () => app.actions.saveDocument(),
  });
}

/**
 * The development and test servers accept reports in `bug-reports` of the repository.
 * A production build has no reporting service.
 *
 * # Preconditions
 * Runs in a browser.
 */
export function createDevelopmentBugReporter(app: App): BugReporter | null {
  return import.meta.env.DEV || import.meta.env.MODE === E2E_MODE
    ? createBugReporter({ client: debugServer(), app })
    : null;
}

/** The client of the debug endpoints of the development server. */
function debugServer(): DebugServerClient {
  return new DebugServerClient((url, init) => fetch(url, init));
}
