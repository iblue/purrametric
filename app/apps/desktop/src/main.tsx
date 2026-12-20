// The desktop app's page: the composition of transport, store, viewer and UI inside the desktop shell's webview. The
// kernel runs natively in the shell's process and is reached through the webview's IPC; files are saved and pages
// opened through the shell. Only here is decided where the kernel of the desktop app runs.
import '@purrametric/ui/styles.css';

import {
  createEarlierWorker,
  EARLIER_WASM_PATH,
  EarlierKernel,
  ipcChannel,
  keyValueAutosave,
  randomSessionId,
  safeStorage,
  SessionTransport,
} from '@purrametric/kernel-client';
import { createApp } from '@purrametric/store';
import { browserFonts, desktopEnvironment, indexedDbLibrary, Shell, SPEC_NAMES, SPEC_NUMBERS } from '@purrametric/ui';
import { availableViewer } from '@purrametric/viewer';
import { invoke } from '@tauri-apps/api/core';
import { StrictMode } from 'react';
import { createRoot } from 'react-dom/client';

const root = document.getElementById('app');
if (!root) {
  throw new Error('index.html has no element #app');
}
// The webview's local storage and its storage of this window, both kept by the shell in the app's data directory.
// The user's parts are stored in its IndexedDB, and so are the fonts they loaded.
const storage = safeStorage(() => window.localStorage);
const windowStorage = safeStorage(() => window.sessionStorage);
const app = createApp({
  transport: new SessionTransport(ipcChannel(invoke), randomSessionId),
  storage: keyValueAutosave(storage),
  library: indexedDbLibrary(
    () => window.indexedDB,
    () => Date.now(),
  ),
  fonts: browserFonts(
    (path) => fetch(path),
    () => window.indexedDB,
  ),
  now: () => performance.now(),
  specNames: SPEC_NAMES,
  specNumbers: SPEC_NUMBERS,
  // The kernel of the earlier application locates its files in the page, as in the browser: a WebAssembly module in
  // a worker of the webview, beside the native kernel of the app.
  earlier: new EarlierKernel(createEarlierWorker, EARLIER_WASM_PATH),
});
createRoot(root).render(
  <StrictMode>
    <Shell
      app={app}
      createViewer={availableViewer}
      environment={desktopEnvironment(invoke)}
      preferences={storage}
      languages={navigator.languages}
      debugger={null}
      partTests={null}
      bugReporter={null}
      memory={windowStorage}
      build={PM_BUILD}
    />
  </StrictMode>,
);
