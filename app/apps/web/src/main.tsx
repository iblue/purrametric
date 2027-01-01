// The web app: the composition of transport, store, viewer and UI. Only here is decided where the kernel runs and
// which viewer draws the model.
import '@purrametric/ui/styles.css';

import {
  createEarlierWorker,
  EARLIER_WASM_PATH,
  EarlierKernel,
  KERNEL_ENDPOINT,
  keyValueAutosave,
  observeExchanges,
  safeStorage,
} from '@purrametric/kernel-client';
import { createApp } from '@purrametric/store';
import { browserEnvironment, browserFonts, indexedDbLibrary, Shell, SPEC_NAMES, SPEC_NUMBERS } from '@purrametric/ui';
import { StrictMode } from 'react';
import { createRoot } from 'react-dom/client';

import { exposeApp } from './debug-handle';
import { createDevelopmentBugReporter, createDevelopmentDebugger, createDevelopmentPartTests } from './debugger';
import { createTransport, defaultKind } from './transport';
import { createWebViewer } from './viewer';

const root = document.getElementById('app');
if (!root) {
  throw new Error('index.html has no element #app');
}
// The browser's local storage, and its storage of this tab, which outlives a reload of the page. The user's parts are
// stored in its IndexedDB, and so are the fonts they loaded.
const storage = safeStorage(() => window.localStorage);
const tabStorage = safeStorage(() => window.sessionStorage);
const transport = createTransport(window.location.search, defaultKind(import.meta.env.VITE_KERNEL));
// A page in the back-forward cache can resume its session. Every other departure retires the page.
window.addEventListener('pagehide', (event) => {
  if (!event.persisted) transport.dispose();
});
const app = createApp({
  transport,
  // Only a kernel over HTTP has exchanges with this path; of the kernel in the worker nothing is reported.
  observeExchanges: (report) => observeExchanges(KERNEL_ENDPOINT, report),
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
  // The kernel of the earlier application locates its files in the page, whichever kernel the page talks to.
  earlier: new EarlierKernel(createEarlierWorker, EARLIER_WASM_PATH),
});
exposeApp(app);
createRoot(root).render(
  <StrictMode>
    <Shell
      app={app}
      createViewer={createWebViewer}
      environment={browserEnvironment()}
      preferences={storage}
      languages={navigator.languages}
      debugger={createDevelopmentDebugger()}
      partTests={createDevelopmentPartTests(app)}
      bugReporter={createDevelopmentBugReporter(app)}
      memory={tabStorage}
      build={PM_BUILD}
    />
  </StrictMode>,
);
