// The web app: the composition of transport, store, viewer and UI. Only here is decided where the kernel runs and
// which viewer draws the model.
import '@purrametric/ui/styles.css';

import { keyValueAutosave } from '@purrametric/kernel-client';
import { createApp } from '@purrametric/store';
import { browserEnvironment, PART_FILE_EXTENSION, Shell, SPEC_NAMES } from '@purrametric/ui';
import { StrictMode } from 'react';
import { createRoot } from 'react-dom/client';

import { exposeInDevelopment } from './debug-handle';
import { createDevelopmentBugReporter, createDevelopmentDebugger, createDevelopmentPartTests } from './debugger';
import { createTransport, defaultKind } from './transport';
import { createWebViewer } from './viewer';

/** The browser's local storage, or none where it is disabled (accessing it throws then). */
function localStorageOrNone(): Storage | null {
  try {
    return window.localStorage;
  } catch {
    return null;
  }
}

/** The browser's storage of this tab, which outlives a reload of the page, or none where it is disabled. */
function sessionStorageOrNone(): Storage | null {
  try {
    return window.sessionStorage;
  } catch {
    return null;
  }
}

const root = document.getElementById('app');
if (!root) {
  throw new Error('index.html has no element #app');
}
const storage = localStorageOrNone();
const app = createApp({
  transport: createTransport(window.location.search, defaultKind(import.meta.env.VITE_KERNEL)),
  storage: storage && keyValueAutosave(storage),
  now: () => performance.now(),
  specNames: SPEC_NAMES,
});
exposeInDevelopment(app);
createRoot(root).render(
  <StrictMode>
    <Shell
      app={app}
      createViewer={createWebViewer}
      environment={browserEnvironment(PART_FILE_EXTENSION)}
      preferences={storage}
      languages={navigator.languages}
      debugger={createDevelopmentDebugger()}
      partTests={createDevelopmentPartTests(app)}
      bugReporter={createDevelopmentBugReporter(app)}
      memory={sessionStorageOrNone()}
    />
  </StrictMode>,
);
