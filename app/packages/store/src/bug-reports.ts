// Bug reports: at any time the user can report what went wrong. The report holds the applied part, the part with what
// the user tried (the open sketch, or the draft of the open page), the autosaved part if it did not open, the user's
// note, the faces, edges and vertices the user marked with a note on each, and what the application knew (mode,
// notices, the request log, the feature tree); the development server writes it into a directory of the repository,
// from which a developer reproduces the bug, fixes it and makes a regression test of it. While the form is open, a
// click in the 3D view marks an object or takes the mark away again.
import { DebugServerError } from '@purrametric/kernel-client';
import type { BugReportRequest } from '@purrametric/kernel-client';
import type { ErrorView, NameId, Revived } from '@purrametric/protocol';
import { createStore, type StoreApi } from 'zustand/vanilla';

import type { App, AppState, BugCapture } from './app-store';
import { shownAnswer } from './selectors';

/** The code of a bug of the kernel, which ends with the number of its reproduction file among its numbers. */
const BUG_CODE_PREFIX = 'Internal.';

/** The kinds of object a report can mark. */
export type MarkedKind = 'face' | 'edge' | 'vertex';

/** An object the user marked in a report, with the user's note on it. */
export interface MarkedObject {
  readonly name: NameId;
  readonly kind: MarkedKind;
  readonly note: string;
}

/** Where the writing of a report stands. */
export type BugReportStatus = 'idle' | 'writing' | 'written';

/**
 * Why the last report could not be written: the development server refused it (its answer, for developers, shown as
 * it is), or the kernel could not capture the part.
 */
export type BugReportError = { readonly kind: 'server'; readonly detail: string } | { readonly kind: 'uncaptured' };

/**
 * The state of the bug reports.
 *
 * Invariant: `directory` is set exactly when `status` is `written`. Established by the flows of `createBugReporter`.
 */
export interface BugReporterState {
  /** Whether the form of a report is shown. */
  readonly open: boolean;
  readonly status: BugReportStatus;
  /** Where the last report went, relative to the repository, once written. */
  readonly directory: string | null;
  /** Why the last report failed, or none. */
  readonly error: BugReportError | null;
  /** The objects the user marked, in the order of marking; each once. */
  readonly objects: readonly MarkedObject[];
}

/** The flows of the bug reports. */
export interface BugReporterActions {
  /** Shows the form of a new report. */
  open(): void;
  /** Hides the form. */
  close(): void;
  /** Marks an object, or takes the mark away if it is marked. */
  toggleObject(name: NameId, kind: MarkedKind): void;
  /** Sets the user's note on a marked object. */
  annotate(name: NameId, note: string): void;
  /** Captures the part and writes the report with the user's `note` and the marked objects. */
  report(note: string): Promise<void>;
}

/** The bug reports. */
export interface BugReporter {
  readonly store: StoreApi<BugReporterState>;
  readonly actions: BugReporterActions;
}

/** What the bug reports need from their environment. */
export interface BugReporterDependencies {
  /** The development server (its `DebugServerClient`). */
  readonly client: { report(report: BugReportRequest): Promise<string> };
  /** The application whose part and state are reported. */
  readonly app: App;
}

const INITIAL_STATE: BugReporterState = { open: false, status: 'idle', directory: null, error: null, objects: [] };

/**
 * The numbers of the reproduction files of the bugs of the kernel among `errors`, ascending and each once: the last
 * number of every error whose code is that of a bug.
 *
 * # Preconditions
 * The numbers of an error whose code is that of a bug end with the number of its reproduction file, as the kernel
 * reports it.
 *
 * # Cost
 * O(e log e) for `e` errors.
 */
export function kernelBugsIn(errors: readonly Revived<ErrorView>[]): number[] {
  const numbers = errors
    .filter((e) => e.code.startsWith(BUG_CODE_PREFIX))
    .map((e) => e.numbers.at(-1))
    .filter((n): n is number => n !== undefined);
  return [...new Set(numbers)].toSorted((a, b) => a - b);
}

/** Every error of a feature the state knows of: in the feature tree, in the preview of a draft, among the notices. */
function errorsOf(state: AppState): Revived<ErrorView>[] {
  const errors: Revived<ErrorView>[] = [];
  for (const feature of state.part?.features ?? []) {
    if (feature.status.type === 'failed') {
      errors.push(feature.status.error);
    }
  }
  if (state.mode.kind === 'editFeature') {
    const shown = shownAnswer(state.mode.draft.preview);
    if (shown?.status === 'shown' && shown.feature?.status.type === 'failed') {
      errors.push(shown.feature.status.error);
    }
  }
  for (const notice of state.notices) {
    if (notice.message.kind === 'featureFailed') {
      errors.push(notice.message.error);
    }
  }
  return errors;
}

/**
 * What the application and the kernel know, for developers: the mode with its draft, the feature tree, notices and
 * requests; why the draft could not be applied, if it could not, and the text of every name it refers to.
 */
function contextOf(state: AppState, captured: BugCapture): unknown {
  return {
    mode: state.mode,
    refused: captured.refused,
    names: captured.names,
    features: state.part?.features ?? null,
    notices: state.notices,
    requests: state.requestLog,
  };
}

/**
 * The bug reports of `dependencies.app`, written by the development server.
 *
 * # Preconditions
 * None.
 *
 * # Errors
 * `report` leaves an uncaptured part or a refusal of the development server in `error`. Any other exception is a bug
 * and rejects it; the status is idle again then.
 */
export function createBugReporter(dependencies: BugReporterDependencies): BugReporter {
  const { client, app } = dependencies;
  const store = createStore<BugReporterState>()(() => INITIAL_STATE);
  return {
    store,
    actions: {
      open() {
        store.setState({ ...INITIAL_STATE, open: true });
      },
      close() {
        store.setState({ open: false });
      },
      toggleObject(name, kind) {
        const { objects } = store.getState();
        store.setState({
          objects: objects.some((o) => o.name === name)
            ? objects.filter((o) => o.name !== name)
            : [...objects, { name, kind, note: '' }],
        });
      },
      annotate(name, note) {
        store.setState({
          objects: store.getState().objects.map((o) => (o.name === name ? { name: o.name, kind: o.kind, note } : o)),
        });
      },
      async report(note) {
        if (store.getState().status === 'writing') {
          return;
        }
        store.setState({ status: 'writing', directory: null, error: null });
        // The writing ends in every case, also when a bug goes on, so that later reports are not refused.
        let ended: Partial<BugReporterState> = { status: 'idle' };
        try {
          const state = app.store.getState();
          const marked = store.getState().objects;
          const captured = await app.actions.captureBug(marked.map((o) => o.name));
          if (captured === null) {
            ended = { status: 'idle', error: { kind: 'uncaptured' } };
            return;
          }
          const directory = await client.report({
            note,
            part: captured.part,
            attempted: captured.attempted,
            unopened: state.unopened,
            kernelBugs: kernelBugsIn(errorsOf(state)),
            objects: marked.map((o) => {
              const known = captured.objects.find((c) => c.name.id === o.name);
              return {
                kind: o.kind,
                id: o.name,
                name: known?.name.text ?? '',
                note: o.note,
                fields: known?.fields ?? [],
              };
            }),
            context: contextOf(state, captured),
          });
          ended = { status: 'written', directory };
        } catch (error) {
          if (!(error instanceof DebugServerError)) {
            throw error;
          }
          ended = { status: 'idle', error: { kind: 'server', detail: error.detail } };
        } finally {
          store.setState(ended);
        }
      },
    },
  };
}
