// The part tests of the kernel in the debug tools: the report of the last run, the test chosen, the draft of a new
// test, and the flows that run and approve the tests, keep the open part as a new test and open the part of a test in
// the session. Every request to the development server goes through an action here; the debug tools only read the
// state.
import { DebugServerError as ServerError } from '@purrametric/kernel-client';
import type { PartTestReport } from '@purrametric/protocol';
import { createStore, type StoreApi } from 'zustand/vanilla';

/**
 * Why the last request failed: the development server refused it (its answer, for developers, shown as it is), or the
 * kernel could not write the open part to keep it as a test.
 */
export type PartTestsError = { readonly kind: 'server'; readonly detail: string } | { readonly kind: 'unsaved' };

/** Whether a request to the development server goes on: a run, an approval or the keeping of a new test. */
export type PartTestsStatus = 'idle' | 'running';

/**
 * The state of the part tests.
 *
 * Invariant: `selected`, if set, names a test of `report`. Established by the flows of `createPartTests`.
 */
export interface PartTestsState {
  readonly status: PartTestsStatus;
  /** The report of the last run that ended, or none before the first. */
  readonly report: PartTestReport | null;
  /** Why the last request failed, or none. */
  readonly error: PartTestsError | null;
  /** The test whose details are shown, or none. */
  readonly selected: string | null;
  /** The test whose part was opened last, or none. */
  readonly opened: string | null;
  /** Whether the form that keeps the open part as a new test is shown. */
  readonly draft: boolean;
}

/** The flows of the part tests. A request that fails leaves the reason in `error`. */
export interface PartTestsActions {
  /** Runs every test; the report replaces the one before, the chosen test stays chosen if it is still there. */
  run(): Promise<void>;
  /** Approves the tests named (their snapshots are written if they changed); the report is that of a new run. */
  approve(tests: readonly string[]): Promise<void>;
  /** Chooses the test whose details are shown, or none. */
  select(test: string | null): void;
  /** Opens the part of a test in the session, in place of the part open now. */
  open(test: string): Promise<void>;
  /** Shows the form that keeps the open part as a new test. */
  startDraft(): void;
  /** Hides the form. */
  cancelDraft(): void;
  /**
   * Keeps the open part as the new test `test`, with the expectations the runner proposes from its result; the form
   * closes and the new test is chosen. A name that is taken or not valid leaves the form open with the reason.
   */
  save(test: string, description: string): Promise<void>;
}

/** The part tests. */
export interface PartTests {
  readonly store: StoreApi<PartTestsState>;
  readonly actions: PartTestsActions;
}

/** What the part tests need from their environment. */
export interface PartTestsDependencies {
  /** The development server (its `DebugServerClient`). */
  readonly client: {
    run(): Promise<PartTestReport>;
    approve(tests: readonly string[]): Promise<PartTestReport>;
    save(test: string, description: string, content: string): Promise<PartTestReport>;
    part(test: string): Promise<string>;
  };
  /** Opens the part file of the test `test` in the session (the application's `openPart`, e.g. named after the test). */
  readonly openPart: (content: string, test: string) => Promise<void>;
  /** The open part as a file, or none if the kernel could not write it (the application's `savePart`). */
  readonly savePart: () => Promise<string | null>;
}

const INITIAL_STATE: PartTestsState = {
  status: 'idle',
  report: null,
  error: null,
  selected: null,
  opened: null,
  draft: false,
};

/** The detail of a refusal of the development server; any other error is a bug and goes on. */
function refusal(error: unknown): PartTestsError {
  if (!(error instanceof ServerError)) {
    throw error;
  }
  return { kind: 'server', detail: error.detail };
}

/**
 * The part tests on the development server of `dependencies`.
 *
 * # Preconditions
 * None.
 *
 * # Errors
 * Every action leaves a refusal of the development server in `error`. Any other exception is a bug and rejects the
 * action; the status is idle again then.
 */
export function createPartTests(dependencies: PartTestsDependencies): PartTests {
  const { client, openPart, savePart } = dependencies;
  const store = createStore<PartTestsState>()(() => INITIAL_STATE);

  /**
   * Runs a request that ends with a report, unless one goes on; the report replaces the one before and `choose` (the
   * test chosen before, unless given) stays chosen if it is in the report. Resolves whether the report came.
   */
  const reported = async (request: () => Promise<PartTestReport>, choose?: string): Promise<boolean> => {
    if (store.getState().status === 'running') {
      return false;
    }
    store.setState({ status: 'running', error: null });
    // The request ends idle in every case, also when a bug goes on, so that later requests are not refused.
    let ended: Partial<PartTestsState> = {};
    try {
      const report = await request();
      const wanted = choose ?? store.getState().selected;
      const kept = report.tests.some((t) => t.test === wanted) ? wanted : null;
      ended = { report, selected: kept };
      return true;
    } catch (error) {
      ended = { error: refusal(error) };
      return false;
    } finally {
      store.setState({ ...ended, status: 'idle' });
    }
  };

  return {
    store,
    actions: {
      async run() {
        await reported(() => client.run());
      },
      async approve(tests) {
        if (tests.length > 0) {
          await reported(() => client.approve(tests));
        }
      },
      select(test) {
        const known = test !== null && store.getState().report?.tests.some((t) => t.test === test) === true;
        store.setState({ selected: known ? test : null });
      },
      async open(test) {
        try {
          await openPart(await client.part(test), test);
          store.setState({ opened: test, error: null });
        } catch (error) {
          store.setState({ error: refusal(error) });
        }
      },
      startDraft() {
        store.setState({ draft: true, error: null });
      },
      cancelDraft() {
        store.setState({ draft: false });
      },
      async save(test, description) {
        const content = await savePart();
        if (content === null) {
          store.setState({ error: { kind: 'unsaved' } });
          return;
        }
        if (await reported(() => client.save(test, description, content), test)) {
          store.setState({ draft: false, opened: test });
        }
      },
    },
  };
}
