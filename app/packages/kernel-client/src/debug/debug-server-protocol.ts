// The contract between the debug endpoints of the development server and the pages: where the server runs, approves
// and creates the kernel's part tests, where it serves their parts and the documentation of the kernel, and where it
// writes bug reports. A module without imports, so that the development server, which Node loads with its configuration, can import it as it is.

/** The path under which the development server serves the built documentation of the kernel, as static pages. */
export const DOCS_PATH = '/debug/docs';

/** The path under which the development server runs the part tests and answers with their report as JSON. */
export const PART_TESTS_PATH = '/debug/part-tests';

/** The path under which the development server serves the part of a test; [`PART_TEST_PARAMETER`] names the test. */
export const PART_FILE_PATH = '/debug/part-file';

/** The query parameter of a part request: the name of the test, e.g. `extrude/blind/box`. */
export const PART_TEST_PARAMETER = 'test';

/**
 * The path to which a page posts an [`ApproveRequest`]: the development server approves the tests named, runs every
 * test again and answers with the report.
 */
export const PART_APPROVE_PATH = '/debug/part-approve';

/**
 * The path to which a page posts a [`SaveRequest`]: the development server creates the test with the expectations the
 * runner proposes from its result, runs every test again and answers with the report; a name that is taken or not
 * valid is refused with the reason as the body.
 */
export const PART_SAVE_PATH = '/debug/part-save';

/** The tests to approve. */
export interface ApproveRequest {
  /** Their names, e.g. `extrude/blind/box`. */
  readonly tests: readonly string[];
}

/** A part to keep as a new test. */
export interface SaveRequest {
  /** The name of the new test: a directory and a name, e.g. `extrude/blind/slot`. */
  readonly test: string;
  /** What the test is about. */
  readonly description: string;
  /** The part, as the kernel saved it. */
  readonly content: string;
}

/**
 * The path to which a page posts a [`BugReportRequest`]: the development server writes it into a new directory below
 * `bug-reports` of the repository and answers with the path of that directory relative to the repository.
 */
export const BUG_REPORT_PATH = '/debug/bug-report';

/** What a bug report holds. */
export interface BugReportRequest {
  /** What the user tried and what went wrong, in the user's words. */
  readonly note: string;
  /** The applied part, as the kernel saved it. */
  readonly part: string;
  /** The part with what the user tried in it, as the kernel saved it, or none if the user tried nothing. */
  readonly attempted: string | null;
  /**
   * The autosaved part that did not open when the session last opened it, so that the session began with an empty
   * part; none if it opened.
   */
  readonly unopened: string | null;
  /** The numbers of the reproduction files of the bugs of the kernel the report names, for the server to add. */
  readonly kernelBugs: readonly number[];
  /** The faces, edges and vertices the user marked, with the user's note on each and what the kernel knows of it. */
  readonly objects: readonly ReportedObject[];
  /** What the application knew when the report was made (mode, draft, notices, requests), as JSON for developers. */
  readonly context: unknown;
}

/** An object a user marked in a bug report. */
export interface ReportedObject {
  /** Its kind as the user picked it: `face`, `edge` or `vertex`. */
  readonly kind: string;
  /** The number of its name in the session. */
  readonly id: number;
  /** The text of its name, as the logs of the kernel write it. */
  readonly name: string;
  /** What the user says about it. */
  readonly note: string;
  /** What the kernel knows about it, as the inspector of the debug tools shows it; empty if it is not in the model. */
  readonly fields: readonly { readonly label: string; readonly value: string }[];
}
