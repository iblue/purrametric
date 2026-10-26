// The contract between the part tests of the development server and the pages: where the server runs the kernel's part
// tests and where it serves their parts. A module without imports, so that the development server, which Node loads
// with its configuration, can import it as it is.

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
