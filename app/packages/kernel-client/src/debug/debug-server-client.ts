// The client of the debug endpoints of the development server: runs and approves the part tests, keeps a part as a new
// test, loads the part of a test, writes bug reports and loads the kernel's sources for the debugger. The development server runs the kernel's test runner
// natively, whatever transport the page uses for its kernel.
import type { PartTestReport } from '@purrametric/protocol';

import type { Fetch } from '../http-transport';
import { SOURCE_PARAMETER, SOURCE_PATH } from './bridge-protocol';
import {
  type ApproveRequest,
  BUG_REPORT_PATH,
  type BugReportRequest,
  PART_APPROVE_PATH,
  PART_FILE_PATH,
  PART_SAVE_PATH,
  PART_TEST_PARAMETER,
  PART_TESTS_PATH,
  type SaveRequest,
} from './debug-server-protocol';

/** The development server could not do what was asked; the detail is for developers. */
export class DebugServerError extends Error {
  readonly detail: string;

  /**
   * Creates the error with the server's answer, or why it gave none.
   *
   * # Preconditions
   * None.
   */
  constructor(detail: string) {
    super(detail);
    this.name = 'DebugServerError';
    this.detail = detail;
  }
}

/** A POST of `body` as JSON. */
function post(body: ApproveRequest | SaveRequest | BugReportRequest): RequestInit {
  return { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body) };
}

/** The report in a text of the development server. */
function report(text: string): PartTestReport {
  // The trust boundary of the report: the runner serializes it from the same Rust types the TypeScript types are
  // generated from, as the kernel its replies (see `decodeEnvelope`).
  // oxlint-disable-next-line typescript/no-unsafe-type-assertion
  return JSON.parse(text) as PartTestReport;
}

/**
 * Runs the part tests, approves them, keeps parts as tests, loads their parts, writes bug reports and loads sources
 * over HTTP.
 */
export class DebugServerClient {
  readonly #fetch: Fetch;

  /**
   * Creates the client; it sends nothing before the first request.
   *
   * # Preconditions
   * `fetch` reaches the development server, e.g. the browser's `fetch` on the page's origin.
   */
  constructor(fetch: Fetch) {
    this.#fetch = fetch;
  }

  /**
   * Runs every part test and resolves with the report.
   *
   * # Errors
   * Rejects with a `DebugServerError` when the server is unreachable or answers with another status than success (it
   * could not run the tests; the body says why).
   */
  async run(): Promise<PartTestReport> {
    return report(await this.#text(PART_TESTS_PATH, { method: 'GET' }));
  }

  /**
   * Approves the tests named (writes their snapshots if they changed) and resolves with the report of a new run.
   *
   * # Errors
   * As `run`.
   */
  async approve(tests: readonly string[]): Promise<PartTestReport> {
    const request: ApproveRequest = { tests };
    return report(await this.#text(PART_APPROVE_PATH, post(request)));
  }

  /**
   * Keeps a part as the new test `test` and resolves with the report of a new run.
   *
   * # Errors
   * As `run`; a name that is taken or not valid, or a part the runner refuses, is a `DebugServerError` with the reason.
   */
  async save(test: string, description: string, content: string): Promise<PartTestReport> {
    const request: SaveRequest = { test, description, content };
    return report(await this.#text(PART_SAVE_PATH, post(request)));
  }

  /**
   * Loads the part of a test, as the kernel saved it.
   *
   * # Errors
   * Rejects with a `DebugServerError` when the server is unreachable or has no such test.
   */
  async part(test: string): Promise<string> {
    const query = new URLSearchParams({ [PART_TEST_PARAMETER]: test }).toString();
    return this.#text(`${PART_FILE_PATH}?${query}`, { method: 'GET' });
  }

  /**
   * Writes a bug report and resolves with the directory the server wrote it to, relative to the repository.
   *
   * # Errors
   * As `run`.
   */
  async report(request: BugReportRequest): Promise<string> {
    return this.#text(BUG_REPORT_PATH, post(request));
  }

  /**
   * Loads a source file of the kernel by the path the debugger names it with.
   *
   * # Errors
   * Rejects with a `DebugServerError` when the server is unreachable or does not serve the file.
   */
  async source(path: string): Promise<string> {
    const query = new URLSearchParams({ [SOURCE_PARAMETER]: path }).toString();
    return this.#text(`${SOURCE_PATH}?${query}`, { method: 'GET' });
  }

  /** The body of the answer to a request of `url`. */
  async #text(url: string, init: RequestInit): Promise<string> {
    let response: Response;
    try {
      response = await this.#fetch(url, init);
    } catch (error) {
      throw new DebugServerError(String(error));
    }
    const body = await response.text();
    if (!response.ok) {
      throw new DebugServerError(`HTTP ${response.status}: ${body}`);
    }
    return body;
  }
}
