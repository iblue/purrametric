// The client of the part tests of the development server: runs and approves them, keeps a part as a new test and loads
// the part of a test. The development
// server runs the kernel's test runner natively, whatever transport the page uses for its kernel.
import type { PartTestReport } from '@purrametric/protocol';

import type { Fetch } from '../http-transport';
import {
  type ApproveRequest,
  PART_APPROVE_PATH,
  PART_FILE_PATH,
  PART_SAVE_PATH,
  PART_TEST_PARAMETER,
  PART_TESTS_PATH,
  type SaveRequest,
} from './part-tests-protocol';

/** The development server could not run the tests or serve a part; the detail is for developers. */
export class PartTestsError extends Error {
  readonly detail: string;

  constructor(detail: string) {
    super(detail);
    this.name = 'PartTestsError';
    this.detail = detail;
  }
}

/** A POST of `body` as JSON. */
function post(body: ApproveRequest | SaveRequest): RequestInit {
  return { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body) };
}

/** The report in a text of the development server. */
function report(text: string): PartTestReport {
  // The trust boundary of the report: the runner serializes it from the same Rust types the TypeScript types are
  // generated from, as the kernel its replies (see `decodeEnvelope`).
  // oxlint-disable-next-line typescript/no-unsafe-type-assertion
  return JSON.parse(text) as PartTestReport;
}

/** Runs the part tests, approves them, keeps parts as tests and loads their parts over HTTP. */
export class PartTestsClient {
  readonly #fetch: Fetch;

  constructor(fetch: Fetch) {
    this.#fetch = fetch;
  }

  /**
   * Runs every part test and resolves with the report.
   *
   * # Errors
   * Rejects with a `PartTestsError` when the server is unreachable or answers with another status than success (it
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
   * As `run`; a name that is taken or not valid, or a part the runner refuses, is a `PartTestsError` with the reason.
   */
  async save(test: string, description: string, content: string): Promise<PartTestReport> {
    const request: SaveRequest = { test, description, content };
    return report(await this.#text(PART_SAVE_PATH, post(request)));
  }

  /**
   * Loads the part of a test, as the kernel saved it.
   *
   * # Errors
   * Rejects with a `PartTestsError` when the server is unreachable or has no such test.
   */
  async part(test: string): Promise<string> {
    const query = new URLSearchParams({ [PART_TEST_PARAMETER]: test }).toString();
    return this.#text(`${PART_FILE_PATH}?${query}`, { method: 'GET' });
  }

  /** The body of the answer to a request of `url`. */
  async #text(url: string, init: RequestInit): Promise<string> {
    let response: Response;
    try {
      response = await this.#fetch(url, init);
    } catch (error) {
      throw new PartTestsError(String(error));
    }
    const body = await response.text();
    if (!response.ok) {
      throw new PartTestsError(`HTTP ${response.status}: ${body}`);
    }
    return body;
  }
}
