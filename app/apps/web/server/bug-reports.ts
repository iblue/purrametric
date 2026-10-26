// The bug reports of the development server: a page posts what the user tried with the part, and the server writes it
// into a new directory below `bug-reports` of the repository, for a developer to reproduce the bug, fix it and make a
// regression test of it (`pm-testing new bugs/<name> < bug-reports/<report>/attempted.part.json`).
//
// A report directory holds:
// - `report.json`: when, the user's note, the faces, edges and vertices the user marked with a note on each and what
//   the kernel knows of them, and what the application knew (mode, draft, notices, requests);
// - `part.part.json`: the applied part;
// - `attempted.part.json`: the part with what the user tried in it, if anything;
// - `unopened.part.json`: the autosaved part that did not open when the session began, which began empty instead;
// - `kernel-bug-<n>.json`: the reproduction file of every bug of the kernel the report names, copied from the directory
//   the native kernel's debug server writes them to (the kernel as WebAssembly writes none).
//
// The directory is ignored by git: a report is working material until it became a regression test.
import { copyFile, mkdir, writeFile } from 'node:fs/promises';
import type { IncomingMessage } from 'node:http';
import { tmpdir } from 'node:os';
import { join, relative } from 'node:path';

import { BUG_REPORT_PATH, type BugReportRequest, type ReportedObject } from '@purrametric/kernel-client/debug-server';
import type { Plugin, ViteDevServer } from 'vite';

/**
 * The directory the native kernel's debug server writes its reproduction files to unless told otherwise: its default,
 * `purrametric-bugs` in the temporary directory of the system.
 */
const KERNEL_BUG_DIRECTORY = join(tmpdir(), 'purrametric-bugs');

/** The indentation of `report.json`, in spaces: so that a developer can read it. */
const REPORT_INDENT = 2;

/** HTTP status of a body that is no bug report. */
const STATUS_REFUSED = 400;

/** HTTP status of a report that could not be written. */
const STATUS_FAILED = 500;

/** Two digits of a part of a date. */
function twoDigits(value: number): string {
  return String(value).padStart(2, '0');
}

/** The name of the directory of a report made at `date`, in local time: `2026-10-26-143005`. */
export function reportName(date: Date): string {
  const day = [date.getFullYear(), twoDigits(date.getMonth() + 1), twoDigits(date.getDate())].join('-');
  return `${day}-${twoDigits(date.getHours())}${twoDigits(date.getMinutes())}${twoDigits(date.getSeconds())}`;
}

/** Whether a value is an object with string keys. */
function isObject(value: unknown): value is Record<string, unknown> {
  return typeof value === 'object' && value !== null && !Array.isArray(value);
}

/** Whether a value is an object a report marked. */
function isReportedObject(value: unknown): value is ReportedObject {
  if (!isObject(value) || !Array.isArray(value['fields'])) {
    return false;
  }
  const fields: unknown[] = value['fields'];
  return (
    typeof value['kind'] === 'string' &&
    typeof value['id'] === 'number' &&
    typeof value['name'] === 'string' &&
    typeof value['note'] === 'string' &&
    fields.every((f) => isObject(f) && typeof f['label'] === 'string' && typeof f['value'] === 'string')
  );
}

/** The report a page posted, or none if the body is no `BugReportRequest`. */
export function bugReportRequest(body: unknown): BugReportRequest | null {
  if (!isObject(body)) {
    return null;
  }
  const { note, part, attempted, unopened, kernelBugs, objects, context } = body;
  if (
    typeof note !== 'string' ||
    typeof part !== 'string' ||
    (attempted !== null && typeof attempted !== 'string') ||
    (unopened !== null && typeof unopened !== 'string') ||
    !Array.isArray(kernelBugs) ||
    !Array.isArray(objects)
  ) {
    return null;
  }
  const bugs: unknown[] = kernelBugs;
  const numbers = bugs.filter((n): n is number => Number.isInteger(n) && typeof n === 'number' && n > 0);
  const marked: unknown[] = objects;
  const reported = marked.filter(isReportedObject);
  return numbers.length === bugs.length && reported.length === marked.length
    ? { note, part, attempted, unopened, kernelBugs: numbers, objects: reported, context }
    : null;
}

/**
 * Writes a report into a new directory below `reports`, named by `date` (with a number appended if that name is
 * taken), and resolves with the directory.
 *
 * # Errors
 * Rejects when a directory or file cannot be written. A reproduction file that is not there is left out.
 */
export async function writeReport(reports: string, report: BugReportRequest, date: Date): Promise<string> {
  await mkdir(reports, { recursive: true });
  const name = reportName(date);
  let directory = join(reports, name);
  for (let n = 2; ; n++) {
    try {
      // The names are tried one after the other: the first that is free is taken.
      // oxlint-disable-next-line no-await-in-loop
      await mkdir(directory);
      break;
    } catch (error) {
      if (!(error instanceof Error && 'code' in error && error.code === 'EEXIST')) {
        throw error;
      }
      directory = join(reports, `${name}-${n}`);
    }
  }
  // A file that is not there is left out: the kernel as WebAssembly writes no reproduction files, and a restarted
  // debug server numbers them anew.
  const copies = await Promise.allSettled(
    report.kernelBugs.map(async (bug) => {
      await copyFile(join(KERNEL_BUG_DIRECTORY, `bug-${bug}.json`), join(directory, `kernel-bug-${bug}.json`));
      return bug;
    }),
  );
  const copied = copies.flatMap((c) => (c.status === 'fulfilled' ? [c.value] : []));
  const summary = {
    created: date.toISOString(),
    note: report.note,
    attempted: report.attempted !== null,
    unopened: report.unopened !== null,
    kernelBugs: report.kernelBugs,
    kernelBugFiles: copied.map((bug) => `kernel-bug-${bug}.json`),
    objects: report.objects,
    context: report.context,
  };
  await writeFile(join(directory, 'report.json'), `${JSON.stringify(summary, null, REPORT_INDENT)}\n`);
  await writeFile(join(directory, 'part.part.json'), report.part);
  if (report.attempted !== null) {
    await writeFile(join(directory, 'attempted.part.json'), report.attempted);
  }
  if (report.unopened !== null) {
    await writeFile(join(directory, 'unopened.part.json'), report.unopened);
  }
  return directory;
}

/** The body of a request, parsed as JSON; none if it is no JSON. */
async function jsonBody(request: IncomingMessage): Promise<unknown> {
  let text = '';
  for await (const chunk of request) {
    text += String(chunk);
  }
  try {
    return JSON.parse(text);
  } catch {
    return null;
  }
}

/** What the plugin needs: where the repository lies. */
export interface BugReportsOptions {
  /** The directory of the repository; the reports go to `bug-reports` in it. */
  readonly repository: string;
}

/**
 * The plugin of the development server.
 *
 * # Preconditions
 * Used only by the development server (`apply: 'serve'`).
 */
export function bugReports(options: BugReportsOptions): Plugin {
  return {
    name: 'purrametric-bug-reports',
    apply: 'serve',
    configureServer(server: ViteDevServer) {
      server.middlewares.use(BUG_REPORT_PATH, (request, reply) => {
        jsonBody(request)
          .then(async (body) => {
            const report = bugReportRequest(body);
            if (report === null) {
              reply.statusCode = STATUS_REFUSED;
              reply.end('the body is no bug report');
              return;
            }
            const directory = await writeReport(join(options.repository, 'bug-reports'), report, new Date());
            server.config.logger.info(`bug report written to ${directory}`);
            reply.setHeader('Content-Type', 'text/plain; charset=utf-8');
            reply.end(relative(options.repository, directory));
          })
          .catch((error: unknown) => {
            reply.statusCode = STATUS_FAILED;
            reply.end(error instanceof Error ? error.message : String(error));
          });
      });
    },
  };
}
