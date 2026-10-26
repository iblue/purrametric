// The part tests of the development server: it runs the kernel's test runner (`pm-testing`, built and started by
// cargo) for the pages, approves tests, keeps a part as a new test and serves the parts of the tests, so that the debug
// tools work whatever transport a page uses for its kernel.
//
// The runner runs one job at a time, in the order the pages ask; a page that asks for a report while a run waits or
// goes on gets the report of that run.
//
// Rejected: running the tests in the kernel of the page. The runner reads and writes the directory of the parts and
// writes reproduction files, which the kernel as WebAssembly cannot, and the runner would become part of the product.
import { spawn } from 'node:child_process';
import type { IncomingMessage, ServerResponse } from 'node:http';
import { readFile, realpath } from 'node:fs/promises';
import { join, relative, resolve, sep } from 'node:path';

import {
  type ApproveRequest,
  PART_APPROVE_PATH,
  PART_FILE_PATH,
  PART_SAVE_PATH,
  PART_TEST_PARAMETER,
  PART_TESTS_PATH,
  type SaveRequest,
} from '@purrametric/kernel-client/debug-server';
import type { Plugin, ViteDevServer } from 'vite';

/** The extension of the part file of a test, as the runner names it. */
const PART_EXTENSION = '.part.json';

/** The exit status of `run` when every test ran; some may have failed (status 1), which the report says. */
const RAN = new Set([0, 1]);

/** HTTP status of a request the runner refuses, e.g. a name that is taken. */
const STATUS_REFUSED = 400;

/** HTTP status of a part that does not exist. */
const STATUS_NOT_FOUND = 404;

/** HTTP status of a run that could not take place, e.g. because the runner does not compile. */
const STATUS_FAILED = 500;

/** How a run of the runner ended. */
interface Ended {
  readonly code: number | null;
  readonly out: string;
  readonly err: string;
}

/** The runner refused a request; the message says why, for developers. */
class Refused extends Error {}

/**
 * The file of the part of `test` below `parts`, or none if the name leads outside of it (e.g. with `..` or through a
 * link).
 *
 * # Errors
 * Rejects when the file does not exist.
 */
export async function servedPart(parts: string, test: string): Promise<string | null> {
  const real = await realpath(resolve(parts, `${test}${PART_EXTENSION}`));
  const inside = relative(await realpath(parts), real);
  return inside.startsWith('..') || inside.startsWith(sep) ? null : real;
}

/** Runs `pm-testing` of the kernel in `kernel` with `args`, `input` on its standard input. */
function pmTesting(kernel: string, args: readonly string[], input: string): Promise<Ended> {
  return new Promise((done, fail) => {
    const runner = spawn(
      'cargo',
      ['run', '--quiet', '--manifest-path', join(kernel, 'Cargo.toml'), '-p', 'pm-testing', '--', ...args],
      { cwd: kernel, stdio: ['pipe', 'pipe', 'pipe'] },
    );
    let out = '';
    let err = '';
    runner.stdout.on('data', (chunk: Buffer) => (out += chunk.toString()));
    runner.stderr.on('data', (chunk: Buffer) => (err += chunk.toString()));
    runner.on('error', (error) => fail(error));
    runner.on('close', (code) => done({ code, out, err }));
    runner.stdin.end(input);
  });
}

/**
 * Runs the part tests of the kernel in `kernel` and resolves with the report as JSON.
 *
 * # Errors
 * Rejects with what the runner or cargo wrote to standard error if the tests could not run.
 */
export async function runTests(kernel: string): Promise<string> {
  const { code, out, err } = await pmTesting(kernel, ['run', '--json'], '');
  if (code === null || !RAN.has(code) || out.trim() === '') {
    throw new Error(`pm-testing ended with ${code ?? 'a signal'}: ${err}`);
  }
  return out;
}

/**
 * Runs `pm-testing` with `args` and `input` for a change of the tests.
 *
 * # Errors
 * Rejects with `Refused` and the reason of the runner if it ends with another status than success.
 */
async function change(kernel: string, args: readonly string[], input: string): Promise<void> {
  const { code, err } = await pmTesting(kernel, args, input);
  if (code !== 0) {
    throw new Refused(err.trim());
  }
}

/** Whether a value is an object with string keys. */
function isObject(value: unknown): value is Record<string, unknown> {
  return typeof value === 'object' && value !== null && !Array.isArray(value);
}

/** The approval a page posted, or none if the body is no `ApproveRequest`. */
export function approveRequest(body: unknown): ApproveRequest | null {
  if (!isObject(body) || !Array.isArray(body['tests'])) {
    return null;
  }
  const tests: unknown[] = body['tests'];
  return tests.every((t) => typeof t === 'string') ? { tests: tests.filter((t) => typeof t === 'string') } : null;
}

/** The part a page posted to keep, or none if the body is no `SaveRequest`. */
export function saveRequest(body: unknown): SaveRequest | null {
  if (!isObject(body)) {
    return null;
  }
  const { test, description, content } = body;
  return typeof test === 'string' && typeof description === 'string' && typeof content === 'string'
    ? { test, description, content }
    : null;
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

/** Answers with a report, or with the reason why there is none. */
function answer(reply: ServerResponse, report: Promise<string>): void {
  report
    .then((json) => {
      reply.setHeader('Content-Type', 'application/json; charset=utf-8');
      reply.end(json);
    })
    .catch((error: unknown) => {
      reply.statusCode = error instanceof Refused ? STATUS_REFUSED : STATUS_FAILED;
      reply.end(error instanceof Error ? error.message : String(error));
    });
}

/** What the plugin needs: where the kernel lies. */
export interface PartTestsOptions {
  /** The directory of the kernel; its parts lie in `parts`. */
  readonly kernel: string;
}

/**
 * The plugin of the development server.
 *
 * # Preconditions
 * Used only by the development server (`apply: 'serve'`).
 */
export function partTests(options: PartTestsOptions): Plugin {
  return {
    name: 'purrametric-part-tests',
    apply: 'serve',
    configureServer(server: ViteDevServer) {
      const { kernel } = options;
      /** The end of the last job queued; every job waits for it. */
      let queue: Promise<unknown> = Promise.resolve();
      /** The report of the run queued last that has not begun, which another request for a report shares. */
      let waiting: Promise<string> | null = null;
      const serial = <T>(job: () => Promise<T>): Promise<T> => {
        const next = queue.then(job, job);
        queue = next.catch(() => undefined);
        return next;
      };
      const report = (): Promise<string> => {
        waiting ??= serial(() => {
          waiting = null;
          return runTests(kernel);
        });
        return waiting;
      };
      server.middlewares.use(PART_TESTS_PATH, (_request, reply) => answer(reply, report()));
      server.middlewares.use(PART_APPROVE_PATH, (request, reply) => {
        const run = jsonBody(request).then(async (body) => {
          const approval = approveRequest(body);
          if (approval === null || approval.tests.length === 0) {
            throw new Refused('the body names no tests to approve');
          }
          await serial(() => change(kernel, ['approve', ...approval.tests], ''));
          return report();
        });
        answer(reply, run);
      });
      server.middlewares.use(PART_SAVE_PATH, (request, reply) => {
        const run = jsonBody(request).then(async (body) => {
          const save = saveRequest(body);
          if (save === null) {
            throw new Refused('the body is no part to keep as a test');
          }
          await serial(() => change(kernel, ['new', save.test, '--description', save.description], save.content));
          return report();
        });
        answer(reply, run);
      });
      server.middlewares.use(PART_FILE_PATH, (request, reply) => {
        const test = new URL(request.url ?? '', 'http://localhost').searchParams.get(PART_TEST_PARAMETER) ?? '';
        servedPart(join(kernel, 'parts'), test)
          .then(async (file) => {
            if (file === null) {
              throw new Error(`not a part test: ${test}`);
            }
            reply.setHeader('Content-Type', 'application/json; charset=utf-8');
            reply.end(await readFile(file, 'utf8'));
          })
          .catch(() => {
            reply.statusCode = STATUS_NOT_FOUND;
            reply.end();
          });
      });
    },
  };
}
