// What the endpoints of the development server share: the HTTP statuses they answer with, the JSON body of a request,
// the files they serve below a directory, and the answer to a request for such a file by a query parameter.
import { readFile, realpath } from 'node:fs/promises';
import { relative, resolve, sep } from 'node:path';

/** HTTP status of a request the server refuses, e.g. a body that is not what the endpoint takes. */
export const STATUS_REFUSED = 400;

/** HTTP status of a file the server does not serve: it does not exist, or lies outside what is served. */
export const STATUS_NOT_FOUND = 404;

/** HTTP status of a request that failed on the server, e.g. a file it could not read or a runner that broke. */
export const STATUS_FAILED = 500;

/**
 * The origin the URL of a request is resolved against to read its query. The server receives only the path and the
 * query of a URL; the origin is a placeholder, of which nothing is read.
 */
const REQUEST_ORIGIN = 'http://localhost';

/** What the endpoints read of a request: its URL (path and query), and its body as chunks. */
export interface Request extends AsyncIterable<unknown> {
  readonly url?: string | undefined;
}

/** What the endpoints do with the answer to a request (a `ServerResponse`). */
export interface Reply {
  statusCode: number;
  setHeader(name: string, value: string): unknown;
  end(body?: string): unknown;
}

/** Whether a value is an object with string keys, e.g. a parsed JSON body. */
export function isObject(value: unknown): value is Record<string, unknown> {
  return typeof value === 'object' && value !== null && !Array.isArray(value);
}

/**
 * The body of a request, parsed as JSON; none if it is no JSON.
 *
 * # Errors
 * Rejects when the request breaks off while its body is read.
 */
export async function jsonBody(request: AsyncIterable<unknown>): Promise<unknown> {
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

/** The message of an error, for the developer who reads the answer. */
export function errorMessage(error: unknown): string {
  return error instanceof Error ? error.message : String(error);
}

/** The path of the URL of a request, without its query. */
export function requestPath(request: Request): string {
  return new URL(request.url ?? '', REQUEST_ORIGIN).pathname;
}

/** Answers a request with an error status and its reason, for the developer who reads the answer. */
export function answerError(reply: Reply, status: number, reason: string): void {
  reply.statusCode = status;
  reply.setHeader('Content-Type', 'text/plain; charset=utf-8');
  reply.end(reason);
}

/**
 * The file `path` names below `root`, after resolving links, or none if it lies outside (e.g. with `..` or through a
 * link), so that no request reads anything else.
 *
 * # Errors
 * Rejects when the file does not exist.
 */
export async function fileInside(root: string, path: string): Promise<string | null> {
  const real = await realpath(resolve(root, path));
  const inside = relative(await realpath(root), real);
  return inside.startsWith('..') || inside.startsWith(sep) ? null : real;
}

/** Whether an error says that a file does not exist. */
function isMissingFile(error: unknown): boolean {
  return error instanceof Error && 'code' in error && error.code === 'ENOENT';
}

/** How an endpoint serves files named by a query parameter. */
export interface ServedFiles {
  /** The query parameter that names the file. */
  readonly parameter: string;
  /** The file a name stands for, or none if the endpoint does not serve it; rejects if it does not exist. */
  readonly find: (name: string) => Promise<string | null>;
  /** The content type of the files. */
  readonly contentType: string;
}

/**
 * Answers with the content of the file `name` stands for: with 404 if it is not served or does not exist, with 500 if
 * it cannot be read; an error answer says why.
 *
 * # Preconditions
 * None.
 */
export function answerFile(reply: Reply, name: string, find: ServedFiles['find'], contentType: string): void {
  find(name)
    .then(async (file) => {
      if (file === null) {
        answerError(reply, STATUS_NOT_FOUND, `not served: ${name}`);
        return;
      }
      const content = await readFile(file, 'utf8');
      reply.setHeader('Content-Type', contentType);
      reply.end(content);
    })
    .catch((error: unknown) => {
      answerError(reply, isMissingFile(error) ? STATUS_NOT_FOUND : STATUS_FAILED, errorMessage(error));
    });
}

/**
 * Answers a request for a file named by a query parameter, as [`answerFile`].
 *
 * # Preconditions
 * None.
 */
export function serveFile(request: Request, reply: Reply, files: ServedFiles): void {
  const name = new URL(request.url ?? '', REQUEST_ORIGIN).searchParams.get(files.parameter) ?? '';
  answerFile(reply, name, files.find, files.contentType);
}
