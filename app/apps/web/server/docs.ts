// The documentation of the kernel on the development server: the built pages, static files in a directory that git
// ignores, served as they are. The debug tools link to them; without a build the server answers 404.
import { extname } from 'node:path';

import { DOCS_PATH } from '@purrametric/kernel-client/debug-server';
import type { Plugin, ViteDevServer } from 'vite';

import { answerFile, fileInside, type Reply, type Request, requestPath } from './http.ts';

/** The page of the path of the documentation itself. */
const INDEX_PAGE = 'index.html';

/** The files the documentation consists of, by their extension, with their content types. */
const CONTENT_TYPES: ReadonlyMap<string, string> = new Map([
  ['.html', 'text/html; charset=utf-8'],
  ['.js', 'text/javascript; charset=utf-8'],
  ['.css', 'text/css; charset=utf-8'],
]);

/** The content type of what the server answers for a file it does not serve: the reason as text. */
const NOT_SERVED_TYPE = 'text/plain; charset=utf-8';

/** The file below the documentation a path below [`DOCS_PATH`] names: its start page for the path itself. */
export function docsFile(path: string): string {
  return path.replace(/^\/+/, '') || INDEX_PAGE;
}

/**
 * Answers a request below [`DOCS_PATH`] with the file it names in `directory`: 404 for a file that is missing, of
 * another kind or outside the directory.
 *
 * # Preconditions
 * The URL of the request is relative to [`DOCS_PATH`], as the middleware of a server mounted there receives it.
 */
export function serveDocs(request: Request, reply: Reply, directory: string): void {
  const name = docsFile(requestPath(request));
  const type = CONTENT_TYPES.get(extname(name));
  answerFile(
    reply,
    name,
    (file) => (type === undefined ? Promise.resolve(null) : fileInside(directory, file)),
    type ?? NOT_SERVED_TYPE,
  );
}

/** Where the plugin finds the documentation. */
export interface DocsOptions {
  /** The directory of the built pages. */
  readonly directory: string;
}

/** The plugin of Vite that serves the documentation of the kernel below [`DOCS_PATH`]. */
export function docs(options: DocsOptions): Plugin {
  return {
    name: 'purrametric-docs',
    configureServer(server: ViteDevServer) {
      server.middlewares.use(DOCS_PATH, (request, reply) => serveDocs(request, reply, options.directory));
    },
  };
}
