// The build of the application as the page shows it in the dialog Version: the version of the web app's package, the
// commit of the repository it is built from, whether its files had changes that were not committed, and when it was
// built. Read once, when the build or the development server starts.
import { execFileSync } from 'node:child_process';
import { readFileSync } from 'node:fs';

import { isObject } from './http.ts';

/**
 * The build of the application; the page takes it as its `AppBuild`.
 *
 * # Invariants
 * `version` is not empty; `commit` is the full hash of a commit where it is not none. `appBuild` establishes both.
 */
export interface Build {
  readonly version: string;
  readonly commit: string | null;
  readonly modified: boolean;
  readonly builtAt: number;
}

/**
 * The output of git run with `args` in `repository`, without the line break at its end, or none where git cannot
 * answer: git is not installed, or `repository` is no repository of git.
 */
function git(repository: string, args: readonly string[]): string | null {
  try {
    return execFileSync('git', args, { cwd: repository, encoding: 'utf8', stdio: ['ignore', 'pipe', 'ignore'] }).trim();
  } catch {
    return null;
  }
}

/**
 * The version of the package whose `package.json` is `packageFile`.
 *
 * # Errors
 * Throws where the file cannot be read, is no JSON or has no version that is a string other than the empty one: the
 * build cannot name what it builds.
 */
export function packageVersion(packageFile: string): string {
  const parsed: unknown = JSON.parse(readFileSync(packageFile, 'utf8'));
  const version = isObject(parsed) ? parsed['version'] : undefined;
  if (typeof version !== 'string' || version === '') {
    throw new Error(`${packageFile} names no version`);
  }
  return version;
}

/**
 * The build of the application of the version `version` from the files in `repository` at the time `now` (in
 * milliseconds since 1970, UTC): the commit checked out there and whether its files differ from it. Where git cannot
 * answer, the commit is none and the files count as unmodified.
 *
 * # Preconditions
 * `version` is not empty.
 *
 * # Cost
 * Runs git twice.
 */
export function appBuild(repository: string, version: string, now: number): Build {
  const commit = git(repository, ['rev-parse', 'HEAD']);
  const changes = commit === null ? null : git(repository, ['status', '--porcelain']);
  return { version, commit, modified: changes !== null && changes !== '', builtAt: now };
}
