import { execFileSync } from 'node:child_process';
import { mkdtemp, rm, writeFile } from 'node:fs/promises';
import { tmpdir } from 'node:os';
import { join } from 'node:path';

import { afterEach, describe, expect, it } from 'vitest';

import { appBuild, packageVersion } from './build-info.ts';

/** The time the builds of the tests are made at. */
const NOW = 1_700_000_000_000;

/** The directories the tests made, removed after each. */
const made: string[] = [];

afterEach(async () => {
  await Promise.all(made.splice(0).map((directory) => rm(directory, { recursive: true, force: true })));
});

/** A new empty directory. */
async function newDirectory(): Promise<string> {
  const created = await mkdtemp(join(tmpdir(), 'purrametric-build-'));
  made.push(created);
  return created;
}

/** Runs git in `repository` as an author the tests name. */
function git(repository: string, ...args: string[]): string {
  return execFileSync('git', ['-c', 'user.name=Test', '-c', 'user.email=test@example.invalid', ...args], {
    cwd: repository,
    encoding: 'utf8',
  }).trim();
}

/** A repository with one file committed; resolves with its directory and the commit. */
async function newRepository(): Promise<{ readonly path: string; readonly commit: string }> {
  const path = await newDirectory();
  git(path, 'init', '--quiet');
  await writeFile(join(path, 'part.txt'), 'first');
  git(path, 'add', 'part.txt');
  git(path, 'commit', '--quiet', '-m', 'first');
  return { path, commit: git(path, 'rev-parse', 'HEAD') };
}

describe('appBuild', () => {
  it('names the commit checked out, unmodified while the files are as committed', async () => {
    const { path, commit } = await newRepository();
    expect(appBuild(path, '2.0.0', NOW)).toEqual({ version: '2.0.0', commit, modified: false, builtAt: NOW });
  });

  it('marks a build whose files have changes not committed', async () => {
    const { path, commit } = await newRepository();
    await writeFile(join(path, 'part.txt'), 'changed');
    expect(appBuild(path, '2.0.0', NOW)).toEqual({ version: '2.0.0', commit, modified: true, builtAt: NOW });
  });

  it('names no commit outside a repository', async () => {
    const path = await newDirectory();
    expect(appBuild(path, '2.0.0', NOW)).toEqual({ version: '2.0.0', commit: null, modified: false, builtAt: NOW });
  });
});

describe('packageVersion', () => {
  it('reads the version of a package', async () => {
    const file = join(await newDirectory(), 'package.json');
    await writeFile(file, JSON.stringify({ name: 'web', version: '2.0.0' }));
    expect(packageVersion(file)).toBe('2.0.0');
  });

  it('refuses a package without a version', async () => {
    const file = join(await newDirectory(), 'package.json');
    await writeFile(file, JSON.stringify({ name: 'web', version: '' }));
    expect(() => packageVersion(file)).toThrow('names no version');
  });
});
