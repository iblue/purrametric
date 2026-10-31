import { mkdir, mkdtemp, writeFile } from 'node:fs/promises';
import { tmpdir } from 'node:os';
import { join } from 'node:path';

import { describe, expect, it } from 'vitest';

import { docsFile, serveDocs } from './docs.ts';
import { type Reply, STATUS_NOT_FOUND } from './http.ts';

/** A directory of documentation with a start page, a page below it and a file of another kind. */
async function built(): Promise<string> {
  const root = await mkdtemp(join(tmpdir(), 'purrametric-docs-'));
  await mkdir(join(root, 'fn'));
  await writeFile(join(root, 'index.html'), 'the index');
  await writeFile(join(root, 'fn', 'blend.html'), 'the page of blend');
  await writeFile(join(root, 'site.css'), 'the style');
  await writeFile(join(root, 'notes.txt'), 'not a part of the pages');
  return root;
}

/** The answer of the server to a request for `url`. */
function answer(url: string, directory: string): Promise<{ status: number; type: string; body: string }> {
  return new Promise((done) => {
    let type = '';
    const reply: Reply = {
      statusCode: 200,
      setHeader(name, value) {
        if (name === 'Content-Type') {
          type = value;
        }
      },
      end(body) {
        done({ status: this.statusCode, type, body: body ?? '' });
      },
    };
    const request = {
      url,
      async *[Symbol.asyncIterator]() {
        yield* [];
      },
    };
    serveDocs(request, reply, directory);
  });
}

describe('docsFile', () => {
  it('takes the start page for the path itself and a file below it as it is', () => {
    expect(docsFile('/')).toBe('index.html');
    expect(docsFile('/fn/blend.html')).toBe('fn/blend.html');
  });
});

describe('serveDocs', () => {
  it('serves the start page and the pages below it with their content types', async () => {
    const root = await built();
    await expect(answer('/', root)).resolves.toEqual({
      status: 200,
      type: 'text/html; charset=utf-8',
      body: 'the index',
    });
    await expect(answer('/fn/blend.html?x=1', root)).resolves.toMatchObject({ body: 'the page of blend' });
    await expect(answer('/site.css', root)).resolves.toMatchObject({ type: 'text/css; charset=utf-8' });
  });

  it('answers 404 for a missing file, another kind of file, and without a build', async () => {
    const root = await built();
    await expect(answer('/fn/missing.html', root)).resolves.toMatchObject({ status: STATUS_NOT_FOUND });
    await expect(answer('/notes.txt', root)).resolves.toMatchObject({ status: STATUS_NOT_FOUND });
    await expect(answer('/', join(root, 'not-built'))).resolves.toMatchObject({ status: STATUS_NOT_FOUND });
  });

  it('serves nothing outside the directory', async () => {
    const root = await built();
    await writeFile(join(root, '..', 'purrametric-docs-outside.html'), 'outside');
    await expect(answer('/..%2Fpurrametric-docs-outside.html', root)).resolves.toMatchObject({
      status: STATUS_NOT_FOUND,
    });
  });
});
