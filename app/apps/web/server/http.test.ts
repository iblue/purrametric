import { mkdir, mkdtemp, writeFile } from 'node:fs/promises';
import { tmpdir } from 'node:os';
import { join } from 'node:path';

import { describe, expect, it } from 'vitest';

import { fileInside, jsonBody, type Reply, serveFile, STATUS_FAILED, STATUS_NOT_FOUND } from './http.ts';

/** A request with a URL and a body in chunks. */
function request(url: string, ...chunks: string[]) {
  return {
    url,
    async *[Symbol.asyncIterator]() {
      yield* chunks;
    },
  };
}

/** A reply that records its status, headers and body, and resolves once it ended. */
function reply() {
  const ending: { done: ((body: string) => void) | null } = { done: null };
  const body = new Promise<string>((done) => {
    ending.done = done;
  });
  const headers = new Map<string, string>();
  const recorded: Reply & { readonly headers: Map<string, string>; readonly body: Promise<string> } = {
    statusCode: 200,
    headers,
    body,
    setHeader: (name, value) => headers.set(name, value),
    end: (text) => ending.done?.(text ?? ''),
  };
  return recorded;
}

/** The files below `root`, named by the query parameter `path`, found by `find`. */
function files(root: string, find = (name: string) => fileInside(root, name)) {
  return { parameter: 'path', find, contentType: 'text/plain' };
}

/** A directory with a file `a.txt` and, beside it, a file outside it. */
async function served(): Promise<string> {
  const root = await mkdtemp(join(tmpdir(), 'pm-http-'));
  await mkdir(join(root, 'inside'));
  await writeFile(join(root, 'inside', 'a.txt'), 'content of a');
  await writeFile(join(root, 'outside.txt'), 'secret');
  return join(root, 'inside');
}

describe('jsonBody', () => {
  it('parses the body of a request from its chunks, and takes what is no JSON as none', async () => {
    expect(await jsonBody(request('/', '{"a":', '1}'))).toEqual({ a: 1 });
    expect(await jsonBody(request('/', 'no json'))).toBeNull();
  });
});

describe('fileInside', () => {
  it('finds a file below the root and nothing outside of it', async () => {
    const root = await served();
    expect(await fileInside(root, 'a.txt')).toMatch(/a\.txt$/);
    expect(await fileInside(root, '../outside.txt')).toBeNull();
    await expect(fileInside(root, 'missing.txt')).rejects.toThrow('ENOENT');
  });
});

describe('serveFile', () => {
  it('answers with the content of the file the query names', async () => {
    const root = await served();
    const answer = reply();
    serveFile(request('/source?path=a.txt'), answer, files(root));
    expect(await answer.body).toBe('content of a');
    expect(answer.statusCode).toBe(200);
    expect(answer.headers.get('Content-Type')).toBe('text/plain');
  });

  it('answers 404 with the reason for a file not served or missing, 500 for one that cannot be read', async () => {
    const root = await served();
    const outside = reply();
    serveFile(request('/source?path=../outside.txt'), outside, files(root));
    expect(await outside.body).toContain('../outside.txt');
    expect(outside.statusCode).toBe(STATUS_NOT_FOUND);
    const missing = reply();
    serveFile(request('/source?path=missing.txt'), missing, files(root));
    expect(await missing.body).not.toBe('');
    expect(missing.statusCode).toBe(STATUS_NOT_FOUND);
    const broken = reply();
    serveFile(
      request('/source?path=a.txt'),
      broken,
      files(root, () => Promise.reject(new Error('disk broken'))),
    );
    expect(await broken.body).toBe('disk broken');
    expect(broken.statusCode).toBe(STATUS_FAILED);
  });
});
