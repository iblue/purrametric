import { describe, expect, it } from 'vitest';

import type { Fetch } from '../http-transport';
import { PartTestsClient, PartTestsError } from './part-tests-client';
import { PART_APPROVE_PATH, PART_FILE_PATH, PART_SAVE_PATH, PART_TESTS_PATH } from './part-tests-protocol';

/** A server that answers every URL from `answers` with its status and body, and records what was asked. */
function server(answers: Record<string, [number, string]>): { fetch: Fetch; asked: string[]; bodies: unknown[] } {
  const asked: string[] = [];
  const bodies: unknown[] = [];
  const fetch: Fetch = (url, init) => {
    asked.push(url);
    if (typeof init.body === 'string') {
      bodies.push(JSON.parse(init.body));
    }
    const [status, body] = answers[url] ?? [404, 'not found'];
    return Promise.resolve(new Response(body, { status }));
  };
  return { fetch, asked, bodies };
}

describe('PartTestsClient', () => {
  it('runs the tests and reads the report', async () => {
    const { fetch, asked } = server({ [PART_TESTS_PATH]: [200, '{"tests":[]}'] });
    await expect(new PartTestsClient(fetch).run()).resolves.toEqual({ tests: [] });
    expect(asked).toEqual([PART_TESTS_PATH]);
  });

  it('loads the part of a test by its name', async () => {
    const url = `${PART_FILE_PATH}?test=extrude%2Fblind%2Fbox`;
    const { fetch } = server({ [url]: [200, '{"format":"purrametric-part"}'] });
    await expect(new PartTestsClient(fetch).part('extrude/blind/box')).resolves.toBe('{"format":"purrametric-part"}');
  });

  it('posts the tests to approve and a part to keep, and reads the report of the new run', async () => {
    const { fetch, bodies } = server({
      [PART_APPROVE_PATH]: [200, '{"tests":[]}'],
      [PART_SAVE_PATH]: [200, '{"tests":[]}'],
    });
    const client = new PartTestsClient(fetch);
    await expect(client.approve(['a/b'])).resolves.toEqual({ tests: [] });
    await expect(client.save('a/c', 'd', '{}')).resolves.toEqual({ tests: [] });
    expect(bodies).toEqual([{ tests: ['a/b'] }, { test: 'a/c', description: 'd', content: '{}' }]);
  });

  it('rejects with the answer of the server when it fails', async () => {
    const { fetch } = server({ [PART_TESTS_PATH]: [500, 'cargo failed'] });
    const run = new PartTestsClient(fetch).run();
    await expect(run).rejects.toBeInstanceOf(PartTestsError);
    await expect(run).rejects.toThrow('HTTP 500: cargo failed');
    const unreachable = new PartTestsClient(() => Promise.reject(new Error('offline')));
    await expect(unreachable.part('a')).rejects.toThrow('offline');
  });
});
