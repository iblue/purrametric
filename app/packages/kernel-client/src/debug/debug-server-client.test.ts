import { describe, expect, it } from 'vitest';

import type { Fetch } from '../http-transport';
import { SOURCE_PATH } from './bridge-protocol';
import { DebugServerClient, DebugServerError } from './debug-server-client';
import {
  BUG_REPORT_PATH,
  PART_APPROVE_PATH,
  PART_FILE_PATH,
  PART_SAVE_PATH,
  PART_TESTS_PATH,
} from './debug-server-protocol';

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

describe('DebugServerClient', () => {
  it('runs the tests and reads the report', async () => {
    const { fetch, asked } = server({ [PART_TESTS_PATH]: [200, '{"tests":[],"intersections":[]}'] });
    await expect(new DebugServerClient(fetch).run()).resolves.toEqual({ tests: [], intersections: [] });
    expect(asked).toEqual([PART_TESTS_PATH]);
  });

  it('loads the part of a test by its name', async () => {
    const url = `${PART_FILE_PATH}?test=extrude%2Fblind%2Fbox`;
    const { fetch } = server({ [url]: [200, '{"format":"purrametric-part"}'] });
    await expect(new DebugServerClient(fetch).part('extrude/blind/box')).resolves.toBe('{"format":"purrametric-part"}');
  });

  it('loads a source of the kernel, and rejects one the server does not serve', async () => {
    const url = `${SOURCE_PATH}?path=%2Fkernel%2Fa.rs`;
    const { fetch } = server({ [url]: [200, 'fn a() {}'] });
    const client = new DebugServerClient(fetch);
    await expect(client.source('/kernel/a.rs')).resolves.toBe('fn a() {}');
    await expect(client.source('/kernel/b.rs')).rejects.toBeInstanceOf(DebugServerError);
  });

  it('posts the tests to approve and a part to keep, and reads the report of the new run', async () => {
    const { fetch, bodies } = server({
      [PART_APPROVE_PATH]: [200, '{"tests":[],"intersections":[]}'],
      [PART_SAVE_PATH]: [200, '{"tests":[],"intersections":[]}'],
    });
    const client = new DebugServerClient(fetch);
    await expect(client.approve(['a/b'])).resolves.toEqual({ tests: [], intersections: [] });
    await expect(client.save('a/c', 'd', '{}')).resolves.toEqual({ tests: [], intersections: [] });
    expect(bodies).toEqual([{ tests: ['a/b'] }, { test: 'a/c', description: 'd', content: '{}' }]);
  });

  it('posts a bug report and reads the directory it went to', async () => {
    const { fetch, bodies } = server({ [BUG_REPORT_PATH]: [200, 'bug-reports/2026-10-26-120000'] });
    const report = {
      note: 'n',
      part: '{}',
      attempted: null,
      unopened: null,
      kernelBugs: [3],
      objects: [],
      context: { mode: 'model' },
    };
    await expect(new DebugServerClient(fetch).report(report)).resolves.toBe('bug-reports/2026-10-26-120000');
    expect(bodies).toEqual([report]);
  });

  it('rejects with the answer of the server when it fails', async () => {
    const { fetch } = server({ [PART_TESTS_PATH]: [500, 'cargo failed'] });
    const run = new DebugServerClient(fetch).run();
    await expect(run).rejects.toBeInstanceOf(DebugServerError);
    await expect(run).rejects.toThrow('HTTP 500: cargo failed');
    const unreachable = new DebugServerClient(() => Promise.reject(new Error('offline')));
    await expect(unreachable.part('a')).rejects.toThrow('offline');
  });
});
