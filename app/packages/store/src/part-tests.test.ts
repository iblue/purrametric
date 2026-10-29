import { DebugServerError } from '@purrametric/kernel-client';
import type { PartTestReport, PartTestResult } from '@purrametric/protocol';
import { describe, expect, it } from 'vitest';

import { createPartTests } from './part-tests';

/** A result of a test that passed unchanged. */
function result(test: string): PartTestResult {
  return {
    test,
    description: '',
    verdict: 'unchanged',
    failures: [],
    changes: [],
    times: [],
    counterBudgets: [],
    snapshot: null,
  };
}

/** A report of the tests named. */
function report(...tests: string[]): PartTestReport {
  return { tests: tests.map(result), intersections: [] };
}

/** The answer of the server: a report, or a refusal. */
function answer(next: PartTestReport | Error | undefined): Promise<PartTestReport> {
  return next instanceof Error || next === undefined ? Promise.reject(next) : Promise.resolve(next);
}

/** Part tests on a client that answers with `reports` in turn and records what it was asked. */
function setup(reports: (PartTestReport | Error)[], saved: string | null = 'the open part') {
  const opened: string[] = [];
  const asked: unknown[] = [];
  const tests = createPartTests({
    client: {
      run: () => answer(reports.shift()),
      approve: (names) => {
        asked.push(['approve', names]);
        return answer(reports.shift());
      },
      save: (test, description, content) => {
        asked.push(['save', test, description, content]);
        return answer(reports.shift());
      },
      part: (test) =>
        test === 'missing' ? Promise.reject(new DebugServerError('HTTP 404')) : Promise.resolve(`part ${test}`),
    },
    openPart: (content) => {
      opened.push(content);
      return Promise.resolve();
    },
    savePart: () => Promise.resolve(saved),
  });
  return { tests, opened, asked };
}

describe('createPartTests', () => {
  it('runs the tests and keeps the chosen test while it is in the report', async () => {
    const { tests } = setup([report('a', 'b'), report('a')]);
    const running = tests.actions.run();
    expect(tests.store.getState().status).toBe('running');
    await running;
    expect(tests.store.getState().report?.tests.map((t) => t.test)).toEqual(['a', 'b']);
    tests.actions.select('b');
    expect(tests.store.getState().selected).toBe('b');
    tests.actions.select('unknown');
    expect(tests.store.getState().selected).toBeNull();
    tests.actions.select('b');
    await tests.actions.run();
    expect(tests.store.getState().selected).toBeNull();
  });

  it('keeps the report of the last run when a run is refused', async () => {
    const { tests } = setup([report('a'), new DebugServerError('cargo failed')]);
    await tests.actions.run();
    await tests.actions.run();
    const state = tests.store.getState();
    expect(state.status).toBe('idle');
    expect(state.error).toEqual({ kind: 'server', detail: 'cargo failed' });
    expect(state.report?.tests).toHaveLength(1);
  });

  it('approves tests and shows the report of the new run', async () => {
    const { tests, asked } = setup([report('a'), report('a', 'b')]);
    await tests.actions.approve([]);
    expect(asked).toEqual([]);
    await tests.actions.approve(['a']);
    expect(asked).toEqual([['approve', ['a']]]);
    expect(tests.store.getState().report?.tests).toHaveLength(1);
  });

  it('keeps the open part as a new test and chooses it', async () => {
    const { tests, asked } = setup([new DebugServerError('the test a/b exists'), report('a/b', 'a/c')]);
    tests.actions.startDraft();
    await tests.actions.save('a/b', 'd');
    expect(tests.store.getState()).toMatchObject({
      draft: true,
      error: { kind: 'server', detail: 'the test a/b exists' },
    });
    await tests.actions.save('a/c', 'd');
    expect(asked).toEqual([
      ['save', 'a/b', 'd', 'the open part'],
      ['save', 'a/c', 'd', 'the open part'],
    ]);
    expect(tests.store.getState()).toMatchObject({ draft: false, selected: 'a/c', opened: 'a/c', error: null });
    tests.actions.startDraft();
    tests.actions.cancelDraft();
    expect(tests.store.getState().draft).toBe(false);
  });

  it('says so when the kernel cannot write the open part', async () => {
    const { tests, asked } = setup([], null);
    await tests.actions.save('a/b', '');
    expect(tests.store.getState().error).toEqual({ kind: 'unsaved' });
    expect(asked).toEqual([]);
  });

  it('opens the part of a test in the session', async () => {
    const { tests, opened } = setup([]);
    await tests.actions.open('extrude/blind/box');
    expect(opened).toEqual(['part extrude/blind/box']);
    expect(tests.store.getState().opened).toBe('extrude/blind/box');
    await tests.actions.open('missing');
    expect(tests.store.getState().error).toEqual({ kind: 'server', detail: 'HTTP 404' });
    expect(opened).toHaveLength(1);
  });

  it('ends a run, an approval and a save when a bug goes on, so that the next request is sent', async () => {
    const bug = new Error('a bug of the client');
    const { tests, asked } = setup([bug, bug, bug, report('a')]);
    await expect(tests.actions.run()).rejects.toBe(bug);
    expect(tests.store.getState()).toMatchObject({ status: 'idle', error: null });
    await expect(tests.actions.approve(['a'])).rejects.toBe(bug);
    expect(tests.store.getState().status).toBe('idle');
    tests.actions.startDraft();
    await expect(tests.actions.save('a', 'd')).rejects.toBe(bug);
    expect(tests.store.getState()).toMatchObject({ status: 'idle', draft: true });
    await tests.actions.run();
    expect(tests.store.getState().report?.tests.map((t) => t.test)).toEqual(['a']);
    expect(asked).toEqual([
      ['approve', ['a']],
      ['save', 'a', 'd', 'the open part'],
    ]);
  });
});
