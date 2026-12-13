import { DebugServerError } from '@purrametric/kernel-client';
import type { BugReportRequest } from '@purrametric/kernel-client';
import { type ScriptedAnswer, ScriptedTransport } from '@purrametric/kernel-client/testing';
import { type ErrorView, type FeatureView, PROTOCOL_VERSION, type Request } from '@purrametric/protocol';
import { describe, expect, it } from 'vitest';

import { createApp } from './app-store';
import { memoryFonts } from './fonts';
import { memoryLibrary } from './part-library';
import { createBugReporter, kernelBugsIn } from './bug-reports';
import { REGION_NAMES } from './held.fixture';

/** An error with a code and numbers. */
function error(code: string, numbers: number[]): ErrorView {
  return { code, objects: [], numbers, position: null };
}

/**
 * A kernel whose part has one feature that aborted with the bug of reproduction file 7, or none if `capture` fails.
 * It opens no part file.
 */
function kernel(capture: boolean) {
  const failed: FeatureView = {
    name: 1,
    spec: { type: 'sketch', placement: { type: 'base', plane: 'Top' }, flip: false },
    suppressed: false,
    hidden: false,
    consumedBy: null,
    drivers: [],
    status: { type: 'failed', error: error('Internal.InvalidId', [7]) },
    warnings: [],
  };
  const part = {
    features: [failed],
    rollback: 1,
    canUndo: false,
    canRedo: false,
    variables: [],
    appearance: { part: null, features: [], faces: [] },
  };
  const empty = {
    kind: 'Main' as const,
    reset: true,
    bodies: [],
    faces: [],
    removedFaces: [],
    threads: [],
    looks: [],
    faceLooks: [],
    bounds: null,
    sketches: [],
    planes: [],
    points: [],
    curves: [],
    edgePieces: [],
  };
  return (request: Request): ScriptedAnswer => {
    if (request.body.type === 'hello') {
      return { kind: 'ok', body: { type: 'hello', version: PROTOCOL_VERSION, build: 'fake', basePlanes: [] } };
    }
    if (request.body.type === 'openPart') {
      return { kind: 'failed', error: { type: 'badRequest', detail: 'not a part file' } };
    }
    if (request.body.type === 'captureBug') {
      const objects = request.body.objects.map((id) => ({
        name: { id, text: `Face(${id})` },
        fields: id === 21 ? [{ label: 'surface', value: 'plane' }] : [],
      }));
      return capture
        ? {
            kind: 'ok',
            body: {
              type: 'bugCapture',
              part: 'P',
              attempted: null,
              refused: {
                type: 'refused',
                error: { code: 'Reference.NotInInput', objects: [4], numbers: [], position: null },
              },
              names: [{ id: 4, text: 'Vertex(…)' }],
              objects,
            },
          }
        : { kind: 'failed', error: { type: 'unsupported', code: 'CaptureBug' } };
    }
    return { kind: 'ok', body: { type: 'part', part, views: [empty], around: null, translated: null } };
  };
}

/**
 * A started application on `kernel`, with the `autosave` in its storage, and its bug reports on a server that records
 * the reports or fails on them with `failure`.
 */
async function setup(capture = true, failure: Error | null = null, autosave: string | null = null) {
  const app = createApp({
    transport: new ScriptedTransport(kernel(capture)),
    storage: { load: () => (autosave === null ? null : { content: autosave, label: null }), save: () => true },
    library: memoryLibrary(() => 0),
    fonts: memoryFonts(),
    now: () => 0,
    specNames: REGION_NAMES,
    specNumbers: () => [],
    earlier: null,
  });
  await app.actions.start();
  const sent: BugReportRequest[] = [];
  const reporter = createBugReporter({
    app,
    client: {
      report: (report) => {
        sent.push(report);
        return failure ? Promise.reject(failure) : Promise.resolve('bug-reports/r');
      },
    },
  });
  return { reporter, sent };
}

describe('kernelBugsIn', () => {
  it('takes the last number of every bug once, and nothing of other errors', () => {
    const errors = [error('Internal.Check', [3]), error('Parameter.X', [9]), error('Internal.InvalidId', [1, 3])];
    expect(kernelBugsIn(errors)).toEqual([3]);
    expect(kernelBugsIn([error('Internal.Check', [5]), error('Internal.Check', [])])).toEqual([5]);
  });
});

describe('createBugReporter', () => {
  it('writes the captured part with the note, the bugs of the kernel and the context', async () => {
    const { reporter, sent } = await setup();
    reporter.actions.open();
    expect(reporter.store.getState().open).toBe(true);
    await reporter.actions.report('the sketch fails');
    expect(reporter.store.getState()).toMatchObject({ status: 'written', directory: 'bug-reports/r', error: null });
    expect(sent).toHaveLength(1);
    expect(sent[0]).toMatchObject({
      note: 'the sketch fails',
      part: 'P',
      attempted: null,
      unopened: null,
      kernelBugs: [7],
    });
    expect(sent[0]?.context).toMatchObject({
      mode: { kind: 'model' },
      refused: { type: 'refused', error: { code: 'Reference.NotInInput', objects: [4], numbers: [], position: null } },
      names: [{ id: 4, text: 'Vertex(…)' }],
    });
    reporter.actions.close();
    expect(reporter.store.getState().open).toBe(false);
  });

  it('adds the autosaved part that did not open', async () => {
    const { reporter, sent } = await setup(true, null, 'broken');
    await reporter.actions.report('the part is gone');
    expect(sent[0]).toMatchObject({ part: 'P', unopened: 'broken' });
  });

  it('marks objects, keeps a note on each and reports them with what the kernel knows', async () => {
    const { reporter, sent } = await setup();
    reporter.actions.open();
    reporter.actions.toggleObject(21, 'face');
    reporter.actions.toggleObject(22, 'edge');
    reporter.actions.toggleObject(23, 'vertex');
    reporter.actions.toggleObject(22, 'edge');
    reporter.actions.annotate(21, 'this face is too short');
    expect(reporter.store.getState().objects).toEqual([
      { name: 21, kind: 'face', note: 'this face is too short' },
      { name: 23, kind: 'vertex', note: '' },
    ]);
    await reporter.actions.report('x');
    expect(sent[0]?.objects).toEqual([
      {
        kind: 'face',
        id: 21,
        name: 'Face(21)',
        note: 'this face is too short',
        fields: [{ label: 'surface', value: 'plane' }],
      },
      { kind: 'vertex', id: 23, name: 'Face(23)', note: '', fields: [] },
    ]);
    reporter.actions.open();
    expect(reporter.store.getState().objects).toEqual([]);
  });

  it('says why when the kernel cannot capture the part or the server refuses the report', async () => {
    const uncaptured = await setup(false);
    await uncaptured.reporter.actions.report('x');
    expect(uncaptured.reporter.store.getState()).toMatchObject({ status: 'idle', error: { kind: 'uncaptured' } });
    expect(uncaptured.sent).toEqual([]);
    const refused = await setup(true, new DebugServerError('disk full'));
    await refused.reporter.actions.report('x');
    expect(refused.reporter.store.getState().error).toEqual({ kind: 'server', detail: 'disk full' });
  });

  it('ends the writing when a bug goes on, so that the next report is written', async () => {
    const bug = new Error('a bug of the client');
    const { reporter, sent } = await setup(true, bug);
    await expect(reporter.actions.report('x')).rejects.toBe(bug);
    expect(reporter.store.getState()).toMatchObject({ status: 'idle', error: null });
    await expect(reporter.actions.report('y')).rejects.toBe(bug);
    expect(sent.map((report) => report.note)).toEqual(['x', 'y']);
  });
});
