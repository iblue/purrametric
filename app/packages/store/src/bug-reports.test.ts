import { DebugServerError } from '@purrametric/kernel-client';
import type { BugReportRequest } from '@purrametric/kernel-client';
import { type ScriptedAnswer, ScriptedTransport } from '@purrametric/kernel-client/testing';
import { type ErrorView, type FeatureView, PROTOCOL_VERSION, type Request } from '@purrametric/protocol';
import { describe, expect, it } from 'vitest';

import { createApp } from './app-store';
import { createBugReporter, kernelBugsIn } from './bug-reports';

/** An error with a code and numbers. */
function error(code: string, numbers: number[]): ErrorView {
  return { code, objects: [], numbers, position: null };
}

/** A kernel whose part has one feature that aborted with the bug of reproduction file 7, or none if `capture` fails. */
function kernel(capture: boolean) {
  const failed: FeatureView = {
    name: 1,
    spec: { type: 'sketch', placement: { type: 'base', plane: 'Top' }, flip: false },
    suppressed: false,
    hidden: false,
    status: { type: 'failed', error: error('Internal.InvalidId', [7]) },
  };
  const part = { features: [failed], rollback: 1, canUndo: false, canRedo: false };
  const empty = { kind: 'Main' as const, reset: true, bodies: [], faces: [], removedFaces: [], sketches: [] };
  return (request: Request): ScriptedAnswer => {
    if (request.body.type === 'hello') {
      return { kind: 'ok', body: { type: 'hello', version: PROTOCOL_VERSION, build: 'fake', basePlanes: [] } };
    }
    if (request.body.type === 'captureBug') {
      return capture
        ? {
            kind: 'ok',
            body: {
              type: 'bugCapture',
              part: 'P',
              attempted: null,
              refused: { type: 'wrongState', code: 'Reference.NotInInput' },
              names: [{ id: 4, text: 'Vertex(…)' }],
            },
          }
        : { kind: 'failed', error: { type: 'unsupported', code: 'CaptureBug' } };
    }
    return { kind: 'ok', body: { type: 'part', part, views: [empty] } };
  };
}

/** A started application on `kernel` with its bug reports on a server that records the reports or refuses them. */
async function setup(capture = true, refuse = false) {
  const app = createApp({ transport: new ScriptedTransport(kernel(capture)), storage: null, now: () => 0 });
  await app.actions.start();
  const sent: BugReportRequest[] = [];
  const reporter = createBugReporter({
    app,
    client: {
      report: (report) => {
        sent.push(report);
        return refuse ? Promise.reject(new DebugServerError('disk full')) : Promise.resolve('bug-reports/r');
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
    expect(sent[0]).toMatchObject({ note: 'the sketch fails', part: 'P', attempted: null, kernelBugs: [7] });
    expect(sent[0]?.context).toMatchObject({
      mode: { kind: 'model' },
      refused: { type: 'wrongState', code: 'Reference.NotInInput' },
      names: [{ id: 4, text: 'Vertex(…)' }],
    });
    reporter.actions.close();
    expect(reporter.store.getState().open).toBe(false);
  });

  it('says why when the kernel cannot capture the part or the server refuses the report', async () => {
    const uncaptured = await setup(false);
    await uncaptured.reporter.actions.report('x');
    expect(uncaptured.reporter.store.getState()).toMatchObject({ status: 'idle', error: { kind: 'uncaptured' } });
    expect(uncaptured.sent).toEqual([]);
    const refused = await setup(true, true);
    await refused.reporter.actions.report('x');
    expect(refused.reporter.store.getState().error).toEqual({ kind: 'server', detail: 'disk full' });
  });
});
