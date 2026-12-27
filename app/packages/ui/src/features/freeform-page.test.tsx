// @vitest-environment jsdom
// The page of a Freeform in the frame, against a kernel that builds the net unless its edge is asked for G2, at which
// it fails, or for G3, which it refuses as a whole: the choice of the continuity stays with what the user asked for,
// what the net missed is gone with the net, and going back to G1 brings the net again.
import type { ScriptedAnswer } from '@purrametric/kernel-client/testing';
import type { FeatureStatus, FreeformFaceView, FreeformEdgeView, MeshEdge, Request } from '@purrametric/protocol';
import { act, cleanup, fireEvent, screen, waitFor } from '@testing-library/react';
import { afterEach, describe, expect, it } from 'vitest';

import { answer, barCommand, renderShell } from '../components/shell.fixture';
import { type MessageKey, translate } from '../i18n/i18n';
import { edgeTags } from './freeform-feature';

afterEach(cleanup);

/** A text in the language these tests render in. */
const t = (key: MessageKey): string => translate('en', key);

/** The planar face of the test part and one of its edges, along which it is held to G1 by default. */
const FACE = 13;
const EDGE = 16;

/** What the edge misses on every net the test kernel builds: an angle, in radians. */
const MISSED_ANGLE = 0.01;

/** What the test kernel reports of the net of the face, without its control points: this page does not look at them. */
const NO_NET: Omit<FreeformFaceView, 'edges'> = {
  face: FACE,
  editedAs: FACE,
  direction: EDGE,
  counts: [0, 0],
  degree: [5, 5],
  spans: [1, 1],
  baseDeviation: 0,
  nodes: [],
  base: [],
  bound: [],
  frames: [],
  rows: [],
  entries: [],
  layer: null,
  strokeKept: null,
  own: null,
  deviation: 0,
  deviationAt: [0, 0, 0],
  needles: [],
};

/** The answers of the test kernel. */
function answered(request: Request): ScriptedAnswer {
  const { body } = request;
  const given = answer(request);
  if (body.type !== 'preview' || body.edit.type !== 'insert' || body.edit.spec.type !== 'freeform') {
    return given;
  }
  if (given.kind !== 'ok' || given.body.type !== 'previewed') {
    throw new Error('the test part answers previews');
  }
  const { spec } = body.edit;
  const used = spec.edges[0]?.condition ?? 'G1';
  if (used === 'G3') {
    return { kind: 'failed', error: { type: 'unsupported', code: 'Edit' } };
  }
  const fails = used === 'G2';
  const status: FeatureStatus = fails
    ? {
        type: 'failed',
        error: { code: 'Operation.Freeform.BaseFolds', objects: [FACE], numbers: [], position: null },
      }
    : { type: 'ok' };
  const edge: FreeformEdgeView = {
    edge: EDGE,
    default: 'G1',
    used,
    target: null,
    side: 1,
    joint: { gap: 0, angle: MISSED_ANGLE, curvature: 0, rate: 0 },
    missed: [{ level: 'G1', value: MISSED_ANGLE }],
  };
  const feature = {
    name: 1,
    spec,
    suppressed: false,
    hidden: false,
    consumedBy: null,
    drivers: [],
    status,
    warnings: [],
  };
  const { part } = given.body;
  // The input of the page shows the edge, so that it has a tag in the view.
  const empty = { $buffer: 'f32', offset: 0, len: 0 } as const;
  const indices = { ...empty, $buffer: 'u32' } as const;
  const shown: MeshEdge = {
    edge: EDGE,
    curve: 'line',
    indices,
    tangents: empty,
    curvatures: empty,
    middle: [0, 0, 0],
  };
  const views = given.body.views.map((view) => ({
    ...view,
    faces: view.faces.map((face) => (face.face === FACE ? { ...face, edges: [shown] } : face)),
  }));
  const features = [...part.features, feature];
  return {
    ...given,
    body: {
      ...given.body,
      views,
      part: { ...part, features, rollback: features.length },
      freeform: fails ? null : { faces: [{ ...NO_NET, edges: [edge] }], cuts: [] },
      freeformEdges: [{ edge: EDGE, default: 'G1', used, side: 1 }],
    },
  };
}

/** The choice of the continuity of the edge. */
function choice(): HTMLSelectElement {
  const list = screen.getByRole('combobox', { name: (name) => name.startsWith('1') });
  if (!(list instanceof HTMLSelectElement)) {
    throw new Error('the continuity is chosen from a list');
  }
  return list;
}

/** Chooses the continuity of the edge as a user does. */
function choose(condition: string): void {
  fireEvent.change(choice(), { target: { value: condition } });
}

/** What the page shows of a new Rebuild of the face, once its first net is shown. */
async function opened() {
  const { app } = renderShell({ answer: answered, languages: ['en'] });
  await waitFor(() => expect(app.store.getState().part?.features).not.toHaveLength(0));
  act(() => app.store.setState({ selection: [FACE] }));
  fireEvent.click(screen.getByRole('tab', { name: t('tab.surfaces') }));
  fireEvent.click(barCommand(t('freeform.rebuildFace')));
  await waitFor(() => expect(choice().value).toBe('G1'));
  /** The preview of the page, its parameters and the text of the tag of the edge. */
  const page = () => {
    const state = app.store.getState();
    if (state.mode.kind !== 'editFeature' || state.mode.draft.spec.type !== 'freeform') {
      throw new Error('the page of a Freeform is open');
    }
    const { preview, spec } = state.mode.draft;
    const look = edgeTags(state, spec)[0]?.look;
    return { preview, spec, tag: look?.kind === 'tag' ? look : null };
  };
  return page;
}

const missed = () => screen.queryByText((text) => text.startsWith('Misses G1'));

describe('the continuity of an edge', () => {
  it('can be changed back after the kernel could not build the net with it', async () => {
    const page = await opened();
    expect(missed()).not.toBeNull();
    choose('G2');
    await waitFor(() => expect(page().preview).toMatchObject({ status: 'shown', freeform: null }));
    expect(choice().value).toBe('G2');
    // Nothing of the net before is shown as if it were of this one.
    expect(missed()).toBeNull();
    expect(page().tag).toMatchObject({ warns: false, values: { condition: { key: 'meowNurbs.tag.G2' } } });
    choose('G1');
    await waitFor(() => expect(page().preview).toMatchObject({ freeform: { faces: [{ face: FACE }] } }));
    expect(choice().value).toBe('G1');
    expect(missed()).not.toBeNull();
  });

  it('can be changed back after the kernel refused the preview as a whole', async () => {
    const page = await opened();
    choose('G3');
    await waitFor(() => expect(page().preview.status).toBe('refused'));
    expect(choice().value).toBe('G3');
    expect(missed()).toBeNull();
    choose('G1');
    await waitFor(() => expect(page().preview).toMatchObject({ freeform: { faces: [{ face: FACE }] } }));
    expect(choice().value).toBe('G1');
  });
});
