// @vitest-environment jsdom
// The sketcher while its part is edited in the context of an assembly: an object of another component under the pointer
// is known by the name the kernel gives it and then taken like one of the part; the page lists the links to components,
// and breaks them.
import type { ScriptedAnswer } from '@purrametric/kernel-client/testing';
import type { Request, SketchDerivationView } from '@purrametric/protocol';
import { named } from '@purrametric/store';
import { act, cleanup, fireEvent, screen, waitFor, within } from '@testing-library/react';
import { afterEach, describe, expect, it } from 'vitest';

import {
  assemblyAnswer,
  assemblyDocument,
  BRACKET_EDGE,
  BRACKET_FACE,
  BRACKET_VERTEX,
} from '../../assembly/assembly.fixture';
import { barCommand, renderShell, ViewerDouble } from '../../components/shell.fixture';
import { type MessageKey, type MessageParams, translate } from '../../i18n/i18n';
import { lineBetween, pointerAt, pointOn, withSketch } from './sketch-shell.fixture';

afterEach(cleanup);

/** The component the part is edited as, and another one of the same part, the first placement drawn around it. */
const EDITED = 11;
const OTHER = 12;

/** The names the sketch knows the edge and the vertex of the component `OTHER` by. */
const KNOWN_EDGE = 800;
const KNOWN_VERTEX = 900;

/** A text in English, the language the tests render in. */
function t(key: MessageKey, params?: MessageParams): string {
  return translate('en', key, params);
}

/** What the kernel answers about the names of the objects of a component around. */
const SURROUNDINGS: ScriptedAnswer = {
  kind: 'ok',
  body: {
    type: 'sketchSurroundings',
    objects: [
      { object: BRACKET_FACE, known: 700 },
      { object: BRACKET_EDGE, known: KNOWN_EDGE },
      { object: BRACKET_VERTEX, known: KNOWN_VERTEX },
    ],
  },
};

/** An object of the component `OTHER` under the pointer, at (100, 0) of the sketch. */
function under(object: 'edge' | 'vertex', name: number): NonNullable<ViewerDouble['hit']> {
  return { kind: 'placement', placement: 0, object, name, point: [100, 0, 0], local: [0, 0, 0] };
}

/**
 * The shell with the part edited as the component `EDITED` and its sketch open, on a kernel that answers the
 * surroundings by `surroundings` and opens the sketch with `derivations`.
 */
async function sketchInContext(
  surroundings: ScriptedAnswer = SURROUNDINGS,
  derivations: readonly SketchDerivationView[] = [],
) {
  const opened = withSketch((sketch) => ({
    ...sketch,
    points: [...sketch.points, { ...pointOn(61, [5, 5]), derivation: 60 }],
    derivations: [...derivations],
  }));
  const viewer = new ViewerDouble();
  const answers = (request: Request): ScriptedAnswer => {
    const { type } = request.body;
    return type === 'sketchSurroundings'
      ? surroundings
      : type === 'assembly'
        ? assemblyAnswer(request)
        : opened(request);
  };
  const rendered = renderShell({ languages: ['en'], viewer, answer: answers });
  const { app } = rendered;
  await waitFor(() => expect(app.store.getState().part).not.toBeNull());
  await act(() => app.actions.newAssembly('Machine'));
  await act(() => app.actions.assemblyRequest({ type: 'editInContext', path: [EDITED], quality: null }));
  // The kernel double sends no faces; the view around has those of the fixture.
  act(() =>
    app.store.setState(({ assembly }) => ({
      assembly: assembly && { ...assembly, meshes: assemblyDocument().meshes },
    })),
  );
  const [sketch] = app.store.getState().part?.features ?? [];
  await act(() => app.actions.openSketch(sketch?.name ?? 0));
  await waitFor(() => expect(app.store.getState().sketch).not.toBeNull());
  const overlay = rendered.container.querySelector('canvas.overlay');
  if (!(overlay instanceof HTMLElement)) {
    throw new Error('the 3D view has an overlay');
  }
  return { ...rendered, viewer, overlay };
}

/** The operations of all edits of the sketch sent so far. */
function edits({ transport }: Awaited<ReturnType<typeof sketchInContext>>) {
  return transport.requestsOf('editSketch').flatMap(({ ops }) => ops);
}

describe('An object of another component under the pointer', () => {
  it('is asked for by name once, then hovered, selected and converted like one of the part', async () => {
    const shell = await sketchInContext();
    const { app, viewer, overlay, transport } = shell;
    expect(viewer.pickable).toEqual(expect.arrayContaining(['placement', 'placementEdge', 'placementVertex']));
    viewer.hit = under('edge', BRACKET_EDGE);
    fireEvent.pointerMove(overlay, pointerAt(100, 0));
    fireEvent.pointerMove(overlay, pointerAt(101, 0));
    await waitFor(() => expect(app.store.getState().hover).toBe(KNOWN_EDGE));
    expect(transport.requestsOf('sketchSurroundings')).toEqual([{ type: 'sketchSurroundings', path: [OTHER] }]);
    // The viewer is told the names, by which it emphasizes the object.
    expect(viewer.assemblies.at(-1)?.placements[0]?.known?.get(BRACKET_EDGE)).toBe(KNOWN_EDGE);
    fireEvent.pointerDown(overlay, pointerAt(100, 0));
    fireEvent.pointerUp(overlay, pointerAt(100, 0));
    expect(app.store.getState().selection).toEqual([KNOWN_EDGE]);
    const convert = barCommand(t('command.convertEntities'));
    await waitFor(() => expect(convert.hasAttribute('disabled')).toBe(false));
    fireEvent.click(convert);
    await waitFor(() =>
      expect(edits(shell)).toEqual([
        { type: 'derive', kind: { type: 'convert' }, sources: [KNOWN_EDGE], construction: false },
      ]),
    );
  });

  it('has a click that comes before its name wait for it, without a hover before', async () => {
    const shell = await sketchInContext({ kind: 'hold', answer: SURROUNDINGS });
    const { app, viewer, overlay, transport } = shell;
    viewer.hit = under('vertex', BRACKET_VERTEX);
    fireEvent.pointerDown(overlay, pointerAt(100, 0));
    fireEvent.pointerUp(overlay, pointerAt(100, 0));
    await waitFor(() => expect(transport.holding).toBe(true));
    expect(app.store.getState().selection).toEqual([]);
    act(() => transport.release());
    await waitFor(() => expect(app.store.getState().selection).toEqual([KNOWN_VERTEX]));
  });

  it('is nothing to take where the kernel names none of the component', async () => {
    const shell = await sketchInContext({ kind: 'failed', error: { type: 'badRequest', detail: 'none' } });
    const { app, viewer, overlay, transport } = shell;
    viewer.hit = under('vertex', BRACKET_VERTEX);
    fireEvent.pointerMove(overlay, pointerAt(100, 0));
    await waitFor(() => expect(transport.requestsOf('sketchSurroundings')).toHaveLength(1));
    fireEvent.pointerDown(overlay, pointerAt(100, 0));
    fireEvent.pointerUp(overlay, pointerAt(100, 0));
    await act(async () => {
      await Promise.resolve();
    });
    expect(app.store.getState().selection).toEqual([]);
    expect(app.store.getState().hover).toBeNull();
    expect(transport.requestsOf('sketchSurroundings')).toHaveLength(1);
  });
});

/** The derivation 60 of the sketch, which made the point 61, linked as `change` says. */
function derivation(change: Partial<SketchDerivationView>): SketchDerivationView {
  return { name: 60, kind: { type: 'convert' }, sources: [], construction: true, held: false, link: null, ...change };
}

describe('The links of the sketch to other components', () => {
  it('are listed without a selection with the component they follow, and broken there', async () => {
    const shell = await sketchInContext(SURROUNDINGS, [
      derivation({ sources: [KNOWN_VERTEX], link: { component: [OTHER], from: null } }),
    ]);
    const { app } = shell;
    const row = (await screen.findByText(t('sketch.link.follows', { component: 'Bracket<2>' }))).closest('li');
    if (row === null) {
      throw new Error('the list has a row per derivation');
    }
    fireEvent.pointerEnter(row);
    expect(app.store.getState().hover).toBe(60);
    fireEvent.click(within(row).getByRole('button', { name: t('sketch.link.break') }));
    await waitFor(() => expect(edits(shell)).toEqual([{ type: 'holdDerivation', derivation: named(60) }]));
    expect(app.store.getState().hover).toBeNull();
  });

  it('that lost their component say so with the reason, those of this sketch alone', async () => {
    const link = { component: [OTHER], from: null };
    const { app, container } = await sketchInContext(SURROUNDINGS, [derivation({ sources: [KNOWN_VERTEX], link })]);
    const lost = (name: number) => ({
      code: 'InContext.Lost.Reference.Lost',
      objects: [name, OTHER],
      numbers: [],
      position: null,
    });
    const alerts = () => container.querySelectorAll('.pm-error');
    expect(alerts()).toHaveLength(0);
    act(() =>
      app.store.setState(({ assembly }) => ({
        assembly: assembly && { ...assembly, view: { ...assembly.view, problems: [lost(60), lost(4711)] } },
      })),
    );
    expect(alerts()).toHaveLength(1);
    expect(alerts()[0]?.textContent).toContain(t('error.Reference.Lost'));
  });

  it('made from another place of the part say where they can be broken', async () => {
    await sketchInContext(SURROUNDINGS, [derivation({ held: true, link: { component: [OTHER], from: [16] } })]);
    const place = t('sketch.link.elsewhere', { place: 'Bracket (2, 1)' });
    const button = await screen.findByRole('button', { name: place });
    expect(button.hasAttribute('disabled')).toBe(true);
    const follows = t('sketch.link.followsFrom', { component: 'Bracket<2>', place: 'Bracket (2, 1)' });
    expect(screen.getByText(follows)).toBeTruthy();
  });

  it('say how far what is converted lies beside the plane, for its image and for a constraint on it', async () => {
    const converted = derivation({ sources: [4711], beside: [0.0373, 0.0373] });
    const constraint = {
      name: 62,
      constraint: { type: 'pointOnCurve', point: 61, curve: 1 },
      dimension: null,
    } as const;
    const { app } = await sketchInContext(SURROUNDINGS, [converted]);
    act(() =>
      app.store.setState(({ sketch }) => ({
        sketch: sketch && { ...sketch, constraints: [...sketch.constraints, constraint] },
      })),
    );
    // Shown with the digits every number is shown with.
    const text = t('sketch.beside', { distance: '0.037' });
    expect(screen.queryByText(text)).toBeNull();
    act(() => app.actions.select([62]));
    expect(await screen.findByText(text)).toBeTruthy();
    act(() => app.actions.select([]));
    expect(screen.queryByText(text)).toBeNull();
    act(() => app.actions.select([61]));
    expect(await screen.findByText(text)).toBeTruthy();
  });

  it('say it for a line that starts at a point of the image, and not for what holds its other end', async () => {
    const { app } = await sketchInContext(SURROUNDINGS, [derivation({ sources: [4711], beside: [0.0373, 0.0373] })]);
    const { points, entity } = lineBetween(63, [61, [5, 5]], [62, [5, 15]]);
    const upright = {
      name: 64,
      constraint: { type: 'perpendicular', curveA: 63, curveB: 1 },
      dimension: null,
    } as const;
    const held = { name: 65, constraint: { type: 'pointOnCurve', point: 62, curve: 1 }, dimension: null } as const;
    act(() =>
      app.store.setState(({ sketch }) => ({
        sketch: sketch && {
          ...sketch,
          points: [...sketch.points, ...points.slice(1)],
          entities: [...sketch.entities, { ...entity, polylines: [] }],
          constraints: [...sketch.constraints, upright, held],
        },
      })),
    );
    const text = t('sketch.beside', { distance: '0.037' });
    act(() => app.actions.select([63]));
    expect(await screen.findByText(text)).toBeTruthy();
    act(() => app.actions.select([]));
    expect(screen.queryByText(text)).toBeNull();
    act(() => app.actions.select([64]));
    expect(await screen.findByText(text)).toBeTruthy();
    act(() => app.actions.select([65]));
    expect(screen.queryByText(text)).toBeNull();
  });

  it('give the nearest and the farthest distance where they differ', async () => {
    const { app } = await sketchInContext(SURROUNDINGS, [derivation({ sources: [4711], beside: [0, 1.25] })]);
    act(() => app.actions.select([61]));
    expect(await screen.findByText(t('sketch.besideRange', { nearest: '0', farthest: '1.25' }))).toBeTruthy();
  });

  it('of an offset to curves of the sketch itself is broken from the selection as well', async () => {
    const offset = { kind: { type: 'offset', distance: 2 }, ownSources: [1000] } as const;
    const { app } = await sketchInContext(SURROUNDINGS, [
      derivation({ ...offset, ownSources: [...offset.ownSources], construction: false }),
    ]);
    act(() => app.actions.select([61]));
    expect(await screen.findByRole('button', { name: t('sketch.link.break') })).toBeTruthy();
    expect(screen.getByRole('button', { name: t('sketch.editOffset') })).toBeTruthy();
  });

  it('that are broken are listed only with their selection, as following nothing', async () => {
    const { app } = await sketchInContext(SURROUNDINGS, [derivation({ held: true })]);
    expect(screen.queryByText(t('sketch.derivations'))).toBeNull();
    act(() => app.actions.select([61]));
    expect(await screen.findByText(t('sketch.link.none'))).toBeTruthy();
    expect(screen.queryByRole('button', { name: t('sketch.link.break') })).toBeNull();
  });
});
