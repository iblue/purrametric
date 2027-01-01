// @vitest-environment jsdom
// The sketcher in the shell: what the pointer shows, what a click then sends, and the order in which clicks, answers of
// the kernel and other commands meet. The scripted kernel solves nothing; it answers with the sketch it was given.
import type { ScriptedAnswer } from '@purrametric/kernel-client/testing';
import type { DimensionCandidate, ReplyBody, Request, SketchEntityView, SketchView } from '@purrametric/protocol';
import { named } from '@purrametric/store';
import { cleanup, fireEvent, screen, waitFor } from '@testing-library/react';
import { afterEach, describe, expect, it } from 'vitest';

import { answer, barCommand } from '../../components/shell.fixture';
import { translate } from '../../i18n/i18n';
import { lineBetween, openSketchShell, pointerAt, pointOn, withSketch } from './sketch-shell.fixture';

afterEach(cleanup);

/** The origin of the test sketch. */
const ORIGIN = 50;

/** How the status line writes a position of the sketch. */
function coordinates(x: number, y: number): string {
  return translate('en', 'status.coordinates', { x, y });
}

/** Chooses a tool by its key. */
function press(key: string): void {
  fireEvent.keyDown(window, { key });
}

describe('What the pointer shows', () => {
  it('is what the click takes: beside the origin on its axis a free position with a tool, the origin to select', async () => {
    const { app, container, overlay } = await openSketchShell();
    const hover = () => app.store.getState().hover;
    const status = () => container.querySelector('.st-coords')?.textContent;
    fireEvent.pointerMove(overlay, pointerAt(20, 3));
    expect(hover()).toBe(ORIGIN);
    await waitFor(() => expect(status()).toBe(coordinates(20, 3)));
    press('c');
    fireEvent.pointerMove(overlay, pointerAt(20, 3));
    expect(hover()).toBeNull();
    // The position is on the axis, level with the origin.
    await waitFor(() => expect(status()).toBe(coordinates(20, 0)));
    fireEvent.pointerMove(overlay, pointerAt(3, 3));
    expect(hover()).toBe(ORIGIN);
    await waitFor(() => expect(status()).toBe(coordinates(0, 0)));
  });
});

/** The sketch of the test part as a 3D sketch when it opens. */
function inSpace(request: Request): ScriptedAnswer {
  return request.body.type === 'openSketch'
    ? {
        kind: 'ok',
        body: { type: 'sketch', sketch: { ...answerOfOpen(), space: 'spatial' }, views: [] },
      }
    : answer(request);
}

describe('Opening a sketch', () => {
  it('looks straight at the plane of a planar sketch and leaves the view of a 3D sketch where it is', async () => {
    const planar = await openSketchShell();
    expect(planar.viewer.calls).toContain('lookAt');
    cleanup();
    const spatial = await openSketchShell(inSpace);
    expect(spatial.viewer.calls).not.toContain('lookAt');
  });
});

describe('The status line', () => {
  it('gives the pointer in a plane by two coordinates and in space by three', async () => {
    const planar = await openSketchShell();
    fireEvent.pointerMove(planar.overlay, pointerAt(-60, 40));
    await waitFor(() => expect(planar.container.querySelector('.st-coords')?.textContent).toBe(coordinates(-60, 40)));
    cleanup();
    const spatial = await openSketchShell(inSpace);
    fireEvent.pointerMove(spatial.overlay, pointerAt(-60, 40));
    await waitFor(() =>
      expect(spatial.container.querySelector('.st-coords')?.textContent).toBe(
        translate('en', 'status.coordinatesInSpace', { x: -60, y: 40, z: 0 }),
      ),
    );
  });
});

/** The test kernel with the first segment in the open sketch, which lies in `space`; a drag changes nothing. */
function withFirst(space: SketchView['space']) {
  const { points, ...opened } = answerOfOpen();
  const sketch: SketchView = { ...opened, space, points: [...points, ...FIRST.points], entities: [FIRST.entity] };
  return (request: Request): ScriptedAnswer =>
    request.body.type === 'openSketch' || request.body.type === 'dragSketch'
      ? { kind: 'ok', body: { type: 'sketch', sketch, views: [] } }
      : answer(request);
}

describe('A drag', () => {
  it('goes to a place in a plane, and in space along the line of sight', async () => {
    // The start of the first segment, away from every axis through it.
    const [on, to] = [pointerAt(-60, 40), pointerAt(-35, 75)];
    const dragged = async ({ overlay, transport }: Awaited<ReturnType<typeof openSketchShell>>) => {
      fireEvent.pointerMove(overlay, on);
      fireEvent.pointerDown(overlay, on);
      fireEvent.pointerMove(overlay, to);
      await waitFor(() => expect(transport.requestsOf('dragSketch')).toHaveLength(1));
      return transport.requestsOf('dragSketch')[0];
    };
    const drag = { type: 'dragSketch', point: 61, target: [-35, 75, 0] };
    expect(await dragged(await openSketchShell(withFirst('planar')))).toEqual({ ...drag, sight: null });
    cleanup();
    const spatial = await openSketchShell(withFirst('spatial'));
    expect(await dragged(spatial)).toEqual({ ...drag, sight: spatial.viewer.viewDirection() });
  });
});

describe('A tool chosen by its key while the pointer rests', () => {
  it('shows at once what its first click takes there', async () => {
    const { container, overlay } = await openSketchShell();
    const status = () => container.querySelector('.st-coords')?.textContent;
    fireEvent.pointerMove(overlay, pointerAt(3, 3));
    await waitFor(() => expect(status()).toBe(coordinates(3, 3)));
    press('p');
    await waitFor(() => expect(status()).toBe(coordinates(0, 0)));
  });
});

/**
 * Two lines that meet in the point 62 at (−20, 40), or are cut back from it: the level one ends at the point `level`,
 * the upright one begins at `upright`.
 */
function cornerOfTwo(level: 62 | 65, upright: 62 | 66): Pick<SketchView, 'points' | 'entities'> {
  const along = lineBetween(60, [61, [-60, 40]], [level, [level === 62 ? -20 : -26, 40]]);
  const up = lineBetween(63, [upright, [-20, upright === 62 ? 40 : 46]], [64, [-20, 90]]);
  const others = [...along.points, ...up.points].filter(({ name }) => name !== 62);
  return { points: [pointOn(62, [-20, 40]), ...others], entities: [along.entity, up.entity] };
}

describe('A corner the pointer comes back to', () => {
  it('is cut in the preview again where the pointer was there before the last preview ended', async () => {
    // The preview cuts the lines back until the kernel answers that it ended.
    const whole = { ...answerOfOpen(), ...cornerOfTwo(62, 62) };
    const cut = { ...answerOfOpen(), ...cornerOfTwo(65, 66) };
    const opened = await slowSketch((request) => {
      const { type } = request.body;
      if (type === 'previewSketch') {
        return { kind: 'ok', body: { type: 'sketch', sketch: cut, views: [] } };
      }
      return type === 'endSketchPreview'
        ? held({ type: 'sketch', sketch: whole, views: [] })
        : withSketch((sketch) => ({ ...sketch, ...cornerOfTwo(62, 62) }))(request);
    });
    const { app, transport, overlay, release } = opened;
    const shown = () => app.store.getState().sketch?.entities[0]?.geometry;
    chooseTool('chamfer');
    fireEvent.pointerMove(overlay, pointerAt(-20, 40));
    await waitFor(() => expect(shown()).toMatchObject({ end: 65 }));
    fireEvent.pointerMove(overlay, pointerAt(100, -60));
    fireEvent.pointerMove(overlay, pointerAt(-20, 40));
    expect(transport.requestsOf('previewSketch')).toHaveLength(1);
    await release();
    await waitFor(() => expect(transport.requestsOf('previewSketch')).toHaveLength(2));
    await waitFor(() => expect(shown()).toMatchObject({ end: 65 }));
  });
});

describe('A modifier pressed while the pointer rests', () => {
  it('changes what the pointer shows as the click takes it: Ctrl a free position, released the snap again', async () => {
    const { app, overlay, transport } = await openSketchShell();
    const hover = () => app.store.getState().hover;
    press('p');
    fireEvent.pointerMove(overlay, pointerAt(3, 3));
    expect(hover()).toBe(ORIGIN);
    fireEvent.keyDown(window, { key: 'Control', ctrlKey: true });
    expect(hover()).toBeNull();
    fireEvent.keyUp(window, { key: 'Control' });
    expect(hover()).toBe(ORIGIN);
    // Off the view there is nothing to show.
    fireEvent.pointerLeave(overlay);
    fireEvent.keyDown(window, { key: 'Control', ctrlKey: true });
    expect(hover()).toBeNull();
    expect(transport.requestsOf('editSketch')).toEqual([]);
  });
});

/** A line from (−60, 40) to (−20, 40) as the kernel has it after the first segment of a chain clicked there. */
const FIRST = lineBetween(60, [61, [-60, 40]], [62, [-20, 40]]);

/**
 * The test kernel, whose edits, undos and measurements of dimensions wait until the test releases their answers: after
 * the n-th change the sketch is `edits[n]`, by default with the first segment; after an undo it is as `opened`. A
 * preview shows the sketch as it is.
 */
function slowly(edits: readonly Partial<SketchView>[] = [], opened: SketchView = answerOfOpen()) {
  const first = { points: [...opened.points, ...FIRST.points], entities: [FIRST.entity] };
  let revision = 0;
  let sketch = opened;
  return (request: Request): ScriptedAnswer => {
    const { type } = request.body;
    if (type === 'dimensionCandidates') {
      return held({ type, candidates: [LENGTH] });
    }
    if (type === 'previewSketch' || type === 'endSketchPreview') {
      return { kind: 'ok', body: { type: 'sketch', sketch, views: [] } };
    }
    if (type !== 'editSketch' && type !== 'undoSketch') {
      return answer(request);
    }
    const edited = edits[revision] ?? { ...first, created: [[61], [62], [60]] };
    revision += 1;
    const change = type === 'editSketch' ? { canUndo: true, ...edited } : {};
    sketch = { ...opened, ...change, revision };
    return held({ type: 'sketch', sketch, views: [] });
  };
}

/** An answer of the kernel that waits until the test releases it. */
function held(body: ReplyBody): ScriptedAnswer {
  return { kind: 'hold', answer: { kind: 'ok', body } };
}

/** The sketch of the test part as it opens. */
function answerOfOpen(): SketchView {
  const answered = answer({ id: 0, body: { type: 'openSketch', feature: 10, quality: null } });
  if (answered.kind !== 'ok' || answered.body.type !== 'sketch') {
    throw new Error('the test kernel opens the sketch');
  }
  return answered.body.sketch;
}

/** The length of the first segment as the kernel offers it. */
const LENGTH = {
  constraint: { type: 'pointPointDistance', a: named(61), b: named(62), value: 40 },
  dimension: {
    value: 40,
    geometry: { type: 'linear', a: [-60, 40, 0], b: [-20, 40, 0], axis: null },
    anchor: [-40, 40, 0],
    label: null,
    expression: null,
  },
} satisfies DimensionCandidate;

/** The button that ends the sketch, the first of those the shell shows. */
function finishButton(): HTMLElement {
  const [button] = screen.getAllByRole('button', { name: new RegExp(translate('en', 'command.finishSketch'), 'u') });
  if (button === undefined) {
    throw new Error('an open sketch can be ended');
  }
  return button;
}

/** Opens the sketch on the slow kernel; `click` clicks at a position, `release` lets the kernel answer. */
function slow(edits: readonly Partial<SketchView>[] = []) {
  return slowSketch(slowly(edits));
}

/** Opens the sketch on a kernel whose `answers` wait until they are released, as `slow` does. */
async function slowSketch(answers: (request: Request) => ScriptedAnswer) {
  const opened = await openSketchShell(answers);
  const click = (x: number, y: number) => {
    fireEvent.pointerMove(opened.overlay, pointerAt(x, y));
    fireEvent.pointerDown(opened.overlay, pointerAt(x, y));
    fireEvent.pointerUp(opened.overlay, pointerAt(x, y));
  };
  const release = async () => {
    await waitFor(() => expect(opened.transport.holding).toBe(true));
    opened.transport.release();
  };
  const batches = () => opened.transport.requestsOf('editSketch').map(({ ops }) => ops);
  return { ...opened, click, release, batches };
}

/** Chooses a tool of the sketch by its button. */
function chooseTool(tool: 'chamfer' | 'line' | 'mirror' | 'spline'): void {
  fireEvent.click(barCommand(translate('en', `tool.${tool}`)));
}

/** A line of a sketch before the open one, to mirror at and to repeat along. */
const AXIS = 900;

/** A point entity on the point `on`, as the kernel sends it. */
function pointEntity(name: number, on: number): SketchEntityView {
  return { ...FIRST.entity, name, geometry: { type: 'point', point: on } };
}

/** Undoes by the keyboard. */
function undo(): void {
  fireEvent.keyDown(window, { key: 'z', ctrlKey: true });
}

/** Has the slow kernel at work until its answer is released: it undoes something else. */
function occupy(): void {
  undo();
}

/**
 * The sketch on the slow kernel with the free point entities 71 on the point 70 at (30, 90) and 75 on the point 74 at
 * (30, 120), which an edit answers with the image 73 of the first; `clickAxis` clicks the line `AXIS` of an earlier
 * sketch.
 */
async function withTwoPoints() {
  const points = [...answerOfOpen().points, pointOn(70, [30, 90]), pointOn(74, [30, 120])];
  const before = { points, entities: [pointEntity(71, 70), pointEntity(75, 74)], canUndo: true };
  const imaged = {
    points: [...points, pointOn(72, [90, 90])],
    entities: [...before.entities, pointEntity(73, 72)],
    created: [[73, 72]],
  };
  // The second is the edit after an undo.
  const answers = slowly([imaged, imaged], { ...answerOfOpen(), ...before });
  const withPoint = withSketch(
    (sketch) => ({ ...sketch, ...before }),
    (view) => ({
      ...view,
      sketches: [
        {
          feature: 899,
          frame: answerOfOpen().frame,
          curves: [{ entity: AXIS, curve: 'line', polylines: [], middle: null }],
          regions: [],
          points: [],
          regionGaps: [],
          pieces: [],
        },
      ],
    }),
  );
  const opened = await slowSketch((request) =>
    request.body.type === 'openSketch' ? withPoint(request) : answers(request),
  );
  const clickAxis = () => {
    opened.viewer.hit = { kind: 'sketchCurve', name: AXIS, point: [60, 0, 0] };
    opened.click(60, 0);
  };
  return { ...opened, clickAxis };
}

/** The sketch of `withTwoPoints` with the mirror tool chosen while `selected` is selected. */
async function mirroring(...selected: readonly number[]) {
  const opened = await withTwoPoints();
  opened.app.actions.select(selected);
  chooseTool('mirror');
  return opened;
}

/** The operation that mirrors the point entity 71 at `AXIS`. */
const MIRRORED = [{ type: 'mirror', entities: [named(71)], line: named(AXIS) }];

describe('The mirror tool on a kernel slower than the clicks', () => {
  it('takes the entity, Enter and the line in the order they came', async () => {
    const { click, clickAxis, release, batches, transport } = await mirroring();
    occupy();
    click(30, 90);
    press('Enter');
    clickAxis();
    expect(batches()).toEqual([]);
    expect(transport.requestsOf('undoSketch')).toHaveLength(1);
    await release();
    await waitFor(() => expect(batches()).toEqual([MIRRORED]));
  });

  it('mirrors with a click made before its page went back to the entities', async () => {
    const { clickAxis, release, batches } = await mirroring(71);
    occupy();
    clickAxis();
    fireEvent.click(screen.getByRole('button', { name: translate('en', 'sketch.mirrorPick.sources') }));
    await release();
    await waitFor(() => expect(batches()).toEqual([MIRRORED]));
  });

  it('leaves the images selected after a double click on the line', async () => {
    const { app, clickAxis, release, batches } = await mirroring(71);
    clickAxis();
    clickAxis();
    await release();
    await screen.findAllByText(translate('en', 'hint.tool.select'));
    expect(app.store.getState().selection).toEqual([73]);
    expect(batches()).toEqual([MIRRORED]);
  });
});

/** Has a box of the page of a pattern take the clicks. */
function activate(label: 'sketch.pattern.entities' | 'pattern.direction'): void {
  fireEvent.click(screen.getByRole('listbox', { name: translate('en', label) }));
}

/** The sketch of `withTwoPoints` with the page of a new linear pattern of the point entity 71 open. */
async function repeating() {
  const opened = await withTwoPoints();
  opened.app.actions.select([71]);
  fireEvent.click(barCommand(translate('en', 'token.LinearPattern')));
  await screen.findByText(translate('en', 'pattern.seedSection'));
  /** Presses a button of the page of the pattern. */
  const pressOn = (button: '.pm-ok' | '.pm-cancel') => {
    const found = opened.container.querySelector(button);
    if (!found) {
      throw new Error('the page has its buttons');
    }
    fireEvent.click(found);
  };
  return { ...opened, pressOn };
}

/** The operation that repeats the entities named along `along`, `count` of them. */
function repeated(names: readonly number[], along: number | null, count: number) {
  return {
    type: 'addPattern',
    seeds: names.map((name) => named(name)),
    layout: { type: 'linear', first: { step: { along: along && named(along) }, count }, second: null },
  };
}

describe('The page of a pattern on a kernel slower than the user', () => {
  it('takes every click with the box that was active when it was made, and a number typed meanwhile', async () => {
    const { click, clickAxis, release, transport } = await repeating();
    activate('sketch.pattern.entities');
    occupy();
    click(30, 120);
    activate('pattern.direction');
    clickAxis();
    fireEvent.change(screen.getByRole('textbox', { name: translate('en', 'pattern.count') }), {
      target: { value: '7' },
    });
    await release();
    await waitFor(() =>
      expect(transport.requestsOf('previewSketch').at(-1)?.ops).toMatchObject([repeated([71, 75], AXIS, 7)]),
    );
  });

  it('makes the pattern by an OK before another tool was chosen, which stays', async () => {
    const { pressOn, release, batches } = await repeating();
    occupy();
    pressOn('.pm-ok');
    chooseTool('line');
    expect(screen.queryByText(translate('en', 'pattern.seedSection'))).toBeNull();
    await release();
    await waitFor(() => expect(batches()).toMatchObject([[repeated([71], null, 2)]]));
    await release();
    await waitFor(() => expect(barCommand(translate('en', 'tool.line')).className).toContain('active'));
    expect(screen.queryByText(translate('en', 'pattern.seedSection'))).toBeNull();
  });

  it('gives what it repeats to the other pattern chosen instead', async () => {
    const { transport } = await repeating();
    fireEvent.click(barCommand(translate('en', 'token.CircularPattern')));
    await waitFor(() =>
      expect(transport.requestsOf('previewSketch').at(-1)?.ops).toMatchObject([
        { type: 'addPattern', seeds: [named(71)], layout: { type: 'circular' } },
      ]),
    );
  });

  it('leaves the selection to the click between its OK and the next tool', async () => {
    const { click, pressOn, release, transport, batches } = await repeating();
    occupy();
    pressOn('.pm-ok');
    click(30, 120);
    fireEvent.click(barCommand(translate('en', 'token.CircularPattern')));
    await release();
    await waitFor(() => expect(batches()).toHaveLength(1));
    await release();
    await waitFor(() =>
      expect(transport.requestsOf('previewSketch').at(-1)?.ops).toMatchObject([
        { type: 'addPattern', seeds: [named(75)], layout: { type: 'circular' } },
      ]),
    );
  });

  it('drops the pattern by Cancel, and the click that repeats nothing selects', async () => {
    const { app, click, pressOn, release, batches } = await repeating();
    occupy();
    pressOn('.pm-cancel');
    click(30, 120);
    await release();
    await waitFor(() => expect(app.store.getState().selection).toEqual([74]));
    expect(batches()).toEqual([]);
  });
});

describe('Clicks faster than the kernel', () => {
  it('find the sketch as the clicks before them left it: a corner drawn a moment ago closes the outline', async () => {
    const corner = lineBetween(63, [62, [-20, 40]], [64, [-20, 90]]);
    const two = {
      points: [...answerOfOpen().points, ...FIRST.points, pointOn(64, [-20, 90])],
      entities: [FIRST.entity, corner.entity],
      created: [[64], [63]],
    };
    const { click, release, batches } = await slow([
      { ...two, points: two.points.slice(0, -1), entities: [FIRST.entity], created: [[61], [62], [60]] },
      two,
    ]);
    press('l');
    click(-60, 40);
    click(-20, 40);
    // Nothing of these is there yet: the end of the first segment, and the start of the outline they close at.
    click(-20, 90);
    click(-59, 41);
    await release();
    await waitFor(() => expect(batches()).toHaveLength(2));
    await release();
    await waitFor(() => expect(batches()).toHaveLength(3));
    expect(batches()[1]).toContainEqual(
      expect.objectContaining({
        type: 'addEntity',
        geometry: { type: 'line', start: named(62), end: { type: 'created', op: 0, index: 0 } },
      }),
    );
    // From the corner to the start: on the point itself, with no relation of the segment that was drawn before.
    expect(batches()[2]).toEqual([
      { type: 'addEntity', geometry: { type: 'line', start: named(64), end: named(61) }, construction: false },
    ]);
  });

  it('stay with the tool they were made with when another one is chosen', async () => {
    const { click, release, batches, app } = await slow();
    press('l');
    click(-60, 40);
    click(-20, 40);
    click(-20, 90);
    press('c');
    click(50, 50);
    await release();
    await waitFor(() => expect(batches()).toHaveLength(2));
    expect(batches()[1]?.map(({ type }) => type)).toContain('addEntity');
    await release();
    await waitFor(() => expect(app.store.getState().sketchChanges).toBe(0));
    click(70, 50);
    await waitFor(() => expect(batches()).toHaveLength(3));
    expect(batches()[2]?.at(-1)).toMatchObject({ type: 'addShape', shape: { type: 'circle' } });
  });

  it('place a dimension whose picks are still being measured', async () => {
    const { click, release, batches } = await slow();
    press('l');
    click(-60, 40);
    click(-20, 40);
    await release();
    press('d');
    click(-60, 40);
    click(-20, 40);
    click(-40, 70);
    // One point, then both of them.
    await release();
    await release();
    await waitFor(() => expect(batches()).toHaveLength(2));
    expect(batches()[1]?.map(({ type }) => type)).toEqual(['addConstraint', 'setLabel']);
  });

  it('place the dimension of what was selected when its tool was chosen', async () => {
    const { app, click, release, batches } = await slow();
    press('l');
    click(-60, 40);
    click(-20, 40);
    press('Escape');
    press('Escape');
    await release();
    await waitFor(() => expect(app.store.getState().sketch?.entities).toHaveLength(1));
    app.actions.select([60]);
    press('d');
    click(-40, 70);
    await release();
    await waitFor(() => expect(batches()).toHaveLength(2));
    expect(batches()[1]?.map(({ type }) => type)).toEqual(['addConstraint', 'setLabel']);
    expect(app.store.getState().selection).toEqual([]);
  });

  it('come before every command that follows them, and after every one before them', async () => {
    const { app, transport, click, release, batches } = await slow();
    press('l');
    click(-60, 40);
    click(-20, 40);
    await release();
    await waitFor(() => expect(app.store.getState().sketch?.canUndo).toBe(true));
    click(-20, 90);
    fireEvent.keyDown(window, { key: 'z', ctrlKey: true });
    click(30, 90);
    // The second segment, the undo that takes it back, and the segment clicked after the undo.
    await release();
    await waitFor(() => expect(transport.requestsOf('undoSketch')).toHaveLength(1));
    expect(batches()).toHaveLength(2);
    await release();
    await waitFor(() => expect(batches()).toHaveLength(3));
    expect(transport.requestsOf('undoSketch')).toHaveLength(1);
  });

  it('select what Delete then deletes, though nothing was selected when its key was pressed', async () => {
    const { app, click, release, batches } = await slow([
      {
        points: [...answerOfOpen().points, ...FIRST.points, pointOn(65, [30, 90])],
        entities: [FIRST.entity],
        created: [[61], [62], [60]],
      },
    ]);
    press('l');
    click(-60, 40);
    click(-20, 40);
    press('Escape');
    press('Escape');
    click(30, 90);
    press('Delete');
    expect(app.store.getState().selection).toEqual([]);
    await release();
    await waitFor(() => expect(batches()).toHaveLength(2));
    expect(batches()[1]).toEqual([{ type: 'removePoint', point: named(65) }]);
  });

  it('draw with the settings they were made with, whatever is set while they wait', async () => {
    const { click, release, batches } = await slow();
    press('l');
    click(-60, 40);
    click(-20, 40);
    click(-20, 90);
    fireEvent.click(screen.getByRole('checkbox', { name: translate('en', 'command.construction') }));
    await release();
    await waitFor(() => expect(batches()).toHaveLength(2));
    await release();
    click(30, 90);
    await waitFor(() => expect(batches()).toHaveLength(3));
    const construction = batches().map((ops) =>
      ops.flatMap((op) => (op.type === 'addEntity' ? [op.construction] : [])),
    );
    expect(construction).toEqual([[false], [false], [true]]);
  });

  it('draw with what a key set before them, though it was pressed while others waited', async () => {
    const { click, release, batches } = await slow();
    press('l');
    click(-60, 40);
    click(-20, 40);
    press('g');
    click(-20, 90);
    press('g');
    click(30, 90);
    await release();
    await waitFor(() => expect(batches()).toHaveLength(2));
    await release();
    await waitFor(() => expect(batches()).toHaveLength(3));
    expect(batches().map((ops) => ops.flatMap((op) => (op.type === 'addEntity' ? [op.construction] : [])))).toEqual([
      [false],
      [true],
      [false],
    ]);
  });

  it('cut a corner drawn a moment ago by the numbers of their moment', async () => {
    const up = lineBetween(63, [62, [-20, 40]], [64, [-20, 90]]);
    const { click, release, batches } = await slow([
      {
        points: [...answerOfOpen().points, ...FIRST.points, pointOn(64, [-20, 90])],
        entities: [FIRST.entity, up.entity],
        created: [[61], [62], [60]],
      },
    ]);
    press('l');
    click(-60, 40);
    click(-20, 40);
    chooseTool('chamfer');
    click(-20, 40);
    const distance = screen.getByRole('textbox', { name: translate('en', 'chamfer.width') });
    fireEvent.change(distance, { target: { value: '7' } });
    fireEvent.keyDown(distance, { key: 'Enter' });
    await release();
    await waitFor(() => expect(batches()).toHaveLength(2));
    expect(batches()[1]).toEqual([
      expect.objectContaining({ type: 'chamfer', corner: named(62), size: { type: 'equal', distance: 2 } }),
    ]);
  });

  it('let a command that follows the end of the sketch run once it closed', async () => {
    const { app, transport } = await slow();
    fireEvent.click(finishButton());
    fireEvent.keyDown(window, { key: 's', ctrlKey: true });
    expect(transport.requestsOf('savePart')).toEqual([]);
    await waitFor(() => expect(transport.requestsOf('savePart')).toHaveLength(1));
    expect(app.store.getState().mode.kind).toBe('model');
  });

  it('come before an undo and the end of the sketch that follow them', async () => {
    const second = lineBetween(63, [62, [-20, 40]], [64, [-20, 90]]);
    const { app, transport, click, release, batches } = await slow([
      {
        points: [...answerOfOpen().points, ...FIRST.points],
        entities: [FIRST.entity],
        created: [[61], [62], [60]],
        canUndo: true,
      },
      {
        points: [...answerOfOpen().points, ...FIRST.points, pointOn(64, [-20, 90])],
        entities: [FIRST.entity, second.entity],
        created: [[64], [63]],
        canUndo: true,
      },
    ]);
    press('l');
    click(-60, 40);
    click(-20, 40);
    await release();
    await waitFor(() => expect(app.store.getState().sketch?.canUndo).toBe(true));
    click(-20, 90);
    click(-70, 90);
    fireEvent.keyDown(window, { key: 'z', ctrlKey: true });
    fireEvent.click(finishButton());
    expect(transport.requestsOf('undoSketch')).toEqual([]);
    await release();
    await waitFor(() => expect(batches()).toHaveLength(3));
    expect(transport.requestsOf('undoSketch')).toEqual([]);
    await release();
    await waitFor(() => expect(transport.requestsOf('undoSketch')).toHaveLength(1));
    await release();
    await waitFor(() => expect(transport.requestsOf('finishSketch')).toHaveLength(1));
  });

  it('are taken back by an undo one by one before anything of the sketch', async () => {
    const { app, transport, click, release, batches } = await slow([
      {
        points: [...answerOfOpen().points, ...FIRST.points],
        entities: [FIRST.entity],
        created: [[61], [62], [60]],
        canUndo: true,
      },
    ]);
    press('l');
    click(-60, 40);
    click(-20, 40);
    await release();
    await waitFor(() => expect(app.store.getState().sketch?.canUndo).toBe(true));
    chooseTool('spline');
    click(-60, 80);
    click(-30, 90);
    click(20, 60);
    undo();
    expect(transport.requestsOf('undoSketch')).toEqual([]);
    press('Enter');
    await waitFor(() => expect(batches()).toHaveLength(2));
    expect(batches()[1]?.filter(({ type }) => type === 'addPoint')).toEqual([
      { type: 'addPoint', position: [-60, 80, 0] },
      { type: 'addPoint', position: [-30, 90, 0] },
    ]);
    await release();
    await waitFor(() => expect(app.store.getState().sketchChanges).toBe(0));
    // With no click left it is the last step of the sketch that goes.
    undo();
    await waitFor(() => expect(transport.requestsOf('undoSketch')).toHaveLength(1));
    await release();
  });

  it('go on from the last end that is left after an undo', async () => {
    const { app, click, release, batches } = await slow();
    press('l');
    click(-60, 40);
    click(-20, 40);
    await release();
    await waitFor(() => expect(app.store.getState().sketch?.entities).toHaveLength(1));
    void app.actions.undoSketch();
    click(30, 90);
    expect(batches()).toHaveLength(1);
    await release();
    await waitFor(() => expect(batches()).toHaveLength(2));
    // The first segment is gone: the chain starts at its start again.
    expect(batches()[1]?.slice(0, 2)).toEqual([
      { type: 'addPoint', position: [-60, 40, 0] },
      { type: 'addPoint', position: [30, 90, 0] },
    ]);
  });
});
