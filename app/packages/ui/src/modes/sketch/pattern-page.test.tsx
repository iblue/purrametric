// @vitest-environment jsdom
// The page of a pattern of the sketch in the shell: what it lists and sets, what the kernel then previews, and what OK,
// Cancel, the markers in the view and the other commands do. The scripted kernel solves nothing.
import type { ScriptedAnswer } from '@purrametric/kernel-client/testing';
import type { Request, SketchOp, SketchPatternView, SketchView } from '@purrametric/protocol';
import { named } from '@purrametric/store';
import { act, cleanup, fireEvent, screen, waitFor } from '@testing-library/react';
import { afterEach, describe, expect, it } from 'vitest';

import { answer, barCommand } from '../../components/shell.fixture';
import { type MessageKey, translate } from '../../i18n/i18n';
import { distanceBetween, lineBetween, openSketchShell, pointerAt, withSketch } from './sketch-shell.fixture';

afterEach(cleanup);

/** A text in English, the language the tests render in. */
function t(key: MessageKey): string {
  return translate('en', key);
}

/** The line of the opened sketch from (100, 40) to (100, 80). */
const LINE = lineBetween(60, [61, [100, 40]], [62, [100, 80]]);

/** Its image 30 along x, the instance of a pattern, and the step of the pattern with its dimension. */
const IMAGE = lineBetween(70, [71, [130, 40]], [72, [130, 80]]);
const STEP = lineBetween(75, [61, [100, 40]], [71, [130, 40]]);
const DIMENSION = distanceBetween(76, [61, 100], [71, 130], 10);

/** The pattern of the line: two instances, the last one skipped. */
const PATTERN: SketchPatternView = {
  name: 80,
  seeds: [60],
  layout: {
    type: 'linear',
    first: { step: { entity: 75, dimension: 76, spacing: 'step' }, count: 3 },
    second: null,
  },
  expressions: { first: null, second: null, distance: null },
  skipped: [{ first: 3, second: 1 }],
  instances: [
    { index: { first: 2, second: 1 }, position: [130, 40, 0] },
    { index: { first: 3, second: 1 }, position: [160, 40, 0] },
  ],
};

/** The sketch with the line. */
function drawn(sketch: SketchView): SketchView {
  return { ...sketch, points: [...sketch.points, ...LINE.points], entities: [LINE.entity] };
}

/** The sketch with the line and its pattern. */
function repeated(sketch: SketchView): SketchView {
  const of = (name: number) => ({ pattern: PATTERN.name, of: name, index: { first: 2, second: 1 } });
  return {
    ...sketch,
    points: [...sketch.points, ...LINE.points, ...IMAGE.points.map((point, i) => ({ ...point, instance: of(61 + i) }))],
    entities: [LINE.entity, { ...IMAGE.entity, instance: of(60) }, { ...STEP.entity, construction: true }],
    constraints: [DIMENSION],
    patterns: [PATTERN],
  };
}

/** The sketch with the line and its pattern, whose number of instances follows a variable. */
function driven(sketch: SketchView): SketchView {
  return {
    ...repeated(sketch),
    patterns: [{ ...PATTERN, expressions: { first: 'rows', second: null, distance: null } }],
  };
}

/**
 * The test kernel that opens the sketch with the line and previews every pattern as the one above, new in the sketch,
 * or refuses it while `refuses` says so.
 */
function previewing(refuses: (ops: readonly SketchOp[]) => boolean = () => false) {
  const open = withSketch(drawn);
  return (request: Request): ScriptedAnswer => {
    if (request.body.type !== 'previewSketch') {
      return open(request);
    }
    if (refuses(request.body.ops)) {
      const error = { code: 'Sketch.InstanceCount', objects: [], numbers: [2000, 1000], position: null };
      return { kind: 'failed', error: { type: 'sketch', error } };
    }
    const answered = answer(request);
    return answered.kind === 'ok' && answered.body.type === 'sketch'
      ? {
          ...answered,
          body: {
            ...answered.body,
            sketch: { ...repeated(answered.body.sketch), previewed: [70, 71, 72, 75, 76, 80] },
          },
        }
      : answered;
  };
}

/** The field of a number on the page. */
function field(label: MessageKey): HTMLElement {
  return screen.getByRole('textbox', { name: t(label) });
}

/** The OK button of the page. */
function ok(container: HTMLElement): HTMLButtonElement {
  const button = container.querySelector('.pm-ok');
  if (!(button instanceof HTMLButtonElement)) {
    throw new Error('the page has an OK button');
  }
  return button;
}

/** Opens the sketch and the page of a new linear pattern of its line. */
async function newPage(kernel = previewing()) {
  const shell = await openSketchShell(kernel);
  await act(async () => shell.app.actions.select([60]));
  fireEvent.click(barCommand(t('token.LinearPattern')));
  await screen.findByText(t('pattern.seedSection'));
  const previews = () => shell.transport.requestsOf('previewSketch').map(({ ops }) => ops[0]);
  await waitFor(() => expect(previews()).toHaveLength(1));
  return { ...shell, previews };
}

/** What the test kernel evaluates: the variable of 5 rows, and a number that needs none. */
const VALUES: Readonly<Record<string, { readonly value: number; readonly namesVariable: boolean }>> = {
  '=rows': { value: 5, namesVariable: true },
  '=2 * 3': { value: 6, namesVariable: false },
};

/** The test kernel `inner` whose sketch has the line drawn, so that a click finds it. */
function seeing(inner: (request: Request) => ScriptedAnswer) {
  return (request: Request): ScriptedAnswer => {
    const answered = inner(request);
    if (answered.kind !== 'ok' || answered.body.type !== 'sketch') {
      return answered;
    }
    const before = answered.buffers ?? new Uint8Array();
    const ends = new Float32Array(LINE.points.flatMap(({ position }) => position));
    const buffers = new Uint8Array(before.length + ends.byteLength);
    buffers.set(before);
    buffers.set(new Uint8Array(ends.buffer), before.length);
    const polylines = [{ $buffer: 'f32' as const, offset: before.length, len: ends.length }];
    const { sketch } = answered.body;
    const entities = sketch.entities.map((entity) =>
      entity.name === LINE.entity.name ? { ...entity, polylines } : entity,
    );
    return { ...answered, buffers, body: { ...answered.body, sketch: { ...sketch, entities } } };
  };
}

/** The test kernel `inner` that also evaluates the expressions of `VALUES`. */
function evaluating(inner: (request: Request) => ScriptedAnswer) {
  return (request: Request): ScriptedAnswer => {
    const found = request.body.type === 'evaluate' ? VALUES[request.body.text] : undefined;
    return found === undefined
      ? inner(request)
      : {
          kind: 'ok',
          body: {
            type: 'evaluated',
            result: { type: 'value', value: found.value, quantity: 'plain' },
            namesVariable: found.namesVariable,
          },
        };
  };
}

/** Whether a batch asks for a row of 900. */
function tooMany(ops: readonly SketchOp[]): boolean {
  return ops.some((op) => op.type === 'addPattern' && op.layout.type === 'linear' && op.layout.first.count === 900);
}

describe('the page of a new pattern', () => {
  it('previews what it describes without the pointer, and OK makes what was previewed last', async () => {
    const { app, container, transport, previews } = await newPage();
    expect(container.querySelector('.pm-title')?.textContent).toBe(t('token.LinearPattern'));
    // What is repeated is on the page, no longer selected for other commands.
    expect(app.store.getState().selection).toEqual([]);
    expect(previews()[0]).toMatchObject({ type: 'addPattern', seeds: [named(60)], layout: { first: { count: 2 } } });
    fireEvent.change(field('pattern.count'), { target: { value: '3' } });
    fireEvent.change(field('sketch.pattern.distance'), { target: { value: '30' } });
    await waitFor(() =>
      expect(previews().at(-1)).toMatchObject({ layout: { first: { count: 3, step: { distance: 30 } } } }),
    );
    const last = previews().at(-1);
    fireEvent.click(ok(container));
    await waitFor(() => expect(transport.requestsOf('editSketch')).toHaveLength(1));
    expect(transport.requestsOf('editSketch')[0]?.ops).toEqual([last]);
    await waitFor(() => expect(screen.queryByText(t('pattern.seedSection'))).toBeNull());
  });

  it('spreads the row the other way with its instances where they are', async () => {
    const { previews } = await newPage();
    fireEvent.change(field('pattern.count'), { target: { value: '5' } });
    fireEvent.change(screen.getByRole('combobox', { name: t('pattern.spacingMode') }), { target: { value: 'whole' } });
    await waitFor(() =>
      expect(previews().at(-1)).toMatchObject({ layout: { first: { spacing: 'whole', step: { distance: 40 } } } }),
    );
  });

  it('says why the kernel refuses it, and makes nothing then', async () => {
    const { container, transport } = await newPage(previewing(tooMany));
    fireEvent.change(field('pattern.count'), { target: { value: '900' } });
    const refusal = translate('en', 'error.Sketch.InstanceCount', { n0: '2,000', n1: '1,000' });
    await screen.findByText(refusal);
    expect(ok(container).disabled).toBe(true);
    fireEvent.change(field('pattern.count'), { target: { value: '9' } });
    await waitFor(() => expect(screen.queryByText(refusal)).toBeNull());
    expect(ok(container).disabled).toBe(false);
    expect(transport.requestsOf('editSketch')).toEqual([]);
  });

  it('has as many instances as an expression of variables says, until a number is typed', async () => {
    const { container, previews } = await newPage(evaluating(previewing()));
    const count = field('pattern.count');
    fireEvent.focus(count);
    fireEvent.change(count, { target: { value: '=rows' } });
    // The kernel evaluates the text again with every preview, whatever number goes with it.
    await waitFor(() =>
      expect(previews().at(-1)).toMatchObject({ expressions: { first: '=rows', second: null, distance: null } }),
    );
    await waitFor(() => expect(previews().at(-1)).toMatchObject({ layout: { first: { count: 5 } } }));
    fireEvent.blur(count);
    await waitFor(() => expect(count).toHaveProperty('value', '5'));
    expect(container.querySelector('.pm-driven')?.getAttribute('title')).toBe(
      translate('en', 'field.driven', { expression: '=rows' }),
    );
    fireEvent.focus(count);
    expect(count).toHaveProperty('value', '=rows');
    fireEvent.change(count, { target: { value: '4' } });
    await waitFor(() =>
      expect(previews().at(-1)).toMatchObject({ layout: { first: { count: 4 } }, expressions: { first: null } }),
    );
  });

  it('shows where the instances along a curve go, the distance only while they lie by one', async () => {
    const shell = await openSketchShell(seeing(evaluating(previewing())));
    await act(async () => shell.app.actions.select([60]));
    fireEvent.click(barCommand(t('token.CurvePattern')));
    await screen.findByText(t('pattern.seedSection'));
    const last = () => shell.transport.requestsOf('previewSketch').at(-1)?.ops[0];
    // Along the line itself, where the box of the curve waits for the click.
    expect(last()).toBeUndefined();
    fireEvent.pointerMove(shell.overlay, pointerAt(100, 55));
    fireEvent.pointerDown(shell.overlay, pointerAt(100, 55));
    fireEvent.pointerUp(shell.overlay, pointerAt(100, 55));
    const evenly = { type: 'alongCurve', path: named(60), spacing: { type: 'even' }, reverse: false, turned: true };
    await waitFor(() => expect(last()).toMatchObject({ layout: evenly }));
    expect(screen.queryByRole('textbox', { name: t('sketch.pattern.distance') })).toBeNull();
    fireEvent.click(screen.getByRole('checkbox', { name: t('sketch.pattern.fromEnd') }));
    fireEvent.change(screen.getByRole('combobox', { name: t('pattern.spacingMode') }), {
      target: { value: 'distance' },
    });
    fireEvent.change(screen.getByRole('combobox', { name: t('sketch.pattern.orientation') }), {
      target: { value: 'shifted' },
    });
    const distance = field('sketch.pattern.distance');
    fireEvent.focus(distance);
    fireEvent.change(distance, { target: { value: '=rows' } });
    await waitFor(() =>
      expect(last()).toMatchObject({
        layout: { spacing: { type: 'distance', distance: 5 }, reverse: true, turned: false },
        expressions: { first: null, second: null, distance: '=rows' },
      }),
    );
  });

  it('keeps only the value of an expression that names no variable', async () => {
    const { previews } = await newPage(evaluating(previewing()));
    fireEvent.change(field('pattern.count'), { target: { value: '=2 * 3' } });
    await waitFor(() =>
      expect(previews().at(-1)).toMatchObject({ layout: { first: { count: 6 } }, expressions: { first: null } }),
    );
  });

  it('skips the instance whose marker is clicked in the view, and brings it back', async () => {
    const { app, overlay, previews } = await newPage();
    await waitFor(() => expect(app.store.getState().sketch?.patterns).toHaveLength(1));
    const skipped = () => {
      const op = previews().at(-1);
      return op?.type === 'addPattern' ? op.skipped : null;
    };
    fireEvent.pointerDown(overlay, pointerAt(130, 40));
    await waitFor(() => expect(skipped()).toEqual([{ first: 2, second: 1 }]));
    fireEvent.pointerUp(overlay, pointerAt(130, 40));
    fireEvent.pointerDown(overlay, pointerAt(130, 40));
    await waitFor(() => expect(skipped()).toEqual([]));
  });

  it('closes on Cancel, on Escape in the view and with another tool, without a trace', async () => {
    const { app, container, transport } = await newPage();
    const cancel = container.querySelector('.pm-cancel');
    expect(cancel).not.toBeNull();
    if (cancel) {
      fireEvent.click(cancel);
    }
    await waitFor(() => expect(screen.queryByText(t('pattern.seedSection'))).toBeNull());
    expect(app.store.getState().selection).toEqual([60]);
    await waitFor(() => expect(transport.requestsOf('endSketchPreview').length).toBeGreaterThan(0));
    for (const leave of [
      () => fireEvent.keyDown(window, { key: 'Escape' }),
      () => fireEvent.click(barCommand(t('tool.line'))),
    ]) {
      fireEvent.click(barCommand(t('token.CircularPattern')));
      // One after the other: the page opens again after it closed.
      // oxlint-disable-next-line no-await-in-loop
      await screen.findByText(t('pattern.seedSection'));
      leave();
      // oxlint-disable-next-line no-await-in-loop
      await waitFor(() => expect(screen.queryByText(t('pattern.seedSection'))).toBeNull());
    }
    expect(transport.requestsOf('editSketch')).toEqual([]);
  });

  it('is made by Enter and dropped by Escape in a field, but not made with an entry that has no value', async () => {
    const { transport, previews } = await newPage();
    fireEvent.change(field('sketch.pattern.distance'), { target: { value: '0' } });
    fireEvent.keyDown(field('sketch.pattern.distance'), { key: 'Enter' });
    fireEvent.keyDown(field('pattern.count'), { key: 'Enter' });
    fireEvent.change(field('sketch.pattern.distance'), { target: { value: '30' } });
    fireEvent.change(field('pattern.count'), { target: { value: '3' } });
    // A list opens with Enter.
    fireEvent.keyDown(screen.getByRole('combobox', { name: t('pattern.spacingMode') }), { key: 'Enter' });
    await waitFor(() => expect(previews().at(-1)).toMatchObject({ layout: { first: { count: 3 } } }));
    expect(transport.requestsOf('editSketch')).toEqual([]);
    fireEvent.keyDown(field('pattern.count'), { key: 'Enter' });
    await waitFor(() => expect(screen.queryByText(t('pattern.seedSection'))).toBeNull());
    expect(transport.requestsOf('editSketch').map(({ ops }) => ops)).toEqual([[previews().at(-1)]]);
    fireEvent.click(barCommand(t('token.CircularPattern')));
    await screen.findByText(t('pattern.seedSection'));
    fireEvent.keyDown(field('pattern.count'), { key: 'Escape' });
    await waitFor(() => expect(screen.queryByText(t('pattern.seedSection'))).toBeNull());
    expect(transport.requestsOf('editSketch')).toHaveLength(1);
  });

  it('stays as it is when its tool is chosen again', async () => {
    await newPage();
    fireEvent.change(field('pattern.count'), { target: { value: '7' } });
    fireEvent.click(barCommand(t('token.LinearPattern')));
    expect(field('pattern.count')).toHaveProperty('value', '7');
  });
});

/** Opens the sketch with the pattern and selects an object of it. */
async function selected(name: number) {
  const shell = await openSketchShell(withSketch(repeated));
  await act(async () => shell.app.actions.select([name]));
  return shell;
}

describe('the page of a pattern that exists', () => {
  it('opens from the page of the selection, with the number of its dimension', async () => {
    const { container, transport } = await selected(70);
    fireEvent.click(await screen.findByRole('button', { name: t('sketch.editPattern') }));
    await screen.findByText(t('pattern.seedSection'));
    expect(field('pattern.count')).toHaveProperty('value', '3');
    expect(field('sketch.pattern.distance')).toHaveProperty('value', '30');
    fireEvent.change(field('sketch.pattern.distance'), { target: { value: '25' } });
    fireEvent.click(ok(container));
    await waitFor(() => expect(transport.requestsOf('editSketch')).toHaveLength(1));
    expect(transport.requestsOf('editSketch')[0]?.ops).toMatchObject([
      { type: 'setPattern', pattern: named(80), layout: { first: { step: { type: 'kept' } } } },
      { type: 'setValue', constraint: named(76), value: 25 },
    ]);
  });

  it('shows the expression its number follows, and keeps it with another change', async () => {
    const { app, container, transport } = await openSketchShell(withSketch(driven));
    await act(async () => app.actions.select([70]));
    fireEvent.click(await screen.findByRole('button', { name: t('sketch.editPattern') }));
    await screen.findByText(t('pattern.seedSection'));
    const count = field('pattern.count');
    expect(count).toHaveProperty('value', '3');
    fireEvent.focus(count);
    expect(count).toHaveProperty('value', '=rows');
    fireEvent.blur(count);
    fireEvent.change(field('sketch.pattern.distance'), { target: { value: '25' } });
    fireEvent.click(ok(container));
    await waitFor(() => expect(transport.requestsOf('editSketch')).toHaveLength(1));
    expect(transport.requestsOf('editSketch')[0]?.ops[0]).toMatchObject({ expressions: { first: 'rows' } });
  });

  it('changes nothing by OK alone', async () => {
    const { container, transport } = await selected(75);
    fireEvent.click(await screen.findByRole('button', { name: t('sketch.editPattern') }));
    await screen.findByText(t('pattern.seedSection'));
    fireEvent.click(ok(container));
    await waitFor(() => expect(screen.queryByText(t('pattern.seedSection'))).toBeNull());
    expect(transport.requestsOf('editSketch')).toEqual([]);
    expect(transport.requestsOf('previewSketch')).toEqual([]);
  });

  it('is removed with its instances from the page of the selection', async () => {
    const { transport } = await selected(60);
    fireEvent.click(await screen.findByRole('button', { name: t('sketch.removePattern') }));
    await waitFor(() => expect(transport.requestsOf('editSketch')).toHaveLength(1));
    expect(transport.requestsOf('editSketch')[0]?.ops).toEqual([{ type: 'removePattern', pattern: named(80) }]);
  });

  it('is dissolved from the page of the selection', async () => {
    const { transport } = await selected(60);
    fireEvent.click(await screen.findByRole('button', { name: t('sketch.dissolvePattern') }));
    await waitFor(() => expect(transport.requestsOf('editSketch')).toHaveLength(1));
    expect(transport.requestsOf('editSketch')[0]?.ops).toEqual([{ type: 'dissolvePattern', pattern: named(80) }]);
  });

  it('closes when an undo takes the pattern away', async () => {
    const open = withSketch(repeated);
    const { app } = await openSketchShell((request) => {
      const answered = open(request);
      return request.body.type === 'undoSketch' && answered.kind === 'ok' && answered.body.type === 'sketch'
        ? { ...answered, body: { ...answered.body, sketch: { ...drawn(answered.body.sketch), revision: 1 } } }
        : answered;
    });
    await act(async () => app.actions.select([70]));
    fireEvent.click(await screen.findByRole('button', { name: t('sketch.editPattern') }));
    await screen.findByText(t('pattern.seedSection'));
    await act(async () => app.actions.undoSketch());
    expect(app.store.getState().sketch?.patterns).toEqual([]);
    await waitFor(() => expect(screen.queryByText(t('pattern.seedSection'))).toBeNull());
  });
});
