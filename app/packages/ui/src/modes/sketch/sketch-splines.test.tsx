// @vitest-environment jsdom
import type { ScriptedAnswer } from '@purrametric/kernel-client/testing';
import type {
  Request,
  Revived,
  SketchEntityView,
  SketchPointView,
  SketchView,
  SplineEndsSpec,
} from '@purrametric/protocol';
import { MODEL_MODE } from '@purrametric/store';
import { act, cleanup, fireEvent, screen, waitFor } from '@testing-library/react';
import { afterEach, describe, expect, it } from 'vitest';

import { answer, barCommand, commandEnabled, renderShell, ViewerDouble } from '../../components/shell.fixture';
import { DEFAULT_EVALUATE_SETTINGS } from '../../evaluate/settings';
import { type MessageKey, translate } from '../../i18n/i18n';
import { SKETCH_COMB, sketchCombQuery } from './sketch-comb';
import { TEST_SKETCH } from './sketch.fixture';
import { DEFAULT_BRIDGE_END, DEFAULT_SPLINE_DEGREE } from './tools';

afterEach(cleanup);

/** A text in English, the language the tests render in. */
function t(key: MessageKey): string {
  return translate('en', key);
}

/** The spline of the opened sketch, through the points 61, 62 and 63, with a handle 64 at its start. */
const SPLINE = 60;

/** The line of the opened sketch, from 61 to 63. */
const LINE = 65;

/** The second spline of the opened sketch, through 61 and 63, with handles at both ends. */
const HANDLED_SPLINE = 66;

/** A spline of the user on points, as the kernel sends it. */
function spline(name: number, points: number[], ends: SplineEndsSpec<number>): SketchEntityView {
  return {
    name,
    geometry: { type: 'interpolatingSpline', points, ends, nodes: null },
    construction: false,
    defined: false,
    polylines: [],
    derivation: null,
    copy: null,
    instance: null,
  };
}

/** A point of the user on the x axis, as the kernel sends it. */
function point(name: number, x: number): SketchPointView {
  return { name, position: [x, 0, 0], defined: false, derivation: null, copy: null, instance: null };
}

/** The spline by control points 61, 62, 63 and 67 that `openSketch` adds when asked to. */
const CONTROL_SPLINE = 68;

/** The spline by control points of the opened sketch, cubic, as the kernel sends it. */
const CONTROL_SPLINE_VIEW: SketchEntityView = {
  name: CONTROL_SPLINE,
  geometry: { type: 'controlPointSpline', points: [61, 62, 63, 67], degree: 3, closed: false, knots: null },
  construction: false,
  defined: false,
  polylines: [],
  derivation: null,
  copy: null,
  instance: null,
};

/** The test kernel, whose opened sketch holds the two splines and the line, and the entities `more` after them. */
const withSplines =
  (more: readonly SketchEntityView[]) =>
  (request: Request): ScriptedAnswer => {
    const answered = answer(request);
    if (request.body.type !== 'openSketch' || answered.kind !== 'ok' || answered.body.type !== 'sketch') {
      return answered;
    }
    const sketch: SketchView = answered.body.sketch;
    return {
      ...answered,
      body: {
        ...answered.body,
        sketch: {
          ...sketch,
          points: [...sketch.points, point(61, 0), point(62, 5), point(63, 10), point(64, -1), point(67, 11)],
          entities: [
            spline(SPLINE, [61, 62, 63], { type: 'open', start: 64, end: null }),
            {
              name: LINE,
              geometry: { type: 'line', start: 61, end: 63 },
              construction: false,
              defined: false,
              polylines: [],
              derivation: null,
              copy: null,
              instance: null,
            },
            spline(HANDLED_SPLINE, [61, 63], { type: 'open', start: 64, end: 67 }),
            ...more,
          ],
        },
      },
    };
  };

/** Chooses a tool of the Evaluate tab by its command, and goes back to the Features tab, which hides its panel. */
function chooseEvaluateTool(label: MessageKey): void {
  fireEvent.click(screen.getByRole('tab', { name: t('tab.evaluate') }));
  fireEvent.click(commandButton(label));
  fireEvent.click(screen.getByRole('tab', { name: t('tab.features') }));
}

/**
 * Opens the sketch with the splines in the shell, with a viewer double, after doing `before` in the model, if given;
 * with the entities `more` besides them.
 */
async function openSketch({
  before,
  more = [],
}: { readonly before?: () => void; readonly more?: readonly SketchEntityView[] } = {}) {
  const viewer = new ViewerDouble();
  const rendered = renderShell({ languages: ['en'], viewer, answer: withSplines(more) });
  await waitFor(() => expect(rendered.app.store.getState().part).not.toBeNull());
  before?.();
  fireEvent.doubleClick(await screen.findByText(`${t('token.Sketch')} 1`));
  await waitFor(() => expect(rendered.app.store.getState().sketch?.entities).toHaveLength(3 + more.length));
  return { ...rendered, viewer };
}

/** The button of a command in the command toolbar, or its item in the menu of its panel. */
function commandButton(label: MessageKey): HTMLElement {
  return barCommand(t(label));
}

/** Whether a command of the command toolbar is enabled now. */
function enabled(label: MessageKey): boolean {
  return commandEnabled(t(label));
}

describe('Show handles', () => {
  it('is enabled for a selected open spline with an end without a handle, and shows each missing handle', async () => {
    const { app, transport } = await openSketch();
    expect(enabled('command.showHandles')).toBe(false);
    // A line has no handles, and a spline with both of them needs none.
    await act(async () => app.actions.select([LINE, HANDLED_SPLINE]));
    expect(enabled('command.showHandles')).toBe(false);
    await act(async () => app.actions.select([LINE, SPLINE, HANDLED_SPLINE]));
    await waitFor(() => expect(enabled('command.showHandles')).toBe(true));
    fireEvent.click(commandButton('command.showHandles'));
    await waitFor(() => expect(transport.requestsOf('editSketch')).toHaveLength(1));
    expect(transport.requestsOf('editSketch')[0]?.ops).toEqual([
      { type: 'showHandle', entity: { type: 'name', name: SPLINE }, end: { type: 'name', name: 63 } },
    ]);
  });
});

describe('Raise degree', () => {
  it('is enabled for selected splines by control points, and raises each in one batch', async () => {
    const { app, transport } = await openSketch({ more: [CONTROL_SPLINE_VIEW] });
    expect(enabled('command.raiseSplineDegree')).toBe(false);
    // A spline through points has no degree to raise.
    await act(async () => app.actions.select([LINE, SPLINE]));
    expect(enabled('command.raiseSplineDegree')).toBe(false);
    await act(async () => app.actions.select([LINE, SPLINE, CONTROL_SPLINE]));
    await waitFor(() => expect(enabled('command.raiseSplineDegree')).toBe(true));
    fireEvent.click(commandButton('command.raiseSplineDegree'));
    await waitFor(() => expect(transport.requestsOf('editSketch')).toHaveLength(1));
    expect(transport.requestsOf('editSketch')[0]?.ops).toEqual([
      { type: 'raiseSplineDegree', entity: { type: 'name', name: CONTROL_SPLINE } },
    ]);
  });
});

describe('Convert spline', () => {
  it('is enabled for selected splines of either kind, and converts each in one batch', async () => {
    const { app, transport } = await openSketch({ more: [CONTROL_SPLINE_VIEW] });
    await act(async () => app.actions.select([LINE]));
    expect(enabled('command.convertSpline')).toBe(false);
    await act(async () => app.actions.select([SPLINE, LINE, CONTROL_SPLINE]));
    await waitFor(() => expect(enabled('command.convertSpline')).toBe(true));
    fireEvent.click(commandButton('command.convertSpline'));
    await waitFor(() => expect(transport.requestsOf('editSketch')).toHaveLength(1));
    expect(transport.requestsOf('editSketch')[0]?.ops).toEqual([
      { type: 'convertSpline', entity: { type: 'name', name: SPLINE } },
      { type: 'convertSpline', entity: { type: 'name', name: CONTROL_SPLINE } },
    ]);
  });
});

describe('the tools of splines', () => {
  it('chooses the tool of the spline by control points with its degree, and the tool that inserts a point', async () => {
    await openSketch();
    fireEvent.click(commandButton('tool.controlPointSpline'));
    await screen.findAllByText(t('hint.tool.controlPointSpline'));
    expect(screen.getByLabelText(t('sketch.splineDegree'))).toHaveProperty('value', String(DEFAULT_SPLINE_DEGREE));
    fireEvent.click(commandButton('tool.insertSplinePoint'));
    await screen.findAllByText(t('hint.tool.insertSplinePoint'));
    expect(screen.queryByLabelText(t('sketch.splineDegree'))).toBeNull();
  });
});

describe('the tool of the bridge', () => {
  it('shows the continuity and the tension of each end on its page, the tension only of an end of G1 or more', async () => {
    await openSketch();
    fireEvent.click(commandButton('tool.bridge'));
    await screen.findAllByText(t('hint.tool.bridge'));
    const field = (key: MessageKey) => screen.getByLabelText(t(key));
    for (const key of ['sketch.bridgeContinuity1', 'sketch.bridgeContinuity2'] as const) {
      expect(field(key)).toHaveProperty('value', DEFAULT_BRIDGE_END.continuity);
    }
    expect(field('sketch.bridgeTension2')).toHaveProperty('value', String(DEFAULT_BRIDGE_END.tension));
    fireEvent.change(field('sketch.bridgeContinuity1'), { target: { value: 'G3' } });
    fireEvent.change(field('sketch.bridgeTension1'), { target: { value: '1.5' } });
    fireEvent.change(field('sketch.bridgeContinuity2'), { target: { value: 'G0' } });
    expect(field('sketch.bridgeContinuity1')).toHaveProperty('value', 'G3');
    expect(field('sketch.bridgeTension1')).toHaveProperty('value', '1.5');
    expect(field('sketch.bridgeTension1').getAttribute('aria-invalid')).toBe('false');
    // A G0 end takes no tension.
    expect(screen.queryByLabelText(t('sketch.bridgeTension2'))).toBeNull();
    // A tension not above 0 is marked and not taken.
    fireEvent.change(field('sketch.bridgeTension1'), { target: { value: '0' } });
    expect(field('sketch.bridgeTension1').getAttribute('aria-invalid')).toBe('true');
    // The page keeps what was taken when the tool is chosen again.
    fireEvent.click(commandButton('tool.line'));
    fireEvent.click(commandButton('tool.bridge'));
    await screen.findAllByText(t('hint.tool.bridge'));
    expect(field('sketch.bridgeTension1')).toHaveProperty('value', '1.5');
    expect(field('sketch.bridgeContinuity2')).toHaveProperty('value', 'G0');
  });
});

describe('the comb of the open sketch', () => {
  it('combs the splines of the sketch while switched on, and draws their teeth', async () => {
    const { transport, viewer } = await openSketch();
    expect(transport.requestsOf('comb')).toEqual([]);
    const comb = commandButton('command.sketchComb');
    fireEvent.click(comb);
    await waitFor(() =>
      expect(transport.requestsOf('comb').at(-1)).toEqual({
        type: 'comb',
        view: 'Main',
        objects: [SPLINE, HANDLED_SPLINE],
        density: SKETCH_COMB.density,
        lines: SKETCH_COMB.lines,
        directions: SKETCH_COMB.directions,
      }),
    );
    // Three teeth and the envelope of each spline.
    await waitFor(() => expect(viewer.marks?.lines).toHaveLength(8));
    fireEvent.click(comb);
    await waitFor(() => expect(viewer.marks).toBeNull());
  });

  it('gives way to a panel of the Evaluate tab, which owns the marks of the view', async () => {
    const { viewer, app } = await openSketch({ before: () => chooseEvaluateTool('command.measure') });
    fireEvent.click(commandButton('command.sketchComb'));
    await waitFor(() => expect(viewer.marks?.lines).toHaveLength(8));
    // The tool chosen in the model shows its panel again on the Evaluate tab.
    fireEvent.click(screen.getByRole('tab', { name: t('tab.evaluate') }));
    await waitFor(() => expect(viewer.marks).toBeNull());
    expect(app.store.getState().evaluations.comb).toBeNull();
    fireEvent.click(screen.getByRole('tab', { name: t('tab.sketch') }));
    await waitFor(() => expect(viewer.marks?.lines).toHaveLength(8));
  });
});

/** The test sketch with the splines 90 (open) and 91 (closed) through its points 1 and 2, and 92 by them. */
const SPLINES: Revived<SketchView> = {
  ...TEST_SKETCH,
  entities: [
    ...TEST_SKETCH.entities,
    {
      name: 90,
      geometry: {
        type: 'interpolatingSpline',
        points: [1, 2],
        ends: { type: 'open', start: null, end: null },
        nodes: null,
      },
      construction: false,
      defined: false,
      polylines: [],
      derivation: null,
      copy: null,
      instance: null,
    },
    {
      name: 91,
      geometry: { type: 'interpolatingSpline', points: [2, 1], ends: { type: 'closed' }, nodes: null },
      construction: true,
      defined: false,
      polylines: [],
      derivation: null,
      copy: null,
      instance: null,
    },
    {
      name: 92,
      geometry: { type: 'controlPointSpline', points: [1, 2], degree: 1, closed: false, knots: null },
      construction: false,
      defined: false,
      polylines: [],
      derivation: null,
      copy: null,
      instance: null,
    },
  ],
};

describe('sketchCombQuery', () => {
  it('asks the combs of the splines of the sketch alone, of both kinds, with the default settings of the comb', () => {
    expect(sketchCombQuery(MODEL_MODE, SPLINES)).toEqual({
      type: 'comb',
      view: 'Main',
      objects: [90, 91, 92],
      density: DEFAULT_EVALUATE_SETTINGS.comb.density,
      lines: DEFAULT_EVALUATE_SETTINGS.comb.lines,
      directions: DEFAULT_EVALUATE_SETTINGS.comb.directions,
    });
  });

  it('asks nothing of a sketch without a spline', () => {
    expect(sketchCombQuery(MODEL_MODE, TEST_SKETCH)).toBeNull();
  });
});
