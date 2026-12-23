// The shell with a sketch open in it on the scripted kernel, for tests that use the sketcher as the user does: the
// pointer and the keys go to the page, the requests to the kernel come out. One millimetre is one pixel: the position
// (x, y) of the sketch lies at (x, −y) of the 3D view.
import type { ScriptedAnswer } from '@purrametric/kernel-client/testing';
import type {
  ModelView,
  NameId,
  Request,
  SketchConstraintView,
  SketchEntityView,
  SketchPointView,
  SketchView,
} from '@purrametric/protocol';
import { fireEvent, screen, waitFor } from '@testing-library/react';
import { expect } from 'vitest';

import { answer, renderShell, ViewerDouble } from '../../components/shell.fixture';
import { translate } from '../../i18n/i18n';

/** The answers of the test kernel, with the sketch it opens changed by `sketch` and the model before it by `base`. */
export function withSketch(
  sketch: (opened: SketchView) => SketchView,
  base: (view: ModelView) => ModelView = (view) => view,
): (request: Request) => ScriptedAnswer {
  return (request) => {
    const answered = answer(request);
    if (request.body.type !== 'openSketch' || answered.kind !== 'ok' || answered.body.type !== 'sketch') {
      return answered;
    }
    const { body } = answered;
    return { ...answered, body: { ...body, sketch: sketch(body.sketch), views: body.views.map(base) } };
  };
}

/**
 * Renders the shell in English on a kernel that answers by `answers`, does `before` in the model, if given, and opens
 * the sketch of the test part. Resolves once the store holds the sketch.
 */
export async function openSketchShell(
  answers: (request: Request) => ScriptedAnswer = answer,
  before: () => void = () => undefined,
) {
  const viewer = new ViewerDouble();
  const rendered = renderShell({ languages: ['en'], viewer, answer: answers });
  await waitFor(() => expect(rendered.app.store.getState().part).not.toBeNull());
  before();
  fireEvent.doubleClick(await screen.findByText(`${translate('en', 'token.Sketch')} 1`));
  await waitFor(() => expect(rendered.app.store.getState().sketch).not.toBeNull());
  const overlay = rendered.container.querySelector('canvas.overlay');
  if (!(overlay instanceof HTMLElement)) {
    throw new Error('the 3D view has an overlay');
  }
  return { ...rendered, viewer, overlay };
}

/** The pointer at the position (x, y) of the sketch, for an event of the overlay. */
export function pointerAt(x: number, y: number) {
  return { button: 0, clientX: x, clientY: -y };
}

/** A free point of the user, as the kernel sends it. */
export function pointOn(name: NameId, [x, y]: readonly [number, number]): SketchPointView {
  return { name, position: [x, y, 0], defined: false, derivation: null, copy: null, instance: null };
}

/** A free line of the user from `start` to `end` with its two points `a` and `b`, as the kernel sends them. */
export function lineBetween(
  name: NameId,
  [a, start]: readonly [NameId, readonly [number, number]],
  [b, end]: readonly [NameId, readonly [number, number]],
): Pick<SketchView, 'points'> & { readonly entity: SketchEntityView } {
  return {
    points: [pointOn(a, start), pointOn(b, end)],
    entity: {
      name,
      geometry: { type: 'line', start: a, end: b },
      construction: false,
      defined: false,
      polylines: [],
      derivation: null,
      copy: null,
      instance: null,
    },
  };
}

/** The distance `value` between the points `a` and `b` on the x axis at `from` and `to`, its label `below` them. */
export function distanceBetween(
  name: NameId,
  [a, from]: readonly [NameId, number],
  [b, to]: readonly [NameId, number],
  below: number,
): SketchConstraintView {
  const value = Math.abs(to - from);
  return {
    name,
    constraint: { type: 'pointPointDistance', a, b, value },
    dimension: {
      value,
      geometry: { type: 'linear', a: [from, 0, 0], b: [to, 0, 0], axis: null },
      anchor: [(from + to) / 2, 0, 0],
      label: [0, -below, 0],
      expression: null,
    },
  };
}
