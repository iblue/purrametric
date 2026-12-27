// @vitest-environment jsdom
// The page of a construction plane in the frame: the list a new plane takes its objects from, what it shows while they
// make no plane, the ways in the list of the page, and that an existing plane keeps the way it was made.
import type { ScriptedAnswer } from '@purrametric/kernel-client/testing';
import type { PlaneDefinition, PlanePick, Request } from '@purrametric/protocol';
import type { App } from '@purrametric/store';
import { act, cleanup, fireEvent, screen, waitFor, within } from '@testing-library/react';
import { afterEach, describe, expect, it } from 'vitest';

import { answer, barCommand, renderShell, ViewerDouble } from '../components/shell.fixture';
import { type MessageKey, translate } from '../i18n/i18n';

afterEach(cleanup);

/** A text in the language these tests render in. */
const t = (key: MessageKey): string => translate('en', key);

/** The planar and the curved face of the test part, and its construction plane. */
const PLANAR = 13;
const CURVED = 15;
const PLANE = 17;

/** The ways a kernel offers for a planar and a curved face: at an angle about the axis of the curved one. */
function ways(picks: readonly PlanePick[], distance: number, angle: number): PlaneDefinition[] {
  const [first, second, ...others] = picks;
  if (first?.type !== 'on' || others.length > 0) {
    return [];
  }
  if (second === undefined) {
    return first.reference === PLANAR ? [{ type: 'offset', base: first, distance, reverse: false }] : [];
  }
  return [
    {
      type: 'atAngle',
      line: { type: 'on', reference: CURVED },
      from: { type: 'plane', plane: { type: 'on', reference: PLANAR } },
      angle,
      reverse: false,
    },
  ];
}

/** The answers of the test kernel, with `ways` for the picks of a plane. */
function answered(request: Request): ScriptedAnswer {
  const { body } = request;
  return body.type === 'planeWays'
    ? { kind: 'ok', body: { type: 'planeWays', ways: ways(body.picks, body.distance, body.angle) } }
    : answer(request);
}

/** The draft of the open page. */
function draftOf(app: App) {
  const { mode } = app.store.getState();
  if (mode.kind !== 'editFeature') {
    throw new Error('a page is open');
  }
  return mode.draft;
}

/** The frame with the part shown and `selection` selected in it, and a click of the 3D view on an object. */
async function shown(selection: readonly number[] = []) {
  const viewer = new ViewerDouble();
  const { app, container, transport } = renderShell({ viewer, answer: answered, languages: ['en'] });
  await waitFor(() => expect(app.store.getState().part?.features).not.toHaveLength(0));
  act(() => app.store.setState({ selection }));
  const overlay = container.querySelector('canvas.overlay');
  if (overlay === null) {
    throw new Error('the viewport has an overlay canvas');
  }
  const clickOn = (name: number) => {
    viewer.hit = { kind: name === PLANE ? 'plane' : 'face', name, point: [0, 0, 0] };
    fireEvent.pointerDown(overlay, { button: 0, clientX: 300, clientY: 300 });
  };
  return { app, transport, clickOn };
}

/** The list of the ways to make a plane. */
function ofPage(): HTMLSelectElement {
  const list = screen.getByRole('combobox', { name: t('plane.kind') });
  if (!(list instanceof HTMLSelectElement)) {
    throw new Error('the ways to make a plane are a list');
  }
  return list;
}

const picked = () => within(screen.getByRole('listbox', { name: t('plane.picks') })).queryAllByRole('option');
const isConfirmable = () => document.querySelector('.pm-ok')?.hasAttribute('disabled') === false;

describe('the page of a new plane', () => {
  it('opens with what is selected and follows the picks, with the message while they make no plane', async () => {
    const { app, transport, clickOn } = await shown([PLANAR]);
    fireEvent.click(barCommand(t('token.Plane')));
    expect(ofPage().value).toBe('automatic');
    expect(picked()).toHaveLength(1);
    await waitFor(() =>
      expect(draftOf(app).spec).toMatchObject({ definition: { type: 'offset', base: { reference: PLANAR } } }),
    );
    await screen.findByText(t('plane.kind.offset'), { selector: '.pm-field' });
    expect(screen.getByRole('textbox', { name: (name) => name.startsWith(t('plane.distance')) })).toBeDefined();
    expect(transport.requestsOf('planeWays')).toHaveLength(1);

    clickOn(CURVED);
    await screen.findByText(t('plane.kind.atAngle'), { selector: '.pm-field' });
    expect(picked()).toHaveLength(2);
    await waitFor(() => expect(isConfirmable()).toBe(true));
    // The world axes are chosen beside the field of a line, not beside a list.
    expect(screen.queryByRole('combobox', { name: t('pattern.worldAxis') })).toBeNull();

    clickOn(PLANE);
    await screen.findByText(t('plane.picksNone'));
    expect(screen.queryByRole('textbox')).toBeNull();
    expect(isConfirmable()).toBe(false);
    // Taking it out of the list again brings the plane back.
    const last = picked().at(-1);
    fireEvent.click(within(last ?? document.body).getByRole('button'));
    await screen.findByText(t('plane.kind.atAngle'), { selector: '.pm-field' });
  });

  it('lists the ways that fit in front and turns to the fields of the way the user chooses', async () => {
    const { app, clickOn } = await shown([PLANAR, CURVED]);
    fireEvent.click(barCommand(t('token.Plane')));
    await waitFor(() => expect(ofPage().querySelectorAll('optgroup')).toHaveLength(2));
    const [fits] = ofPage().querySelectorAll('optgroup');
    expect(fits?.label).toBe(t('plane.kind.fits'));
    expect([...(fits?.querySelectorAll('option') ?? [])].map((option) => option.value)).toEqual(['atAngle']);
    fireEvent.change(ofPage(), { target: { value: 'throughPoint' } });
    expect(draftOf(app).picks).toBeNull();
    // The planar face fits the new way; the point still stands at the origin, proposed until one is picked.
    expect(draftOf(app).spec).toMatchObject({
      definition: { type: 'throughPoint', base: { type: 'on', reference: PLANAR }, point: { type: 'origin' } },
    });
    const point = screen.getByRole('listbox', { name: t('plane.point') });
    expect(point.className).toContain('active');
    expect(within(point).getByRole('option').className).toContain('proposed');
    expect(within(point).queryByRole('button')).toBeNull();
    expect(within(point).getByText(t('pointChoice.hint'))).toBeDefined();
    // Back to the list, which holds the objects the plane is made of now.
    fireEvent.change(ofPage(), { target: { value: 'automatic' } });
    expect(draftOf(app).picks?.objects).toEqual([{ type: 'on', reference: PLANAR }, { type: 'origin' }]);
    await waitFor(() => expect(draftOf(app).picks?.offered).toHaveLength(1));
    clickOn(PLANAR);
    expect(draftOf(app).picks?.objects).toEqual([{ type: 'origin' }]);
  });
});

describe('the warnings of a preview', () => {
  /** How far the picked curves leave the plane in this test, in mm. */
  const DEVIATION = 0.0125;

  /** The answers of the test kernel, whose preview has built the draft as the feature `name` with a warning. */
  const warned =
    (name: number) =>
    (request: Request): ScriptedAnswer => {
      const plain = answered(request);
      if (request.body.type !== 'preview' || plain.kind !== 'ok' || plain.body.type !== 'previewed') {
        return plain;
      }
      const warning = { code: 'Plane.CurvesNotFlat', objects: [], numbers: [DEVIATION], position: null };
      const features = plain.body.part.features.map((feature) =>
        feature.name === name ? { ...feature, warnings: [warning] } : feature,
      );
      return { ...plain, body: { ...plain.body, part: { ...plain.body.part, features } } };
    };

  it('stand on the page before the feature is applied, and leave it confirmable', async () => {
    const viewer = new ViewerDouble();
    const { app } = renderShell({ viewer, answer: warned(PLANE), languages: ['en'] });
    fireEvent.doubleClick(await screen.findByText('Plane 1'));
    const text = translate('en', 'warning.Plane.CurvesNotFlat', { n0: DEVIATION });
    act(() => app.actions.updateDraft(draftOf(app).spec, true));
    const box = await screen.findByText(text);
    expect(box.closest('[role="status"]')).not.toBeNull();
    expect(document.querySelector('.pm-error')).toBeNull();
    expect(isConfirmable()).toBe(true);
  });
});

describe('the page of an existing plane', () => {
  it('opens with the way it was made and its objects as its own', async () => {
    const { app } = await shown();
    const plane = app.store.getState().part?.features.find((feature) => feature.spec.type === 'plane');
    fireEvent.doubleClick(await screen.findByText('Plane 1'));
    await waitFor(() => expect(ofPage().value).toBe('offset'));
    expect(draftOf(app)).toMatchObject({ target: plane?.name, spec: plane?.spec });
    const base = screen.getByRole('listbox', { name: t('plane.base') });
    expect(within(base).getByRole('option').className).not.toContain('proposed');
    // Another way starts with what still has to be picked.
    fireEvent.change(ofPage(), { target: { value: 'threePoints' } });
    expect(document.querySelectorAll('.pm-selitem.proposed')).toHaveLength(3);
  });
});
