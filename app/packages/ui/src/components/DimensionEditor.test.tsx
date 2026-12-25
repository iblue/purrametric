// @vitest-environment jsdom
import { cleanup, fireEvent, screen, waitFor } from '@testing-library/react';
import { userEvent } from '@testing-library/user-event';
import { afterEach, describe, expect, it } from 'vitest';

import { translate } from '../i18n/i18n';
import type { DimensionDraft } from '../modes/sketch/dimensions';
import {
  distanceBetween,
  lineBetween,
  openSketchShell,
  pointerAt,
  withSketch,
} from '../modes/sketch/sketch-shell.fixture';
import { openedBatch } from './DimensionEditor';

afterEach(cleanup);

/** The distance of 60 between the ends of a line from (−80, 0) to (−20, 0), its label 40 below the middle. */
const DISTANCE = 63;

/** Opens the sketch with the line and its dimension of `value` and double-clicks the label: the field of its value. */
async function editing(value = 60) {
  const line = lineBetween(60, [61, [-80, 0]], [62, [-20, 0]]);
  const dimension = distanceBetween(DISTANCE, [61, -80], [62, -20], 40);
  const rendered = await openSketchShell(
    withSketch((sketch) => ({
      ...sketch,
      points: [...sketch.points, ...line.points],
      entities: [line.entity],
      constraints: [{ ...dimension, constraint: { ...dimension.constraint, value } }],
    })),
  );
  fireEvent.doubleClick(rendered.overlay, pointerAt(-50, -40));
  const field = await screen.findByRole('textbox', { name: translate('en', 'dimension.title.length') });
  const values = () => rendered.transport.requestsOf('editSketch').map(({ ops }) => ops);
  return { ...rendered, field, values, user: userEvent.setup() };
}

/** A fullness to be dimensioned at `value`. */
const fresh = (value: number): DimensionDraft => ({
  target: { kind: 'new', constraint: { type: 'rho', conic: { type: 'name', name: 7 }, value } },
  title: 'dimension.title.rho',
  unit: 'factor',
  range: 'fraction',
  value,
  expression: null,
});

describe('openedBatch', () => {
  it('makes a new value what is shown, and the exact one where the rounded one is outside its range', () => {
    const made = (value: number, text: string) =>
      openedBatch(fresh(value), text)?.map((op) => op.type === 'addConstraint' && op.constraint);
    expect(made(0.5514, '0.55')).toEqual([{ type: 'rho', conic: { type: 'name', name: 7 }, value: 0.55 }]);
    expect(made(0.998, '1')).toEqual([{ type: 'rho', conic: { type: 'name', name: 7 }, value: 0.998 }]);
    expect(openedBatch(fresh(0), '0')).toBeNull();
  });

  it('keeps a value that exists, and the side of an offset', () => {
    const existing = { ...fresh(0.41421), target: { kind: 'existing', constraint: 9 } } as const;
    expect(openedBatch(existing, '0.41')).toEqual([
      { type: 'setValue', constraint: { type: 'name', name: 9 }, value: 0.41421 },
    ]);
    const offset = { ...fresh(-3.1234), range: 'positive', target: { kind: 'existingOffset', derivation: 5 } } as const;
    expect(openedBatch(offset, '3.12')).toEqual([
      {
        type: 'setDerivationKind',
        derivation: { type: 'name', name: 5 },
        kind: { type: 'offset', distance: -3.1234 },
      },
    ]);
  });
});

const setTo = (value: number) => [{ type: 'setValue', constraint: { type: 'name', name: DISTANCE }, value }];

describe('The editor of a dimension in the view', () => {
  it('replaces the value it opens with by what is typed', async () => {
    const { field, values, user } = await editing();
    expect(field).toHaveProperty('value', '60');
    await user.keyboard('45{Enter}');
    await waitFor(() => expect(values()).toEqual([setTo(45)]));
  });

  it('applies the value typed when it is left for something else', async () => {
    const { values, user } = await editing();
    await user.keyboard('45');
    await user.click(screen.getByRole('tab', { name: translate('en', 'tab.features') }));
    await waitFor(() => expect(values()).toEqual([setTo(45)]));
  });

  it('leaves a value that is shown rounded as it is where nothing else is typed', async () => {
    const { field, overlay, values, user } = await editing(60.123_456);
    expect(field).toHaveProperty('value', '60.1235');
    await user.keyboard('{Enter}');
    expect(screen.queryByRole('dialog')).toBeNull();
    fireEvent.doubleClick(overlay, pointerAt(-50, -40));
    await screen.findByRole('dialog');
    await user.click(screen.getByRole('tab', { name: translate('en', 'tab.features') }));
    expect(screen.queryByRole('dialog')).toBeNull();
    fireEvent.doubleClick(overlay, pointerAt(-50, -40));
    await screen.findByRole('dialog');
    await user.keyboard('60.13{Enter}');
    await waitFor(() => expect(values()).toEqual([setTo(60.13)]));
  });

  it('drops the value typed on Cancel, pressed or reached by Tab, and on Escape', async () => {
    const { field, overlay, values, user } = await editing();
    const cancel = () =>
      user.click(screen.getAllByRole('button', { name: translate('en', 'common.cancel') }).at(-1) ?? field);
    await user.keyboard('45');
    await cancel();
    expect(screen.queryByRole('dialog')).toBeNull();
    fireEvent.doubleClick(overlay, pointerAt(-50, -40));
    await screen.findByRole('dialog');
    await user.keyboard('45{Tab}{Tab}{Enter}');
    expect(screen.queryByRole('dialog')).toBeNull();
    fireEvent.doubleClick(overlay, pointerAt(-50, -40));
    await screen.findByRole('dialog');
    await user.keyboard('45{Escape}');
    expect(screen.queryByRole('dialog')).toBeNull();
    expect(values()).toEqual([]);
  });
});
