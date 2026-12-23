// @vitest-environment jsdom
import { cleanup, fireEvent, screen, waitFor } from '@testing-library/react';
import { userEvent } from '@testing-library/user-event';
import { afterEach, describe, expect, it } from 'vitest';

import { translate } from '../i18n/i18n';
import {
  distanceBetween,
  lineBetween,
  openSketchShell,
  pointerAt,
  withSketch,
} from '../modes/sketch/sketch-shell.fixture';

afterEach(cleanup);

/** The distance of 60 between the ends of a line from (−80, 0) to (−20, 0), its label 40 below the middle. */
const DISTANCE = 63;

/** Opens the sketch with the line and its dimension and double-clicks the label: the field of its value. */
async function editing() {
  const line = lineBetween(60, [61, [-80, 0]], [62, [-20, 0]]);
  const rendered = await openSketchShell(
    withSketch((sketch) => ({
      ...sketch,
      points: [...sketch.points, ...line.points],
      entities: [line.entity],
      constraints: [distanceBetween(DISTANCE, [61, -80], [62, -20], 40)],
    })),
  );
  fireEvent.doubleClick(rendered.overlay, pointerAt(-50, -40));
  const field = await screen.findByRole('textbox', { name: translate('en', 'dimension.title.length') });
  const values = () => rendered.transport.requestsOf('editSketch').map(({ ops }) => ops);
  return { ...rendered, field, values, user: userEvent.setup() };
}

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
