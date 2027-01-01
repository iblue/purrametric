// @vitest-environment jsdom
// Tests of the panel of the X-Ray over the kernel double: its sections, the list of the control points with the view,
// the switches, the links and what is copied.
import { act, cleanup, fireEvent, screen, waitFor, within } from '@testing-library/react';
import { afterEach, describe, expect, it } from 'vitest';

import { EVALUATE_SETTINGS_KEY, parseEvaluateSettings } from '../../evaluate/settings';
import { translate } from '../../i18n/i18n';
import { barCommand, MemoryPreferences, renderShell, ViewerDouble, XRAY_POINTS } from '../shell.fixture';

afterEach(cleanup);

/** Starts the shell in English with the X-Ray open. */
async function openXray(options: Parameters<typeof renderShell>[0] = {}) {
  const viewer = new ViewerDouble();
  const rendered = renderShell({ languages: ['en'], viewer, ...options });
  await waitFor(() => expect(rendered.app.store.getState().part).not.toBeNull());
  fireEvent.click(screen.getByRole('tab', { name: translate('en', 'tab.evaluate') }));
  fireEvent.click(barCommand('X-Ray'));
  await screen.findByText('Select a face, an edge or a vertex.');
  return { ...rendered, viewer };
}

describe('X-Ray', () => {
  it('shows the control points of a NURBS face as a list, with their weights', async () => {
    const { app } = await openXray();
    act(() => app.actions.select([15]));
    const list = await screen.findByRole('list', { name: 'Control points' });
    expect(within(list).getAllByRole('button')).toHaveLength(XRAY_POINTS.length);
    const [, second, third] = within(list).getAllByRole('button');
    expect(second?.textContent).toBe('010.00010.1231.0001.000');
    expect(third?.textContent).toBe('1010.0000.0001.0000.500');
    expect(second?.title).toContain('10.123456789');
    expect(screen.getByText('NURBS surface')).toBeDefined();
    expect(screen.getByText('the whole patch')).toBeDefined();
  });

  it('marks a point in the list by its row and by its place in the view, without touching the selection', async () => {
    const { app, container } = await openXray();
    act(() => app.actions.select([15]));
    const list = await screen.findByRole('list', { name: 'Control points' });
    const row = within(list).getAllByRole('button')[4];
    if (row === undefined) {
      throw new Error('the net has six points');
    }
    fireEvent.pointerEnter(row);
    expect(row.className).toContain('hot');
    fireEvent.pointerLeave(row);
    expect(row.className).not.toContain('hot');
    fireEvent.click(row);
    expect(row.getAttribute('aria-pressed')).toBe('true');
    fireEvent.click(row);
    expect(row.getAttribute('aria-pressed')).toBe('false');
    // The other way round: the double looks from above, where the point lies at (20, 0).
    const overlay = container.querySelector('canvas.overlay');
    if (overlay === null) {
      throw new Error('no overlay canvas');
    }
    fireEvent.pointerMove(overlay, { clientX: 20, clientY: 0 });
    expect(row.className).toContain('hot');
    fireEvent.pointerDown(overlay, { button: 0, clientX: 20, clientY: 0 });
    expect(row.getAttribute('aria-pressed')).toBe('true');
    expect(app.store.getState().selection).toEqual([15]);
    fireEvent.keyDown(window, { key: 'Escape' });
    expect(row.getAttribute('aria-pressed')).toBe('false');
    expect(app.store.getState().selection).toEqual([15]);
  });

  it('says of a plane by its kind that it has no control points', async () => {
    const { app } = await openXray();
    act(() => app.actions.select([13]));
    expect(await screen.findByText(/^Plane: no control points/)).toBeDefined();
    expect(screen.queryByRole('list', { name: 'Control points' })).toBeNull();
  });

  it('asks for the drawn mesh only while the mesh is switched on, and keeps what it shows meanwhile', async () => {
    const preferences = new MemoryPreferences();
    const { app, viewer, transport } = await openXray({ preferences });
    act(() => app.actions.select([15]));
    const list = await screen.findByRole('list', { name: 'Control points' });
    fireEvent.click(within(list).getAllByRole('button')[2] ?? list);
    fireEvent.click(screen.getByRole('switch', { name: 'Show the mesh in the view' }));
    await waitFor(() => expect(viewer.debugValues).toHaveLength(1));
    expect(transport.requestsOf('xray').map((request) => request.mesh)).toEqual([false, true]);
    expect(within(list).getAllByRole('button')[2]?.getAttribute('aria-pressed')).toBe('true');
    fireEvent.click(screen.getByRole('switch', { name: 'Show the control points in the view' }));
    const stored = parseEvaluateSettings(preferences.read(EVALUATE_SETTINGS_KEY));
    expect(stored.xray).toEqual({ net: false, mesh: true });
  });

  it('selects a neighbour by its link and shows it instead', async () => {
    const { app } = await openXray();
    act(() => app.actions.select([13]));
    const loops = await screen.findByRole('list', { name: 'Loops' });
    const [edge, neighbour] = within(loops).getAllByRole('button');
    if (edge === undefined || neighbour === undefined) {
      throw new Error('the loop has an edge with a face on its other side');
    }
    fireEvent.pointerEnter(edge);
    expect(app.store.getState().hover).toBe(16);
    fireEvent.pointerLeave(edge);
    fireEvent.pointerEnter(neighbour);
    fireEvent.click(neighbour);
    expect(app.store.getState().selection).toEqual([15]);
    expect(await screen.findByText('NURBS surface')).toBeDefined();
    expect(app.store.getState().hover).toBeNull();
  });

  it('copies a section or everything in full precision', async () => {
    const { app, environment } = await openXray();
    act(() => app.actions.select([15]));
    await screen.findByRole('list', { name: 'Control points' });
    fireEvent.click(screen.getByRole('button', { name: 'Copy: Control points' }));
    expect(environment.copied.at(-1)?.split('\n').slice(0, 3)).toEqual([
      'i\tj\tX\tY\tZ\tW',
      '0\t0\t0\t0\t1\t1',
      '0\t1\t0\t10.123456789\t1\t1',
    ]);
    fireEvent.click(screen.getByRole('button', { name: 'Copy everything' }));
    const all = environment.copied.at(-1);
    for (const part of ['Degree\t2\t1', '10.123456789', 'Neighbours', 'Tolerances', 'Triangles\t2']) {
      expect(all).toContain(part);
    }
  });

  it('shows nothing more in the view once it closes', async () => {
    const { app, viewer } = await openXray();
    act(() => app.actions.select([15]));
    await screen.findByRole('list', { name: 'Control points' });
    fireEvent.click(screen.getByRole('switch', { name: 'Show the mesh in the view' }));
    await waitFor(() => expect(viewer.debugValues).toHaveLength(1));
    fireEvent.click(barCommand('X-Ray'));
    await waitFor(() => expect(viewer.debugValues).toEqual([]));
    expect(app.store.getState().evaluations.xray).toBeNull();
    expect(app.store.getState().evaluations.measure).toBeNull();
  });
});
