// @vitest-environment jsdom
import type { SolidPropertiesView } from '@purrametric/protocol';
import { act, cleanup, fireEvent, screen, waitFor, within } from '@testing-library/react';
import { afterEach, describe, expect, it } from 'vitest';

import { translate } from '../i18n/i18n';
import { answer, renderShell } from './shell.fixture';

afterEach(cleanup);

/** A kernel answer with distinctive values in every group, so no displayed quantity can alias another. */
const SOLID: SolidPropertiesView = {
  volume: 1000,
  mass: 1,
  center: [10, 20, 30],
  principalMoments: [1, 2, 3],
  principalAxes: [
    [1, 0, 0],
    [0, 1, 0],
    [0, 0, 1],
  ],
  centerMoments: [4, 5, 6],
  centerProducts: [-7, 8, 9],
  originMoments: [11, 12, 13],
  originProducts: [-14, 15, 16],
};

/** Opens the tool on a started shell, in English for readable expectations. */
async function openMass(options: Parameters<typeof renderShell>[0] = {}) {
  const rendered = renderShell({ languages: ['en'], ...options });
  await waitFor(() => expect(rendered.app.store.getState().part).not.toBeNull());
  fireEvent.click(screen.getByRole('tab', { name: translate('en', 'tab.evaluate') }));
  fireEvent.click(screen.getByRole('button', { name: 'Mass properties' }));
  return rendered;
}

describe('MassPropertiesPanel', () => {
  it('shows all quantities from the kernel with their labels and units', async () => {
    const { transport } = await openMass({
      answer: (request) =>
        request.body.type === 'massProperties'
          ? {
              kind: 'ok',
              body: {
                type: 'massProperties',
                properties: { bodies: [14], density: request.body.density, area: 600, solids: SOLID },
              },
            }
          : answer(request),
    });
    await screen.findByRole('table', { name: 'Measures' });
    expect(transport.requestsOf('massProperties')).toEqual([{ type: 'massProperties', bodies: [], density: 0.001 }]);
    expect(screen.getByRole('table', { name: 'Measures' }).textContent).toContain('Volume1,000 mm³');
    expect(screen.getByRole('table', { name: 'Centre of mass (world coordinates)' }).textContent).toContain('Z30 mm');
    expect(screen.getByRole('table', { name: 'Principal moments at the centre of mass' }).textContent).toContain(
      'P33 g·mm²',
    );
    expect(screen.getByRole('table', { name: 'Principal axis 2 (world coordinates)' }).textContent).toContain('Y1');
    expect(
      screen.getByRole('table', { name: 'Inertia at the centre of mass (world directions)' }).textContent,
    ).toContain('XY-7 g·mm²');
    expect(screen.getByRole('table', { name: 'Inertia at the world origin' }).textContent).toContain('XY-14 g·mm²');
  });

  it('updates density and body selection, deduplicates owners, and clears the result when closed', async () => {
    const { app, transport } = await openMass();
    await screen.findByRole('table', { name: 'Measures' });
    fireEvent.change(screen.getByLabelText('Density'), { target: { value: '7.85' } });
    await waitFor(() =>
      expect(app.store.getState().evaluations.massProperties?.value?.properties.density).toBeCloseTo(0.00785),
    );
    await act(async () => app.actions.select([13, 15, 14]));
    await waitFor(() => expect(transport.requestsOf('massProperties').at(-1)?.bodies).toEqual([14]));
    expect(transport.requestsOf('massProperties').at(-1)?.density).toBeCloseTo(0.00785);
    const count = transport.requestsOf('massProperties').length;
    await act(async () => app.actions.select([15]));
    expect(transport.requestsOf('massProperties')).toHaveLength(count);
    fireEvent.change(screen.getByLabelText('Density'), { target: { value: '-1' } });
    expect(screen.getByLabelText('Density').getAttribute('aria-invalid')).toBe('true');
    expect(transport.requestsOf('massProperties').at(-1)?.density).toBeCloseTo(0.00785);
    fireEvent.click(screen.getByRole('button', { name: 'Mass properties' }));
    await waitFor(() => expect(app.store.getState().evaluations.massProperties).toBeNull());
    fireEvent.click(screen.getByRole('button', { name: 'Mass properties' }));
    await screen.findByRole('table', { name: 'Measures' });
    expect(screen.getByLabelText<HTMLInputElement>('Density').value).toBe('7.85');
  });

  it('shows only area for sheets and asks again after the applied part changes', async () => {
    const { app, transport } = await openMass();
    await screen.findByRole('table', { name: 'Measures' });
    expect(screen.getByText(translate('en', 'mass.sheetsOnly'))).toBeDefined();
    expect(within(screen.getByRole('table', { name: 'Measures' })).queryByText('Mass')).toBeNull();
    const before = transport.requestsOf('massProperties').length;
    await act(async () => {
      await app.actions.undo();
    });
    await waitFor(() => expect(transport.requestsOf('massProperties')).toHaveLength(before + 1));
  });

  it('keeps the measurement through a mesh refresh of the same bodies', async () => {
    const { app, transport } = await openMass();
    await screen.findByRole('table', { name: 'Measures' });
    const before = transport.requestsOf('massProperties').length;
    const value = app.store.getState().evaluations.massProperties?.value;
    await act(async () => {
      const views = app.store.getState().views;
      app.store.setState({ views: { ...views, Main: { ...views.Main, bodies: [...views.Main.bodies] } } });
    });
    expect(transport.requestsOf('massProperties')).toHaveLength(before);
    expect(app.store.getState().evaluations.massProperties?.value).toBe(value);
  });

  it('does not measure the whole part for an unrelated selection, and resumes when it is cleared', async () => {
    const { app, transport } = await openMass();
    await screen.findByRole('table', { name: 'Measures' });
    const before = transport.requestsOf('massProperties').length;
    await act(async () => app.actions.select([17]));
    expect(screen.queryByRole('table', { name: 'Measures' })).toBeNull();
    expect(app.store.getState().evaluations.massProperties).toBeNull();
    expect(transport.requestsOf('massProperties')).toHaveLength(before);
    await act(async () => app.actions.select([]));
    await screen.findByRole('table', { name: 'Measures' });
    expect(transport.requestsOf('massProperties')).toHaveLength(before + 1);
  });

  it('translates the kernel refusal in the panel without adding a notice', async () => {
    const { app, container } = await openMass({
      answer: (request) =>
        request.body.type === 'massProperties'
          ? {
              kind: 'failed',
              error: { type: 'refused', error: { code: 'Measure.Area', objects: [14], numbers: [], position: null } },
            }
          : answer(request),
    });
    await waitFor(() =>
      expect(container.querySelector('.mass-panel [role="alert"]')?.textContent).toContain('did not converge'),
    );
    expect(app.store.getState().notices.some((notice) => notice.message.kind === 'requestFailed')).toBe(false);
  });
});
