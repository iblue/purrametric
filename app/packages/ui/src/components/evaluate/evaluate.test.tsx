// @vitest-environment jsdom
import { act, cleanup, fireEvent, screen, waitFor, within } from '@testing-library/react';
import { afterEach, describe, expect, it } from 'vitest';

import { translate } from '../../i18n/i18n';
import { EVALUATE_SETTINGS_KEY, parseEvaluateSettings } from '../../evaluate/settings';
import { barCommand, CONTINUITY_EDGES, MemoryPreferences, renderShell, ViewerDouble } from '../shell.fixture';

afterEach(cleanup);

/** Starts the shell in English on the Evaluate tab with a viewer double and opens a tool by its command. */
async function openTool(label: string, options: Parameters<typeof renderShell>[0] = {}) {
  const viewer = new ViewerDouble();
  const rendered = renderShell({ languages: ['en'], viewer, ...options });
  await waitFor(() => expect(rendered.app.store.getState().part).not.toBeNull());
  await waitFor(() => expect(viewer.calls).toContain('enableNavigation'));
  fireEvent.click(screen.getByRole('tab', { name: translate('en', 'tab.evaluate') }));
  fireEvent.click(barCommand(label));
  return { ...rendered, viewer };
}

describe('section view', () => {
  it('cuts along a base plane through the middle of the model, reverses, and stays on until switched off', async () => {
    const { viewer } = await openTool('Section view');
    // The test kernel knows only the right plane; the section starts on the front plane, which it cannot cut along.
    expect(screen.getByRole('radio', { name: 'Front' }).getAttribute('aria-checked')).toBe('true');
    expect(viewer.section).toBeNull();
    fireEvent.click(screen.getByRole('radio', { name: 'Right' }));
    // The right plane's normal is x; the box of the model reaches from 0 to 10 along it.
    await waitFor(() => expect(viewer.section).toEqual({ normal: [1, 0, 0], offset: 5 }));
    fireEvent.click(screen.getByRole('button', { name: 'Keep the other side' }));
    await waitFor(() => expect(viewer.section?.normal[0]).toBe(-1));
    expect(viewer.section?.offset).toBe(-5);
    // Closing the tool keeps the cut, and the view names it with a switch.
    fireEvent.click(screen.getByRole('button', { name: 'Section view' }));
    expect(viewer.section).not.toBeNull();
    const chip = screen.getByText('Section view', { selector: '.hud-chip' });
    fireEvent.click(within(chip).getByRole('button', { name: 'Switch off' }));
    await waitFor(() => expect(viewer.section).toBeNull());
    // Switched on again, the section comes back where it was.
    fireEvent.click(screen.getByRole('button', { name: 'Section view' }));
    await waitFor(() => expect(viewer.section?.normal[0]).toBe(-1));
    expect(viewer.section?.offset).toBe(-5);
  });
});

describe('zebra stripes', () => {
  it('colours the faces by stripes of the settings, one analysis at a time', async () => {
    const { viewer } = await openTool('Zebra stripes');
    await waitFor(() => expect(viewer.analysis).toMatchObject({ kind: 'zebra', mode: 'reflection', stripes: 16 }));
    fireEvent.change(screen.getByLabelText('Number of stripes'), { target: { value: '24' } });
    await waitFor(() => expect(viewer.analysis).toMatchObject({ kind: 'zebra', stripes: 24 }));
    // Another analysis replaces it.
    fireEvent.click(screen.getByRole('button', { name: 'Draft analysis' }));
    await waitFor(() => expect(viewer.analysis).toMatchObject({ kind: 'draft', pull: [0, 0, 1] }));
    fireEvent.click(screen.getByRole('switch', { name: 'Show in the view' }));
    await waitFor(() => expect(viewer.analysis).toBeNull());
  });
});

describe('draft analysis', () => {
  it('takes the pull direction from the selected object, as the kernel tells it', async () => {
    const { app, viewer, transport } = await openTool('Draft analysis');
    await act(async () => app.actions.select([13]));
    fireEvent.click(screen.getByRole('button', { name: 'Take from the selection' }));
    await waitFor(() => expect(viewer.analysis).toMatchObject({ kind: 'draft', pull: [0, 1, 0] }));
    expect(transport.requestsOf('direction')).toEqual([
      { type: 'direction', view: 'Main', target: { type: 'object', object: 13 } },
    ]);
    fireEvent.click(screen.getByRole('radio', { name: 'X' }));
    await waitFor(() => expect(viewer.analysis).toMatchObject({ pull: [1, 0, 0] }));
  });
});

describe('curvature map', () => {
  it('asks the kernel for the curvatures of the meshes shown and colours the faces over the automatic range', async () => {
    const { viewer, transport } = await openTool('Curvature');
    await waitFor(() =>
      expect(transport.requestsOf('curvatureMap')).toEqual([{ type: 'curvatureMap', view: 'Main', faces: [] }]),
    );
    await waitFor(() => expect(viewer.analysis).toMatchObject({ kind: 'curvature', range: { min: -0.01, max: 0.01 } }));
    const analysis = viewer.analysis;
    expect(analysis?.kind === 'curvature' ? [...analysis.values.keys()] : null).toEqual([15]);
    // A fixed range starts from the automatic one.
    fireEvent.click(screen.getByLabelText('Automatic range'));
    expect(screen.getByLabelText('Minimum')).toBeDefined();
    fireEvent.change(screen.getByLabelText('Quantity'), { target: { value: 'radius' } });
    await waitFor(() => expect(viewer.analysis).toMatchObject({ quantity: 'radius', range: { min: 5, max: 20 } }));
  });
});

describe('measure', () => {
  it('measures the last two selected faces and draws their distance', async () => {
    const { app, viewer, transport } = await openTool('Measure');
    expect(screen.getByText('Select one or two faces, edges or vertices.')).toBeDefined();
    await act(async () => app.actions.select([13, 15]));
    await waitFor(() =>
      expect(transport.requestsOf('measure').at(-1)).toEqual({ type: 'measure', view: 'Main', objects: [13, 15] }),
    );
    const pair = await screen.findByRole('table', { name: 'Between both' });
    expect(pair.textContent).toContain('Minimum distance4.000 mm');
    expect(pair.textContent).toContain('Centre distance2.500 mm');
    await waitFor(() =>
      expect(viewer.marks?.lines[0]?.points).toEqual([
        [1, 2, 3],
        [1, 2, 7],
      ]),
    );
    // The tool closed, the marks go.
    fireEvent.click(screen.getByRole('button', { name: 'Measure' }));
    await waitFor(() => expect(viewer.marks).toBeNull());
  });
});

describe('curvature comb', () => {
  it('combs the selection and draws a tooth per point and the envelope through their tips', async () => {
    const { app, viewer, transport } = await openTool('Curvature comb');
    await act(async () => app.actions.select([16]));
    await waitFor(() =>
      expect(transport.requestsOf('comb').at(-1)).toMatchObject({ objects: [16], density: 50, lines: 5 }),
    );
    // Three teeth and the envelope.
    await waitFor(() => expect(viewer.marks?.lines).toHaveLength(4));
    const envelope = viewer.marks?.lines[3];
    expect(envelope?.points).toHaveLength(3);
  });
});

describe('continuity', () => {
  it('checks the whole model, lists the edges with their states and copies the table', async () => {
    const { environment, transport } = await openTool('Continuity');
    await waitFor(() =>
      expect(transport.requestsOf('continuity').at(-1)).toMatchObject({ scope: { type: 'whole' }, required: 'G2' }),
    );
    const table = await screen.findByRole('table', { name: 'Edges' });
    expect(within(table).getAllByRole('row')).toHaveLength(1 + CONTINUITY_EDGES.length);
    expect(screen.getByText('Warning: 1')).toBeDefined();
    expect(screen.getByText('Corner: 1')).toBeDefined();
    fireEvent.click(screen.getByRole('button', { name: 'Copy the table' }));
    expect(environment.copied[0]?.split('\n')).toHaveLength(1 + CONTINUITY_EDGES.length);
  });
});

describe('appearance', () => {
  it('applies a look of the library to the part at once, as one edit', async () => {
    const { viewer, transport } = await openTool('Material and Light');
    fireEvent.click(screen.getByRole('tab', { name: 'Metal' }));
    fireEvent.click(screen.getByRole('button', { name: /Gold, matte/ }));
    await waitFor(() =>
      expect(transport.requestsOf('edit').at(-1)?.edit).toMatchObject({
        type: 'setAppearance',
        target: { type: 'part' },
        look: { material: 'goldMatte' },
      }),
    );
    // The preview ends once the kernel stored the look.
    await waitFor(() => expect(viewer.lookPreview).toBeNull());
  });

  it('previews a setting while it changes and stores it once it rests', async () => {
    const { viewer, transport } = await openTool('Material and Light');
    fireEvent.click(screen.getByRole('tab', { name: 'Metal' }));
    fireEvent.click(screen.getByRole('button', { name: /Gold, matte/ }));
    await waitFor(() => expect(transport.requestsOf('edit')).toHaveLength(1));
    fireEvent.change(screen.getByLabelText('Roughness (%)'), { target: { value: '40' } });
    fireEvent.change(screen.getByLabelText('Roughness (%)'), { target: { value: '45' } });
    expect(viewer.lookPreview?.get(13)?.roughness).toBeCloseTo(0.45);
    expect(transport.requestsOf('edit')).toHaveLength(1);
    await waitFor(() => expect(transport.requestsOf('edit')).toHaveLength(2));
    expect(transport.requestsOf('edit').at(-1)?.edit).toMatchObject({ look: { roughness: 0.45 } });
  });
});

describe('rendering', () => {
  it('lights the view as the page of materials and light sets it, and offers the materials switch only with looks', async () => {
    const { viewer } = await openTool('Material and Light');
    await waitFor(() => expect(viewer.lighting).not.toBeNull());
    expect(viewer.materialsShown).toBe(true);
    fireEvent.change(screen.getByLabelText('Brightness'), { target: { value: '1' } });
    await waitFor(() => expect(viewer.lighting?.exposure).toBe(1));
    fireEvent.click(screen.getByLabelText('Shadows'));
    await waitFor(() => expect(viewer.lighting?.shadows).toBe(false));
    // The test part has no look: the menu of the display styles has no switch of the materials.
    fireEvent.click(screen.getByRole('button', { name: 'Display style' }));
    expect(screen.queryByRole('button', { name: 'Material rendering' })).toBeNull();
  });

  it('renders the faces fully until the basic rendering is switched on in the menu of the display styles, and keeps it', async () => {
    const preferences = new MemoryPreferences();
    const { viewer } = await openTool('Material and Light', { preferences });
    await waitFor(() => expect(viewer.rendering).toBe('full'));
    fireEvent.click(screen.getByRole('button', { name: 'Display style' }));
    fireEvent.click(screen.getByRole('button', { name: 'Basic rendering' }));
    await waitFor(() => expect(viewer.rendering).toBe('basic'));
    expect(parseEvaluateSettings(preferences.read(EVALUATE_SETTINGS_KEY)).display.rendering).toBe('basic');
    fireEvent.click(screen.getByRole('button', { name: 'Display style' }));
    fireEvent.click(screen.getByRole('button', { name: 'Basic rendering' }));
    await waitFor(() => expect(viewer.rendering).toBe('full'));
  });
});
