// @vitest-environment jsdom
import { act, cleanup, fireEvent, screen, waitFor } from '@testing-library/react';
import { afterEach, describe, expect, it } from 'vitest';

import { renderShell, ViewerDouble } from './shell.fixture';

afterEach(cleanup);

/** The tree row of a text. */
async function row(text: string): Promise<HTMLElement> {
  const name = await screen.findByText(text);
  const found = name.closest('.tree-row');
  if (!(found instanceof HTMLElement)) {
    throw new Error(`no tree row for ${text}`);
  }
  return found;
}

describe('Shell', () => {
  it('shows the frame and the features of the part', async () => {
    renderShell();
    expect(screen.getByRole('button', { name: 'Speichern' })).toBeDefined();
    expect(screen.getByRole('tab', { name: 'Features' })).toBeDefined();
    expect(await row('Skizze 1')).toBeDefined();
    expect(await row('Extrusion 1')).toBeDefined();
  });

  it('marks a failed feature with the text of its error', async () => {
    renderShell();
    const failed = await row('Extrusion 1');
    expect(failed.className).toContain('has-error');
    expect(failed.title).toBe('Die Extrusion ist zu kurz (0 mm).');
  });

  it('opens the sketch of a sketch feature on a double click', async () => {
    const { transport } = renderShell();
    fireEvent.doubleClick(await row('Skizze 1'));
    await screen.findByText('Vollständig bestimmt', { selector: '.pm-note' });
    expect(transport.requestsOf('openSketch')).toEqual([{ type: 'openSketch', feature: 10 }]);
    expect(screen.getByRole('tab', { name: 'Skizze', selected: true })).toBeDefined();
    fireEvent.click(screen.getAllByRole('button', { name: 'Skizze beenden' })[0] ?? document.body);
    await waitFor(() => expect(transport.requestsOf('finishSketch')).toHaveLength(1));
  });

  it('suppresses a feature from its context menu', async () => {
    const { transport } = renderShell();
    fireEvent.contextMenu(await row('Extrusion 1'));
    fireEvent.click(screen.getByRole('menuitem', { name: 'Unterdrücken' }));
    await waitFor(() =>
      expect(transport.requestsOf('edit')).toEqual([
        { type: 'edit', edit: { type: 'suppress', feature: 11, suppressed: true } },
      ]),
    );
  });

  it('opens the page of a new extrusion, which waits for regions', async () => {
    renderShell();
    await row('Extrusion 1');
    fireEvent.click(screen.getByRole('button', { name: 'Extrusion' }));
    expect(await screen.findByText('Bereiche einer Skizze wählen.')).toBeDefined();
    const buttons = screen.getAllByRole('button', { name: 'OK' });
    expect(buttons.map((button) => button.hasAttribute('disabled'))).toEqual([true, true]);
  });

  it('changes the language', async () => {
    renderShell();
    await row('Skizze 1');
    fireEvent.change(screen.getByRole('combobox', { name: 'Sprache' }), { target: { value: 'en' } });
    expect(await row('Sketch 1')).toBeDefined();
    expect(screen.getByRole('button', { name: 'Save' })).toBeDefined();
  });

  it('saves the part as a file', async () => {
    const { environment } = renderShell();
    await row('Skizze 1');
    fireEvent.click(screen.getByRole('button', { name: 'Speichern' }));
    await waitFor(() => expect(environment.saved).toEqual([{ content: 'saved', fileName: 'bauteil.purr' }]));
  });

  it('shows that no 3D view is available without a viewer', () => {
    renderShell();
    expect(screen.getByText('In diesem Build gibt es keine 3D-Ansicht.')).toBeDefined();
  });
});

describe('Viewport', () => {
  it('feeds the viewer the views and the state', async () => {
    const viewer = new ViewerDouble();
    renderShell({ viewer });
    await row('Skizze 1');
    expect(viewer.views).toEqual(['Main reset', 'Preview reset', 'Base reset', 'Main reset']);
    expect(viewer.calls).toContain('enableNavigation');
    expect(viewer.pickable).toEqual(['face', 'edge', 'vertex', 'region']);
  });

  it('selects what the viewer picks under a click', async () => {
    const viewer = new ViewerDouble();
    const { app, container } = renderShell({ viewer });
    await row('Skizze 1');
    viewer.hit = { kind: 'face', name: 13, point: [0, 0, 0] };
    const overlay = container.querySelector('canvas.overlay');
    if (!overlay) {
      throw new Error('no overlay canvas');
    }
    fireEvent.pointerDown(overlay, { button: 0, clientX: 5, clientY: 5 });
    expect(app.store.getState().selection).toEqual([13]);
  });

  it('draws a line in the sketch with two clicks, horizontal along the start', async () => {
    const viewer = new ViewerDouble();
    const { container, transport } = renderShell({ viewer });
    fireEvent.doubleClick(await row('Skizze 1'));
    await screen.findByText('Vollständig bestimmt', { selector: '.pm-note' });
    act(() => {
      fireEvent.keyDown(window, { key: 'l' });
    });
    const overlay = container.querySelector('canvas.overlay');
    if (!overlay) {
      throw new Error('no overlay canvas');
    }
    fireEvent.pointerDown(overlay, { button: 0, clientX: 0, clientY: 0 });
    fireEvent.pointerDown(overlay, { button: 0, clientX: 40, clientY: 0 });
    await waitFor(() => expect(transport.requestsOf('editSketch')).toHaveLength(4));
    const ops = transport.requestsOf('editSketch').map((body) => body.op.type);
    expect(ops).toEqual(['addPoint', 'addPoint', 'addEntity', 'addConstraint']);
    expect(transport.requestsOf('editSketch')[3]?.op).toMatchObject({ constraint: { type: 'horizontalLine' } });
  });

  it('runs a command by its shortcut', async () => {
    const viewer = new ViewerDouble();
    renderShell({ viewer });
    await row('Skizze 1');
    act(() => {
      fireEvent.keyDown(window, { key: 's' });
    });
    expect(await screen.findByText('Ebene oder Fläche')).toBeDefined();
    expect(viewer.pickable).toEqual(['basePlane', 'face']);
  });
});
