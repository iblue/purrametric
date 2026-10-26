// @vitest-environment jsdom
import { act, cleanup, fireEvent, screen, waitFor } from '@testing-library/react';
import { afterEach, describe, expect, it } from 'vitest';

import { type MessageKey, type MessageParams, translate } from '../i18n/i18n';
import { CREATED_NAMES, renderShell, ViewerDouble } from './shell.fixture';

afterEach(cleanup);

/** A text in the language the tests render in (the browser prefers German). */
function t(key: MessageKey, params?: MessageParams): string {
  return translate('de', key, params);
}

/** The text of a feature's name. */
function feature(token: 'Sketch' | 'Extrude', number: number): string {
  return `${t(`token.${token}`)} ${number}`;
}

/** The tree row of a text. */
async function row(text: string): Promise<HTMLElement> {
  const name = await screen.findByText(text);
  const found = name.closest('.tree-row');
  if (!(found instanceof HTMLElement)) {
    throw new Error(`no tree row for ${text}`);
  }
  return found;
}

/** The item of the open context menu with a label. */
function menuItem(key: MessageKey): HTMLElement {
  return screen.getByRole('menuitem', { name: t(key) });
}

describe('Shell', () => {
  it('shows the frame and the features of the part', async () => {
    renderShell();
    expect(screen.getByRole('button', { name: t('command.savePart') })).toBeDefined();
    expect(screen.getByRole('tab', { name: t('tab.features') })).toBeDefined();
    expect(await row(feature('Sketch', 1))).toBeDefined();
    expect(await row(feature('Extrude', 1))).toBeDefined();
  });

  it('marks a failed feature with the text of its error', async () => {
    renderShell();
    const failed = await row(feature('Extrude', 1));
    expect(failed.className).toContain('has-error');
    expect(failed.title).toBe(t('error.Operation.Sweep.TooShort', { n0: 0.001 }));
  });

  it('opens the sketch of a sketch feature on a double click', async () => {
    const { transport } = renderShell();
    fireEvent.doubleClick(await row(feature('Sketch', 1)));
    await screen.findByText(t('sketch.status.full'), { selector: '.pm-note' });
    expect(transport.requestsOf('openSketch')).toEqual([{ type: 'openSketch', feature: 10 }]);
    expect(screen.getByRole('tab', { name: t('tab.sketch'), selected: true })).toBeDefined();
    fireEvent.click(screen.getAllByRole('button', { name: t('command.finishSketch') })[0] ?? document.body);
    await waitFor(() => expect(transport.requestsOf('finishSketch')).toHaveLength(1));
  });

  it('suppresses a feature from its context menu', async () => {
    const { transport } = renderShell();
    fireEvent.contextMenu(await row(feature('Extrude', 1)));
    fireEvent.click(screen.getByRole('menuitem', { name: t('command.suppress') }));
    await waitFor(() =>
      expect(transport.requestsOf('edit')).toEqual([
        { type: 'edit', edit: { type: 'suppress', feature: 11, suppressed: true } },
      ]),
    );
  });

  it('hides a sketch from its context menu, which offers it for sketches only', async () => {
    const { transport } = renderShell();
    fireEvent.contextMenu(await row(feature('Extrude', 1)));
    expect(menuItem('command.hideSketch').getAttribute('aria-disabled')).toBe('true');
    fireEvent.contextMenu(await row(feature('Sketch', 1)));
    expect(menuItem('command.showSketch').getAttribute('aria-disabled')).toBe('true');
    fireEvent.click(menuItem('command.hideSketch'));
    await waitFor(() =>
      expect(transport.requestsOf('edit')).toEqual([
        { type: 'edit', edit: { type: 'hideSketch', feature: 10, hidden: true } },
      ]),
    );
  });

  it('opens the page of a new extrusion, which waits for regions', async () => {
    renderShell();
    await row(feature('Extrude', 1));
    fireEvent.click(screen.getByRole('button', { name: t('command.extrude') }));
    expect(await screen.findByText(t('extrude.regionsHint'))).toBeDefined();
    const buttons = screen.getAllByRole('button', { name: t('common.ok') });
    expect(buttons.map((button) => button.hasAttribute('disabled'))).toEqual([true, true]);
  });

  it('changes the language', async () => {
    renderShell();
    await row(feature('Sketch', 1));
    fireEvent.change(screen.getByRole('combobox', { name: t('title.language') }), { target: { value: 'en' } });
    expect(await row(`${translate('en', 'token.Sketch')} 1`)).toBeDefined();
    expect(screen.getByRole('button', { name: translate('en', 'command.savePart') })).toBeDefined();
  });

  it('saves the part as a file', async () => {
    const { environment } = renderShell();
    await row(feature('Sketch', 1));
    fireEvent.click(screen.getByRole('button', { name: t('command.savePart') }));
    await waitFor(() =>
      expect(environment.saved).toEqual([{ content: 'saved', fileName: `${t('file.defaultName')}.purr` }]),
    );
  });

  it('shows that no 3D view is available without a viewer', () => {
    renderShell();
    expect(screen.getByText(t('viewport.missing'))).toBeDefined();
  });
});

describe('Viewport', () => {
  it('feeds the viewer the views and the state', async () => {
    const viewer = new ViewerDouble();
    renderShell({ viewer });
    await row(feature('Sketch', 1));
    expect(viewer.views).toEqual(['Main reset', 'Preview reset', 'Base reset', 'Main reset']);
    expect(viewer.calls).toContain('enableNavigation');
    expect(viewer.pickable).toEqual(['face', 'edge', 'vertex', 'region']);
  });

  it('selects what the viewer picks under a click', async () => {
    const viewer = new ViewerDouble();
    const { app, container } = renderShell({ viewer });
    await row(feature('Sketch', 1));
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
    fireEvent.doubleClick(await row(feature('Sketch', 1)));
    await screen.findByText(t('sketch.status.full'), { selector: '.pm-note' });
    act(() => {
      fireEvent.keyDown(window, { key: 'l' });
    });
    const overlay = container.querySelector('canvas.overlay');
    if (!overlay) {
      throw new Error('no overlay canvas');
    }
    fireEvent.pointerDown(overlay, { button: 0, clientX: 0, clientY: 0 });
    fireEvent.pointerDown(overlay, { button: 0, clientX: 40, clientY: 0 });
    await waitFor(() => expect(transport.requestsOf('editSketch')).toHaveLength(1));
    const [batch] = transport.requestsOf('editSketch');
    expect(batch?.ops.map((op) => op.type)).toEqual(['addPoint', 'addPoint', 'addEntity', 'addConstraint']);
    expect(batch?.ops[3]).toEqual({
      type: 'addConstraint',
      constraint: { type: 'horizontalLine', line: { type: 'created', op: 2, index: 0 } },
    });
  });

  it('continues a line at the end the kernel named', async () => {
    const viewer = new ViewerDouble();
    const { container, transport } = renderShell({ viewer });
    fireEvent.doubleClick(await row(feature('Sketch', 1)));
    await screen.findByText(t('sketch.status.full'), { selector: '.pm-note' });
    act(() => {
      fireEvent.keyDown(window, { key: 'l' });
    });
    const overlay = container.querySelector('canvas.overlay');
    if (!overlay) {
      throw new Error('no overlay canvas');
    }
    fireEvent.pointerDown(overlay, { button: 0, clientX: 0, clientY: 0 });
    fireEvent.pointerDown(overlay, { button: 0, clientX: 40, clientY: 0 });
    fireEvent.pointerDown(overlay, { button: 0, clientX: 40, clientY: 40 });
    await waitFor(() => expect(transport.requestsOf('editSketch')).toHaveLength(2));
    const [first, second] = transport.requestsOf('editSketch').map((body) => body.ops);
    const firstId = transport.requests.find((request) => request.body.type === 'editSketch')?.id ?? 0;
    expect(second?.[1]).toMatchObject({
      type: 'addEntity',
      geometry: { type: 'line', start: { type: 'name', name: CREATED_NAMES * firstId + 1 } },
    });
    expect(first).toHaveLength(4);
  });

  it('opens the context menu on a right click that does not move', async () => {
    const viewer = new ViewerDouble();
    const { container } = renderShell({ viewer });
    await row(feature('Sketch', 1));
    const overlay = container.querySelector('canvas.overlay');
    if (!overlay) {
      throw new Error('no overlay canvas');
    }
    fireEvent.pointerDown(overlay, { button: 2, clientX: 10, clientY: 10 });
    fireEvent.pointerUp(overlay, { button: 2, clientX: 40, clientY: 10 });
    expect(screen.queryByRole('menu')).toBeNull();
    fireEvent.pointerDown(overlay, { button: 2, clientX: 10, clientY: 10 });
    fireEvent.pointerUp(overlay, { button: 2, clientX: 11, clientY: 10 });
    expect(screen.getByRole('menu').textContent).toContain(t('command.fit'));
  });

  it('shows that the browser cannot run the 3D view', async () => {
    renderShell({ viewer: 'unavailable' });
    expect(await screen.findByText(t('viewport.unavailable'))).toBeDefined();
  });

  it('runs a command by its shortcut', async () => {
    const viewer = new ViewerDouble();
    renderShell({ viewer });
    await row(feature('Sketch', 1));
    act(() => {
      fireEvent.keyDown(window, { key: 's' });
    });
    expect(await screen.findByText(t('sketch.placement'))).toBeDefined();
    expect(viewer.pickable).toEqual(['basePlane', 'face']);
  });
});
