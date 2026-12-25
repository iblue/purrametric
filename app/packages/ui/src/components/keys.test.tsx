// @vitest-environment jsdom
// The keys of the pages of the settings and of the modal dialogs: Enter and Escape on a page, and that the keyboard
// belongs to a dialog while it is open.
import { cleanup, fireEvent, screen, waitFor, within } from '@testing-library/react';
import { userEvent } from '@testing-library/user-event';
import { afterEach, describe, expect, it } from 'vitest';

import { type MessageKey, translate } from '../i18n/i18n';
import { answer, barCommand, renderShell } from './shell.fixture';

afterEach(cleanup);

/** A text in the language the tests render in (the browser prefers German). */
function t(key: MessageKey): string {
  return translate('de', key);
}

/** The frame with the page of the extrusion of the test part open. */
async function extrudePage() {
  const user = userEvent.setup();
  const rendered = renderShell();
  fireEvent.doubleClick(await screen.findByText(`${t('token.Extrude')} 1`));
  const field = await screen.findByRole('textbox', { name: (name) => name.startsWith(t('extrude.length')) });
  const pageOpen = () => rendered.app.store.getState().mode.kind === 'editFeature';
  return { ...rendered, user, field, pageOpen };
}

describe('the page of a feature', () => {
  it('is applied by Enter in a field, with what was typed', async () => {
    const { transport, user, field, pageOpen } = await extrudePage();
    await user.clear(field);
    await user.type(field, '15{Enter}');
    await waitFor(() => expect(pageOpen()).toBe(false));
    expect(transport.requestsOf('edit').map(({ edit }) => edit)).toMatchObject([
      { type: 'replace', spec: { extent: { end: { length: 15 } } } },
    ]);
  });

  it('stays open on Enter while a field shows an entry it does not take', async () => {
    const { transport, user, field, pageOpen } = await extrudePage();
    await user.clear(field);
    await user.type(field, '-3{Enter}');
    expect(pageOpen()).toBe(true);
    expect(transport.requestsOf('edit')).toEqual([]);
  });

  it('is cancelled by Escape in a field and anywhere else', async () => {
    const { app, transport, user, field, pageOpen } = await extrudePage();
    await user.type(field, '7{Escape}');
    await waitFor(() => expect(pageOpen()).toBe(false));
    fireEvent.doubleClick(await screen.findByText(`${t('token.Extrude')} 1`));
    await waitFor(() => expect(pageOpen()).toBe(true));
    fireEvent.keyDown(document.body, { key: 'Escape' });
    await waitFor(() => expect(app.store.getState().mode.kind).toBe('model'));
    expect(transport.requestsOf('edit')).toEqual([]);
  });

  it('takes the focus from the button that opened it, so that Enter does not press it again', async () => {
    const { app } = renderShell();
    await screen.findByText(`${t('token.Extrude')} 1`);
    const button = barCommand(t('token.Extrude'));
    button.focus();
    fireEvent.click(button);
    await waitFor(() => expect(app.store.getState().mode.kind).toBe('editFeature'));
    expect(document.activeElement?.className).toBe('pm-keyed');
  });

  it('is not applied by the Enter that is still held since it opened the page', async () => {
    const { pageOpen } = await extrudePage();
    fireEvent.keyDown(document.body, { key: 'Enter', repeat: true });
    expect(pageOpen()).toBe(true);
  });
});

describe('a modal dialog', () => {
  it('takes the focus, keeps Tab inside, and gives the focus back when it closes', async () => {
    const user = userEvent.setup();
    renderShell();
    await screen.findByText(`${t('token.Extrude')} 1`);
    const button = barCommand(t('command.equations'));
    await user.click(button);
    const dialog = await screen.findByRole('dialog');
    expect(dialog.contains(document.activeElement)).toBe(true);
    const first = document.activeElement;
    await user.tab({ shift: true });
    const last = document.activeElement;
    expect(dialog.contains(last)).toBe(true);
    expect(last).not.toBe(first);
    await user.tab();
    expect(document.activeElement).toBe(first);
    await user.keyboard('{Escape}');
    expect(screen.queryByRole('dialog')).toBeNull();
    expect(document.activeElement).toBe(button);
  });

  it('gives the focus back to the menu it was opened from', async () => {
    const user = userEvent.setup();
    renderShell();
    await screen.findByText(`${t('token.Extrude')} 1`);
    const menu = screen.getByRole('button', { name: t('menu.about') });
    menu.focus();
    await user.keyboard('{Enter}');
    fireEvent.click(await screen.findByRole('menuitem', { name: t('command.showVersion') }));
    const dialog = await screen.findByRole('dialog');
    expect(document.activeElement).toBe(within(dialog).getByRole('button', { name: t('common.close') }));
    await user.keyboard('{Enter}');
    expect(screen.queryByRole('dialog')).toBeNull();
    expect(document.activeElement).toBe(menu);
  });

  it('keeps the keys from the part behind it, wherever the focus is', async () => {
    const { app, transport } = renderShell();
    fireEvent.click(await screen.findByText(`${t('token.Extrude')} 1`));
    expect(app.store.getState().selection).not.toEqual([]);
    fireEvent.click(screen.getByRole('button', { name: t('menu.about') }));
    fireEvent.click(await screen.findByRole('menuitem', { name: t('command.showVersion') }));
    await screen.findByRole('dialog');
    for (const target of [document.activeElement ?? document.body, document.body]) {
      fireEvent.keyDown(target, { key: 'Delete' });
      fireEvent.keyDown(target, { key: 'z', ctrlKey: true });
    }
    expect(transport.requestsOf('edit')).toEqual([]);
    expect(transport.requestsOf('undo')).toEqual([]);
  });
});

describe('Ctrl+A', () => {
  it('selects every entity of the open sketch, and no text of the page', async () => {
    const point = { construction: false, defined: true, polylines: [], derivation: null, copy: null, instance: null };
    const entities = [
      { ...point, name: 30, geometry: { type: 'point' as const, point: 20 } },
      { ...point, name: 31, geometry: { type: 'point' as const, point: 21 } },
      // The copy of the first on the next turn of the flat follows its original.
      { ...point, name: 32, geometry: { type: 'point' as const, point: 22 }, copy: { of: 30, turn: 1 } },
    ];
    const { app } = renderShell({
      answer: (request) => {
        const answered = answer(request);
        return request.body.type === 'openSketch' && answered.kind === 'ok' && answered.body.type === 'sketch'
          ? { ...answered, body: { ...answered.body, sketch: { ...answered.body.sketch, entities } } }
          : answered;
      },
    });
    fireEvent.doubleClick(await screen.findByText(`${t('token.Sketch')} 1`));
    await waitFor(() => expect(app.store.getState().sketch).not.toBeNull());
    // Not cancelled is false: the browser would select all text.
    expect(fireEvent.keyDown(document.body, { key: 'a', ctrlKey: true })).toBe(false);
    expect(app.store.getState().selection).toEqual([30, 31]);
  });

  it('does nothing where nothing can be selected as a whole', async () => {
    const { app } = renderShell();
    await screen.findByText(`${t('token.Extrude')} 1`);
    expect(fireEvent.keyDown(document.body, { key: 'a', ctrlKey: true })).toBe(false);
    expect(app.store.getState().selection).toEqual([]);
  });
});
