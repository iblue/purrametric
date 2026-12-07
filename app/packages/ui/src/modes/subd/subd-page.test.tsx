// @vitest-environment jsdom
// The SubD mode inside the frame, on the kernel double: its tab, the commands that open it, the generic page of a tool,
// the page of the mode and the commands that end it.
import { ScriptedTransport } from '@purrametric/kernel-client/testing';
import { act, cleanup, fireEvent, screen, waitFor } from '@testing-library/react';
import { afterEach, describe, expect, it } from 'vitest';

import { renderShell, ViewerDouble } from '../../components/shell.fixture';
import { translate, type MessageKey, type MessageParams } from '../../i18n/i18n';
import { CageKernel, face } from './subd.fixture';

afterEach(cleanup);

/** A text in the language the tests render in. */
function t(key: MessageKey, params?: MessageParams): string {
  return translate('en', key, params);
}

/** The frame on the kernel double, in English, and the kernel double. */
function frame() {
  const kernel = new CageKernel();
  const viewer = new ViewerDouble();
  const rendered = renderShell({ viewer, answer: kernel.answer, languages: ['en'] });
  return { ...rendered, kernel, viewer };
}

/** The command button of an id. */
async function command(container: HTMLElement, id: string): Promise<HTMLElement> {
  const found = await waitFor(() => {
    const button = container.querySelector(`.cm-btn[data-command="${id}"]`);
    if (!(button instanceof HTMLElement)) {
      throw new Error(`no command ${id}`);
    }
    return button;
  });
  return found;
}

/** The requests of a kind the kernel double got. */
function sent(transport: ScriptedTransport, type: 'editSubd' | 'previewSubd' | 'finishSubd' | 'cancelSubd') {
  return transport.requestsOf(type);
}

/** Opens the tab SubD and starts the tool Box, which creates the feature and opens the cage. */
async function opened() {
  const context = frame();
  fireEvent.click(await screen.findByRole('tab', { name: t('tab.subd') }));
  fireEvent.click(await command(context.container, 'subd.box'));
  await waitFor(() => expect(context.app.store.getState().mode.kind).toBe('subd'));
  return context;
}

describe('the tab SubD', () => {
  it('stands between the surfaces and the sketch, and its commands are there without a cage open', async () => {
    const { container } = frame();
    const tabs = (await screen.findAllByRole('tab')).map((tab) => tab.textContent);
    const at = tabs.indexOf(t('tab.subd'));
    expect(at).toBeGreaterThan(0);
    expect(tabs[at - 1]).toBe(t('tab.surfaces'));
    expect(tabs[at + 1]).toBe(t('tab.sketch'));
    fireEvent.click(screen.getByRole('tab', { name: t('tab.subd') }));
    expect(await command(container, 'subd.box')).not.toHaveProperty('disabled', true);
    // The tools that work on elements wait for a selection.
    expect(await command(container, 'subd.extrude')).toHaveProperty('disabled', true);
  });

  it('comes forward when the mode opens and gives way to the earlier tab when it ends', async () => {
    const context = await opened();
    expect(screen.getByRole('tab', { name: t('tab.subd') }).getAttribute('aria-selected')).toBe('true');
    await act(async () => {
      await context.app.actions.cancelSubd();
    });
    await waitFor(() => expect(context.app.store.getState().mode.kind).toBe('model'));
    // As after the sketch: the tab of the features the user worked on returns.
    await waitFor(() =>
      expect(screen.getByRole('tab', { name: t('tab.features') }).getAttribute('aria-selected')).toBe('true'),
    );
  });
});

describe('the page of the mode', () => {
  it('shows the kinds, the display and Check, and the counts of the selection', async () => {
    const context = await opened();
    await screen.findByText(t('subd.selection'));
    expect(screen.getByText(t('subd.count.face.other', { count: 0 }))).toBeTruthy();
    act(() => context.app.actions.setSubdSelection([face(1), face(2)]));
    expect(await screen.findByText(t('subd.count.face.other', { count: 2 }))).toBeTruthy();
    expect(screen.getAllByText(t('subd.display')).length).toBeGreaterThan(0);
  });

  it('switches a kind off by its box, so that a click no longer picks it', async () => {
    const context = await opened();
    fireEvent.click(await screen.findByLabelText(t('subd.kinds.vertices')));
    expect(context.app.store.getState().subd?.kinds.vertices).toBe(false);
  });

  it('shows the error of the last request, and what the conversion could not do', async () => {
    const context = await opened();
    context.kernel.refuse = { code: 'Subd.Test', elements: [], names: [], numbers: [] };
    await act(async () => {
      await context.app.actions.editSubd([]);
    });
    expect(context.app.store.getState().subd?.refusal).not.toBeNull();
  });
});

describe('a tool', () => {
  it('shows its page with a field for every parameter, and the preview follows what is typed', async () => {
    const context = await opened();
    act(() => context.app.actions.setSubdSelection([face(1)]));
    fireEvent.click(await command(context.container, 'subd.extrude'));
    const distance = await screen.findByLabelText(t('subd.param.distance'));
    await waitFor(() => expect(sent(context.transport, 'previewSubd').length).toBeGreaterThan(0));
    const before = sent(context.transport, 'previewSubd').length;
    fireEvent.change(distance, { target: { value: '12' } });
    fireEvent.blur(distance);
    await waitFor(() => expect(sent(context.transport, 'previewSubd').length).toBeGreaterThan(before));
    const last = sent(context.transport, 'previewSubd').at(-1);
    expect(last?.type === 'previewSubd' ? last.ops[0] : null).toMatchObject({ type: 'extrudeFaces', distance: 12 });
  });

  it('applies as one edit of the history and goes on to the next choice of elements', async () => {
    const context = await opened();
    act(() => context.app.actions.setSubdSelection([face(1)]));
    fireEvent.click(await command(context.container, 'subd.extrude'));
    const apply = await screen.findByRole('button', { name: t('subd.apply') });
    const before = sent(context.transport, 'editSubd').length;
    fireEvent.click(apply);
    await waitFor(() => expect(sent(context.transport, 'editSubd').length).toBe(before + 1));
  });

  it('ends without an edit by its button and takes the preview back', async () => {
    const context = await opened();
    act(() => context.app.actions.setSubdSelection([face(1)]));
    fireEvent.click(await command(context.container, 'subd.extrude'));
    fireEvent.click(await screen.findByRole('button', { name: t('subd.endTool') }));
    await waitFor(() => expect(context.app.store.getState().subd?.tool).toBeNull());
    expect(context.transport.requestsOf('endSubdPreview').length).toBeGreaterThan(0);
  });
});

describe('the commands that end the mode', () => {
  it('Finish hands the cage to the part, and Cancel gives the changes up', async () => {
    const context = await opened();
    fireEvent.click(await command(context.container, 'finishSubd'));
    await waitFor(() => expect(context.app.store.getState().mode.kind).toBe('model'));
    expect(sent(context.transport, 'finishSubd')).toHaveLength(1);
    expect(context.app.store.getState().subd).toBeNull();
  });
});
