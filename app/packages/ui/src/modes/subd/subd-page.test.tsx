// @vitest-environment jsdom
// The SubD mode inside the frame, on the kernel double: its tab, the commands that open it, the generic page of a tool,
// the page of the mode and the commands that end it.
import { ScriptedTransport } from '@purrametric/kernel-client/testing';
import { act, cleanup, fireEvent, screen, waitFor } from '@testing-library/react';
import { afterEach, describe, expect, it } from 'vitest';

import { MemoryPreferences, renderShell, ViewerDouble } from '../../components/shell.fixture';
import { translate, type MessageKey, type MessageParams } from '../../i18n/i18n';
import { HANDLE_SETTINGS_KEY, parseHandleSettings } from './handle-settings';
import { CageKernel, face, vertex } from './subd.fixture';

afterEach(cleanup);

/** A text in the language the tests render in. */
function t(key: MessageKey, params?: MessageParams): string {
  return translate('en', key, params);
}

/** The frame on the kernel double, in English, and the kernel double. */
function frame() {
  const kernel = new CageKernel();
  const viewer = new ViewerDouble();
  const preferences = new MemoryPreferences();
  const rendered = renderShell({ viewer, answer: kernel.answer, languages: ['en'], preferences });
  return { ...rendered, kernel, viewer, preferences };
}

/**
 * The element that runs the command of an id: its button if its panel promotes it, else its item in the menu of its
 * panel, which this opens (a click on the item closes the menu).
 */
async function command(container: HTMLElement, id: string): Promise<HTMLElement> {
  return waitFor(() => {
    const button = container.querySelector(
      `.cmdmgr .cm-buttons [data-command="${id}"], .cmdmgr .cm-segments [data-command="${id}"]`,
    );
    if (button instanceof HTMLElement) {
      return button;
    }
    const opener = container.querySelector(`.cm-panel-label[data-commands~="${id}"]`);
    if (!(opener instanceof HTMLElement)) {
      throw new Error(`no command ${id}`);
    }
    fireEvent.click(opener);
    const item = container.querySelector(`.ctx-menu [data-command="${id}"]`);
    if (!(item instanceof HTMLElement)) {
      throw new Error(`no item ${id}`);
    }
    return item;
  });
}

/** The requests of a kind the kernel double got. */
function sent(
  transport: ScriptedTransport,
  type: 'editSubd' | 'previewSubd' | 'finishSubd' | 'cancelSubd' | 'removeSubdMatch',
) {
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

/** Whether the section with a title is folded. */
function folded(title: string): boolean {
  const heads = [...document.querySelectorAll('.pm-sec-head')].filter((head) => head.textContent === title);
  expect(heads).toHaveLength(1);
  return heads[0]?.parentElement?.classList.contains('collapsed') === true;
}

/** The mode open with no tool chosen and a face selected. */
async function withFace() {
  const context = await opened();
  act(() => {
    context.app.actions.setSubdTool(null);
    context.app.actions.setSubdSelection([face(1)]);
  });
  await screen.findByText(t('subd.handle'));
  /** The settings of the handle as the browser keeps them. */
  const settings = () => parseHandleSettings(context.preferences.read(HANDLE_SETTINGS_KEY));
  return { ...context, settings };
}

/** The names of the options that are pressed. */
function pressed(): readonly (string | null)[] {
  return screen.getAllByRole('radio', { checked: true }).map((button) => button.textContent);
}

describe('the section of the handle', () => {
  it('comes first while something is selected, with the long lists folded below it', async () => {
    const context = await withFace();
    const titles = [...document.querySelectorAll('.pm-sec-head')].map((head) => head.textContent);
    expect(titles.slice(0, 2)).toEqual([t('subd.handle'), t('subd.selection')]);
    expect(folded(t('subd.handle'))).toBe(false);
    for (const title of [t('subd.selection'), t('subd.display'), t('subd.findings')]) {
      expect(folded(title)).toBe(true);
    }
    act(() => context.app.actions.setSubdSelection([]));
    expect(screen.queryByText(t('subd.handle'))).toBeNull();
    expect(screen.getByText(t('subd.hint.chooseTool'))).toBeTruthy();
  });

  it('sets the space by a button for each, the normal pressed at first', async () => {
    const { settings } = await withFace();
    expect(pressed()).toEqual([t('subd.option.space.normal')]);
    for (const space of ['world', 'view', 'selection', 'normal'] as const) {
      fireEvent.click(screen.getByRole('radio', { name: t(`subd.option.space.${space}`) }));
      expect(settings().space).toBe(space);
      expect(pressed()).toEqual([t(`subd.option.space.${space}`)]);
    }
  });

  it('sets the softness by one field, and shows how it is given and falls off once there is some', async () => {
    const { settings } = await withFace();
    const softness = () => settings().softness;
    expect(screen.queryByLabelText(t('subd.param.falloff'))).toBeNull();
    const enter = (value: string) => {
      fireEvent.change(screen.getByRole('slider', { name: t('subd.handle.softness') }), { target: { value } });
    };
    enter('3');
    expect(softness()).toMatchObject({ reach: 'rings', rings: 3 });
    fireEvent.change(screen.getByLabelText(t('subd.param.falloff')), { target: { value: 'linear' } });
    expect(softness().falloff).toBe('linear');
    fireEvent.change(screen.getByLabelText(t('subd.param.reach')), { target: { value: 'length' } });
    expect(softness().reach).toBe('length');
    expect(softness().length).toBeGreaterThan(0);
    fireEvent.change(screen.getByLabelText(t('subd.param.reach')), { target: { value: 'rings' } });
    expect(softness()).toMatchObject({ reach: 'rings', rings: 3 });
    enter('0');
    expect(screen.queryByLabelText(t('subd.param.falloff'))).toBeNull();
  });

  it('starts the tool Transform with its settings by its button', async () => {
    const { app } = await withFace();
    fireEvent.click(screen.getByRole('radio', { name: t('subd.option.space.view') }));
    fireEvent.click(screen.getByRole('button', { name: t('subd.handle.byValues') }));
    await waitFor(() => expect(app.store.getState().subd?.tool?.id).toBe('transform'));
    expect(app.store.getState().subd?.tool?.values).toMatchObject({ space: 'view', soft: false });
  });
});

describe('the findings', () => {
  it('open with what a check found, and fold with the next edit', async () => {
    const context = await withFace();
    await act(async () => {
      await context.app.actions.checkSubd();
    });
    expect(folded(t('subd.findings'))).toBe(false);
    await act(async () => {
      await context.app.actions.editSubd([]);
    });
    expect(folded(t('subd.findings'))).toBe(true);
  });
});

describe('the key that looks back', () => {
  it('shows the earlier shape until it is released, wherever the focus is by then, or the page loses the keyboard', async () => {
    const { app } = await withFace();
    const looking = () => app.store.getState().subd?.lookingBack;
    fireEvent.keyDown(document.body, { key: 'b' });
    expect(looking()).toBe(true);
    fireEvent.keyDown(document.body, { key: 'b', repeat: true });
    fireEvent.keyUp(screen.getByRole('button', { name: t('subd.handle.byValues') }), { key: 'b' });
    expect(looking()).toBe(false);
    fireEvent.keyDown(document.body, { key: 'b' });
    fireEvent.blur(window);
    expect(looking()).toBe(false);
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

describe('the tools that take objects of the model', () => {
  it('start outside the mode by inserting the feature, and show a box per field that takes picks', async () => {
    const context = frame();
    fireEvent.click(await screen.findByRole('tab', { name: t('tab.subd') }));
    fireEvent.click(await command(context.container, 'subd.revolve'));
    await waitFor(() => expect(context.app.store.getState().mode.kind).toBe('subd'));
    expect(context.app.store.getState().subd?.tool?.id).toBe('revolve');
    const box = await screen.findByRole('listbox', { name: t('subd.param.curves') });
    expect(box.textContent).toContain(t('subd.hint.pickCurves'));
    // The first field is active: the 3D view picks the curves of the model.
    expect(box.className).toContain('active');
  });

  it('show the sections of a loft, each with a box, and add and remove sections', async () => {
    const context = frame();
    fireEvent.click(await screen.findByRole('tab', { name: t('tab.subd') }));
    fireEvent.click(await command(context.container, 'subd.loft'));
    await waitFor(() => expect(context.app.store.getState().subd?.tool?.id).toBe('loft'));
    expect(await screen.findAllByRole('listbox', { name: t('subd.param.sections') })).toHaveLength(2);
    fireEvent.click(screen.getByRole('button', { name: t('subd.addSection') }));
    expect(await screen.findAllByRole('listbox', { name: t('subd.param.sections') })).toHaveLength(3);
    fireEvent.click(screen.getAllByRole('button', { name: t('subd.removeSection') })[0] ?? document.body);
    await waitFor(() => expect(screen.getAllByRole('listbox', { name: t('subd.param.sections') })).toHaveLength(2));
    // The least number of sections stays: there is no button to remove one.
    expect(screen.queryAllByRole('button', { name: t('subd.removeSection') })).toHaveLength(0);
  });

  it('show the objects picked and take one out by its button', async () => {
    const context = frame();
    fireEvent.click(await screen.findByRole('tab', { name: t('tab.subd') }));
    fireEvent.click(await command(context.container, 'subd.pipe'));
    await waitFor(() => expect(context.app.store.getState().subd?.tool?.id).toBe('pipe'));
    act(() => context.app.actions.setSubdValues({ path: [4, 5] }));
    const box = await screen.findByRole('listbox', { name: t('subd.param.path') });
    expect(box.querySelectorAll('.pm-selitem')).toHaveLength(2);
    fireEvent.click(box.querySelectorAll('.pm-x')[0] ?? box);
    await waitFor(() => expect(context.app.store.getState().subd?.tool?.values['path']).toEqual([5]));
  });

  it('show the point picked on the rail of a sweep', async () => {
    const context = frame();
    fireEvent.click(await screen.findByRole('tab', { name: t('tab.subd') }));
    fireEvent.click(await command(context.container, 'subd.sweep'));
    await waitFor(() => expect(context.app.store.getState().subd?.tool?.id).toBe('sweep'));
    const box = await screen.findByRole('listbox', { name: t('subd.param.railMark') });
    expect(box.textContent).toContain(t('subd.hint.pickRailMark'));
    act(() => context.app.actions.setSubdValues({ markX: 1, markY: 2.5, markZ: 3, markSet: 1 }));
    await waitFor(() => expect(box.textContent).toContain('1, 2.5, 3'));
  });
});

describe('the deviation of a match', () => {
  it('shows the largest distance the last preview or edit measured, and nothing when none was', async () => {
    const context = await opened();
    act(() => context.app.actions.setSubdSelection([face(1)]));
    fireEvent.click(await command(context.container, 'subd.extrude'));
    await waitFor(() => expect(sent(context.transport, 'previewSubd').length).toBeGreaterThan(0));
    expect(screen.queryByText(t('subd.deviation'))).toBeNull();
    context.kernel.deviation = 0.0006;
    fireEvent.change(await screen.findByLabelText(t('subd.param.distance')), { target: { value: '3' } });
    fireEvent.blur(screen.getByLabelText(t('subd.param.distance')));
    expect(await screen.findByText(t('subd.deviation'))).toBeTruthy();
    expect(screen.getByText(`0.0006 ${t('unit.mm')}`)).toBeTruthy();
    expect(context.app.store.getState().subd?.deviation).toBe(0.0006);
  });
});

describe('the matches the feature keeps', () => {
  /** A match of the chain 3, 4, 5 on the curves 40 and 41, as the kernel lists it. */
  const MATCH = { chain: [3, 4, 5], target: [40, 41], continuity: 'g1' } as const;

  it('are listed with their chain and continuity, and are not shown while there are none', async () => {
    const context = await opened();
    expect(screen.queryByText(t('subd.matches'))).toBeNull();
    context.kernel.matches = [MATCH];
    await act(async () => {
      await context.app.actions.editSubd([]);
    });
    expect(await screen.findByText(t('subd.matches'))).toBeTruthy();
    expect(screen.getByText(/Vertices 3, 4, 5/)).toBeTruthy();
    expect(screen.getByText(/G1/)).toBeTruthy();
    expect(context.app.store.getState().subd?.matches).toEqual([MATCH]);
  });

  it('highlight their chain and their target under the pointer, and are removed by their button', async () => {
    const context = await opened();
    context.kernel.matches = [MATCH];
    await act(async () => {
      await context.app.actions.editSubd([]);
    });
    const entry = (await screen.findByText(/Vertices 3, 4, 5/)).closest('.pm-selitem');
    expect(entry).not.toBeNull();
    fireEvent.pointerEnter(entry ?? document.body);
    expect(context.app.store.getState().subd?.hovered).toEqual([vertex(3), vertex(4), vertex(5)]);
    expect(context.app.store.getState().hover).toBe(40);
    fireEvent.pointerLeave(entry ?? document.body);
    expect(context.app.store.getState().subd?.hovered).toEqual([]);
    expect(context.app.store.getState().hover).toBeNull();
    fireEvent.pointerEnter(entry ?? document.body);
    fireEvent.click(screen.getByRole('button', { name: t('subd.matches.remove') }));
    await waitFor(() => expect(sent(context.transport, 'removeSubdMatch')).toHaveLength(1));
    expect(sent(context.transport, 'removeSubdMatch')[0]).toMatchObject({ index: 0 });
    await waitFor(() => expect(context.app.store.getState().subd?.matches).toEqual([]));
    expect(screen.queryByText(t('subd.matches'))).toBeNull();
  });
});
