// @vitest-environment jsdom
// The command toolbar as the frame shows it: the panels of a tab with their promoted buttons, the menu under the name
// of a panel, the command last run from a menu, the search of commands, and the keys that move through a menu.
import { act, cleanup, fireEvent, screen, waitFor, within } from '@testing-library/react';
import userEvent from '@testing-library/user-event';
import { afterEach, describe, expect, it } from 'vitest';

import { RECENT_COMMANDS_KEY } from '../commands/recent-commands';
import { COMMAND_TAB_PANELS, commandById } from '../commands/registry';
import { type MessageKey, type MessageParams, translate } from '../i18n/i18n';
import { openSketchShell } from '../modes/sketch/sketch-shell.fixture';
import type { Preferences } from '../ui-store';
import { MemoryPreferences, renderShell, ViewerDouble } from './shell.fixture';

afterEach(cleanup);

/** A text in the language the tests render in. */
function t(key: MessageKey, params?: MessageParams): string {
  return translate('en', key, params);
}

/** The frame in English, once the part is shown. */
async function frame(options: { readonly preferences?: Preferences } = {}) {
  const rendered = renderShell({ viewer: new ViewerDouble(), languages: ['en'], ...options });
  await screen.findByText(`${t('token.Sketch')} 1`);
  return rendered;
}

/** The panel of the bar by the name it stands under. */
function panelNamed(name: string): HTMLElement {
  return screen.getByRole('group', { name });
}

/** The ids of the commands a panel shows as buttons, in order. */
function shown(name: string): readonly (string | undefined)[] {
  return [
    ...panelNamed(name).querySelectorAll<HTMLElement>('.cm-buttons [data-command], .cm-segments [data-command]'),
  ].map((button) => button.dataset['command']);
}

/** The button under the name of a panel, which opens its menu. */
function nameOf(name: string): HTMLElement {
  return within(panelNamed(name)).getByRole('button', { name: t('panel.menu', { panel: name }) });
}

/** A value the test relies on to be there. */
function must<T>(value: T | null | undefined): T {
  if (value === null || value === undefined) {
    throw new Error('the test expects a value');
  }
  return value;
}

/** The ids of the commands of the open menu, in order. */
function itemIds(menu: HTMLElement): readonly (string | undefined)[] {
  return within(menu)
    .getAllByRole('menuitem')
    .map((item) => item.dataset['command']);
}

/** The field of the search, if it is open. */
function searchField(): HTMLElement | null {
  return screen.queryByRole('combobox', { name: t('command.searchCommands') });
}

/** The matches the search lists. */
function matches(): readonly HTMLElement[] {
  return within(screen.getByRole('listbox', { name: t('search.results') })).getAllByRole('option');
}

describe('the panels of a tab', () => {
  it('show the promoted commands of each panel as buttons under the name of the panel', async () => {
    await frame();
    expect(shown(t('panel.create'))).toEqual(['extrude', 'revolve', 'sweep']);
    expect(shown(t('panel.sketch'))).toEqual(['sketch']);
    expect(shown(t('panel.modify'))).toEqual(['fillet', 'chamfer', 'hollow']);
    expect(within(panelNamed(t('panel.create'))).queryByRole('button', { name: t('token.Loft') })).toBeNull();
  });

  it('name every button by its command, and every name of a panel by its panel and that it opens a menu', async () => {
    await frame();
    expect(within(panelNamed(t('panel.create'))).getByRole('button', { name: t('token.Extrude') })).toBeDefined();
    const opener = nameOf(t('panel.create'));
    expect(opener.getAttribute('aria-haspopup')).toBe('menu');
    expect(opener.getAttribute('aria-expanded')).toBe('false');
    expect(opener.textContent).toBe(t('panel.create'));
  });

  it('show the tab that is in front, and its panels only', async () => {
    await frame();
    expect(screen.queryByRole('group', { name: t('panel.boundary') })).toBeNull();
    fireEvent.click(screen.getByRole('tab', { name: t('tab.surfaces') }));
    expect(shown(t('panel.boundary'))).toEqual(['planarSurface', 'meowNurbs']);
    expect(screen.queryByRole('group', { name: t('panel.symmetry') })).toBeNull();
  });

  it('show the display of a cage and its kinds of elements as segmented controls', async () => {
    await frame();
    fireEvent.click(screen.getByRole('tab', { name: t('tab.subd') }));
    expect(shown(t('panel.display'))).toEqual(['subd.displayBox', 'subd.displayBoth', 'subd.displaySmooth']);
    expect(panelNamed(t('panel.display')).querySelectorAll('.cm-seg')).toHaveLength(3);
    expect(shown(t('panel.select'))).toEqual(['subd.kindVertices', 'subd.kindEdges', 'subd.kindFaces']);
    // Each segment keeps the name of its command.
    expect(
      within(panelNamed(t('panel.display'))).getByRole('button', { name: t('subd.cmd.displayBox') }),
    ).toBeDefined();
  });
});

describe('the menu of a panel', () => {
  it('lists every command of the panel by its name, in sections, when its name is pressed', async () => {
    await frame();
    fireEvent.click(nameOf(t('panel.create')));
    const menu = screen.getByRole('menu', { name: t('panel.create') });
    expect(itemIds(menu)).toEqual(['extrude', 'revolve', 'sweep', 'loft', 'hole', 'rib']);
    expect(nameOf(t('panel.create')).getAttribute('aria-expanded')).toBe('true');
  });

  it('lists the commands of the panels that hold many in columns, a section each', async () => {
    await frame();
    fireEvent.click(screen.getByRole('tab', { name: t('tab.subd') }));
    fireEvent.click(nameOf(t('panel.modify')));
    const menu = screen.getByRole('menu', { name: t('panel.modify') });
    expect(menu.classList.contains('ctx-columns')).toBe(true);
    const columns = within(menu).getAllByRole('group');
    expect(columns).toHaveLength(3);
    expect(within(must(columns[0])).getByRole('menuitem', { name: t('subd.cmd.extrude') })).toBeDefined();
    expect(within(must(columns[1])).getByRole('menuitem', { name: t('subd.cmd.fillHole') })).toBeDefined();
  });

  it('shows each command with its icon, its shortcut and whether it is enabled', async () => {
    await frame();
    fireEvent.click(screen.getByRole('tab', { name: t('tab.subd') }));
    fireEvent.click(nameOf(t('panel.modify')));
    const menu = screen.getByRole('menu', { name: t('panel.modify') });
    const del = within(menu).getByRole('menuitem', { name: new RegExp(t('subd.cmd.delete')) });
    expect(del.querySelector('svg')).not.toBeNull();
    expect(del.textContent).toContain(t('key.delete'));
    // No cage is open: the tools that work on a selection are not enabled, the ones that create are.
    expect(del.getAttribute('aria-disabled')).toBe('true');
    fireEvent.click(nameOf(t('panel.create')));
  });

  it('closes by Escape and gives the focus back to the name of the panel', async () => {
    await frame();
    fireEvent.click(nameOf(t('panel.create')));
    const first = screen.getByRole('menuitem', { name: t('token.Extrude') });
    expect(document.activeElement).toBe(first);
    fireEvent.keyDown(first, { key: 'Escape' });
    expect(screen.queryByRole('menu')).toBeNull();
    expect(document.activeElement).toBe(nameOf(t('panel.create')));
  });

  it('closes by a press beside it, without running anything', async () => {
    const { transport } = await frame();
    fireEvent.click(nameOf(t('panel.create')));
    const edits = transport.requestsOf('edit').length;
    fireEvent.pointerDown(must(document.querySelector('.ctx-back')));
    expect(screen.queryByRole('menu')).toBeNull();
    expect(transport.requestsOf('edit')).toHaveLength(edits);
  });

  it('opens with Enter and Space on the name of the panel, and takes the focus to its first enabled command', async () => {
    await frame();
    const user = userEvent.setup();
    nameOf(t('panel.create')).focus();
    await user.keyboard('{Enter}');
    expect(document.activeElement).toBe(screen.getByRole('menuitem', { name: t('token.Extrude') }));
    await user.keyboard('{Escape}');
    expect(screen.queryByRole('menu')).toBeNull();
    await user.keyboard(' ');
    expect(screen.getByRole('menu', { name: t('panel.create') })).toBeDefined();
  });

  it('moves with the arrow keys through the enabled commands, and runs the one in focus by Enter', async () => {
    const { app } = await frame();
    const user = userEvent.setup();
    nameOf(t('panel.create')).focus();
    await user.keyboard('{Enter}');
    await user.keyboard('{ArrowDown}{ArrowDown}');
    expect(document.activeElement).toBe(screen.getByRole('menuitem', { name: t('token.Sweep') }));
    await user.keyboard('{ArrowUp}');
    expect(document.activeElement).toBe(screen.getByRole('menuitem', { name: t('token.Revolve') }));
    await user.keyboard('{End}');
    expect(document.activeElement).toBe(screen.getByRole('menuitem', { name: t('token.Rib') }));
    await user.keyboard('{Home}{Enter}');
    expect(screen.queryByRole('menu')).toBeNull();
    await waitFor(() => expect(app.store.getState().mode.kind).toBe('editFeature'));
  });

  it('keeps the keys of the menu from running the shortcuts of commands', async () => {
    await frame();
    const user = userEvent.setup();
    nameOf(t('panel.create')).focus();
    await user.keyboard('{Enter}');
    // `s` is the key of the search; it belongs to the menu while the menu is open.
    await user.keyboard('s');
    expect(searchField()).toBeNull();
  });

  it('does not run a command that is not enabled, nor close the menu for it', async () => {
    await frame();
    fireEvent.click(screen.getByRole('tab', { name: t('tab.subd') }));
    fireEvent.click(nameOf(t('panel.modify')));
    const del = screen.getByRole('menuitem', { name: new RegExp(t('subd.cmd.delete')) });
    fireEvent.click(del);
    expect(screen.getByRole('menu', { name: t('panel.modify') })).toBeDefined();
  });
});

describe('a tool of the sketcher chosen on the bar', () => {
  /** The panels of the tab of the sketch, each with the tools in its menu. */
  const panels = COMMAND_TAB_PANELS.sketch.map((panel) => ({
    name: t(panel.label),
    tools: panel.sections.flat().filter((id) => id.startsWith('tool.')),
  }));

  it('leaves the keys to the view, from the menu of its panel and from its button', async () => {
    await openSketchShell();
    for (const { name, tools } of panels) {
      for (const id of tools) {
        fireEvent.click(nameOf(name));
        const item = within(screen.getByRole('menu', { name })).getByRole('menuitem', {
          name: t(commandById(id).label),
        });
        fireEvent.click(item);
        expect(screen.queryByRole('menu')).toBeNull();
        expect([id, document.activeElement]).toEqual([id, document.body]);
        // It is the first button of the panel now, or was a button before.
        const button = within(panelNamed(name)).getByRole('button', { name: t(commandById(id).label) });
        expect([id, button.getAttribute('aria-pressed')]).toEqual([id, 'true']);
        button.focus();
        fireEvent.click(button);
        expect([id, document.activeElement]).toEqual([id, document.body]);
      }
    }
    expect(panels.flatMap(({ tools }) => tools)).toHaveLength(28);
  });

  it('is the only kind of command that does: a switch gives the focus back to the name of its panel', async () => {
    await openSketchShell();
    const aids = t('panel.aids');
    fireEvent.click(nameOf(aids));
    fireEvent.click(screen.getByRole('menuitem', { name: t('command.grid') }));
    expect(document.activeElement).toBe(nameOf(aids));
  });
});

/** Runs Loft from the menu of the panel Create. */
function runLoft(): void {
  fireEvent.click(nameOf(t('panel.create')));
  fireEvent.click(screen.getByRole('menuitem', { name: t('token.Loft') }));
}

describe('the command last run from a menu', () => {
  it('becomes the first button of its panel, and the last of the promoted ones makes room for it', async () => {
    await frame();
    runLoft();
    expect(shown(t('panel.create'))).toEqual(['loft', 'extrude', 'revolve']);
  });

  it('is kept per tab: the other tab of features keeps its own', async () => {
    await frame();
    runLoft();
    fireEvent.click(screen.getByRole('tab', { name: t('tab.surfaces') }));
    expect(shown(t('panel.create'))).toEqual(['extrude', 'revolve', 'sweep']);
  });

  it('is not changed by a click on a promoted button', async () => {
    await frame();
    fireEvent.click(within(panelNamed(t('panel.create'))).getByRole('button', { name: t('token.Revolve') }));
    expect(shown(t('panel.create'))).toEqual(['extrude', 'revolve', 'sweep']);
  });

  it('is kept across a reload, as the other settings of the page are', async () => {
    const preferences = new MemoryPreferences();
    await frame({ preferences });
    runLoft();
    expect(JSON.parse(preferences.read(RECENT_COMMANDS_KEY) ?? 'null')).toEqual({ features: { shapes: 'loft' } });
    cleanup();
    await frame({ preferences });
    expect(shown(t('panel.create'))).toEqual(['loft', 'extrude', 'revolve']);
  });

  it('leaves a panel with a segmented control as it is', async () => {
    await frame();
    fireEvent.click(screen.getByRole('tab', { name: t('tab.subd') }));
    fireEvent.click(nameOf(t('panel.display')));
    fireEvent.click(screen.getByRole('menuitem', { name: t('subd.cmd.displaySmooth') }));
    expect(shown(t('panel.display'))).toEqual(['subd.displayBox', 'subd.displayBoth', 'subd.displaySmooth']);
  });
});

/** Opens the search by its key and types a query. */
async function search(query: string) {
  const rendered = await frame();
  act(() => {
    fireEvent.keyDown(window, { key: 's' });
  });
  const field = await screen.findByRole('combobox', { name: t('command.searchCommands') });
  fireEvent.change(field, { target: { value: query } });
  return { ...rendered, field };
}

describe('the search of commands', () => {
  it('is a button at the right end of the tabs, which opens the field with the focus', async () => {
    await frame();
    expect(searchField()).toBeNull();
    fireEvent.click(screen.getByRole('button', { name: t('command.searchCommands') }));
    expect(document.activeElement).toBe(must(searchField()));
  });

  it('opens by the key S, and by no key while a text field has the focus', async () => {
    await frame();
    act(() => {
      fireEvent.keyDown(window, { key: 's' });
    });
    const field = await screen.findByRole('combobox', { name: t('command.searchCommands') });
    expect(document.activeElement).toBe(field);
    fireEvent.keyDown(field, { key: 'Escape' });
    expect(searchField()).toBeNull();
    // A name being typed is a text field: the key belongs to it.
    fireEvent.click(screen.getByTitle(t('title.renameTip')));
    const name = await screen.findByRole('textbox', { name: t('title.rename') });
    fireEvent.keyDown(name, { key: 's' });
    expect(searchField()).toBeNull();
  });

  it('lists the matching commands of every tab with the name of their tab, the best match first', async () => {
    await search('hole');
    const options = matches();
    expect(options[0]?.textContent).toContain(t('token.Hole'));
    expect(options[0]?.textContent).toContain(t('tab.features'));
    const fill = options.find((option) => option.textContent.includes(t('subd.cmd.fillHole')));
    expect(fill?.textContent).toContain(t('tab.subd'));
  });

  it('finds a command by what it is called elsewhere and shows that name beside its own', async () => {
    const { field } = await search('unstitch');
    expect(matches()[0]?.textContent).toContain(t('token.Unknit'));
    expect(matches()[0]?.textContent).toContain('Unstitch');
    // Found by its own name it shows no other.
    fireEvent.change(field, { target: { value: t('token.Unknit') } });
    expect(matches()[0]?.textContent).toContain(t('token.Unknit'));
    expect(matches()[0]?.textContent).not.toContain('Unstitch');
  });

  it('finds Transform by its name and its body operations ahead of tooltip matches', async () => {
    const { field } = await search('Copy');
    expect(matches()[0]?.textContent).toContain(t('search.transform'));
    for (const query of ['Transform', 'Move', 'Move and Copy', 'Copy Body', 'Move Bodies']) {
      fireEvent.change(field, { target: { value: query } });
      const results = matches().filter((option) => option.textContent.includes(t('search.transform')));
      expect(results).toHaveLength(1);
    }
  });

  it('greys out a command that is not enabled, and does not run it', async () => {
    const { app } = await search('fill hole');
    const [only] = matches();
    expect(only?.getAttribute('aria-disabled')).toBe('true');
    fireEvent.click(must(only));
    expect(app.store.getState().mode.kind).toBe('model');
    expect(searchField()).not.toBeNull();
  });

  it('starts at the first match that can run, past a better match that is not enabled', async () => {
    await search('check');
    const options = matches();
    // Check of the cage names the word, but no cage is open; the tooltip of Continuity names it and it is enabled.
    expect(options[0]?.getAttribute('aria-disabled')).toBe('true');
    expect(options[1]?.getAttribute('aria-disabled')).toBe('false');
    expect(options[0]?.getAttribute('aria-selected')).toBe('false');
    expect(options[1]?.getAttribute('aria-selected')).toBe('true');
  });

  it('runs the command in focus by Enter and closes, the one chosen by the arrow keys', async () => {
    const { app, field } = await search('hole');
    fireEvent.keyDown(field, { key: 'Enter' });
    await waitFor(() => expect(app.store.getState().mode.kind).toBe('editFeature'));
    expect(searchField()).toBeNull();
  });

  it('moves the one in focus with the arrow keys, wrapping around', async () => {
    const { field } = await search('hole');
    const count = matches().length;
    expect(count).toBeGreaterThan(1);
    expect(matches()[0]?.getAttribute('aria-selected')).toBe('true');
    fireEvent.keyDown(field, { key: 'ArrowUp' });
    expect(matches()[count - 1]?.getAttribute('aria-selected')).toBe('true');
    expect(field.getAttribute('aria-activedescendant')).toBe(`cm-search-option-${count - 1}`);
    fireEvent.keyDown(field, { key: 'ArrowDown' });
    expect(matches()[0]?.getAttribute('aria-selected')).toBe('true');
  });

  it('runs a command by a click on it', async () => {
    const { app } = await search('hole');
    fireEvent.click(must(matches()[0]));
    await waitFor(() => expect(app.store.getState().mode.kind).toBe('editFeature'));
    expect(searchField()).toBeNull();
  });

  it('says that no command matches, and closes by Escape', async () => {
    const { field } = await search('zzzz');
    expect(screen.getByRole('status').textContent).toBe(t('search.none', { query: 'zzzz' }));
    fireEvent.keyDown(field, { key: 'Escape' });
    expect(searchField()).toBeNull();
  });

  it('closes when the focus leaves it', async () => {
    const { field } = await search('hole');
    fireEvent.blur(field);
    expect(searchField()).toBeNull();
  });

  it('finds a command by the words of its tooltip, in the language of the page', async () => {
    await search('control cage');
    expect(matches().length).toBeGreaterThan(0);
  });

  it('leaves the key of the Sketch to Shift: S opens the search, Shift+S starts a sketch', async () => {
    const { app } = await frame();
    act(() => {
      fireEvent.keyDown(window, { key: 'S', shiftKey: true });
    });
    expect(await screen.findByText(t('sketch.placement'))).toBeDefined();
    expect(searchField()).toBeNull();
    expect(app.store.getState().mode.kind).toBe('editFeature');
  });
});
