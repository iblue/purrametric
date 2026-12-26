// @vitest-environment jsdom
// The frame on an assembly, on the kernel double: the tab Assembly in place of those of a part, the tree of the
// components with their states and the nested ones inside, the mates in their folder and under their components, the
// menu of a component acting on it, the bill of materials with its CSV, a page of the assembly in the left column (the
// page of a mate previewing it), the page of a check of interference with its list and the region of a pair, and the
// banner of a part edited in context.
import type { EarlierFiles } from '@purrametric/kernel-client';
import type { AssemblyRequest } from '@purrametric/protocol';
import { act, cleanup, fireEvent, screen, waitFor, within } from '@testing-library/react';
import { afterEach, describe, expect, it } from 'vitest';

import { barCommand, commandEnabled, renderShell, ViewerDouble } from '../components/shell.fixture';
import { type MessageKey, type MessageParams, translate } from '../i18n/i18n';
import { assemblyAnswer, BRACKET, MATE, MATE_KINDS } from './assembly.fixture';
import { CSV_LINE_END } from './bom';

afterEach(cleanup);

/** A text in English, the language the tests render in. */
function t(key: MessageKey, params?: MessageParams): string {
  return translate('en', key, params);
}

/** The frame with a new assembly the kernel double answers as the fixture's view, drawn by a viewer double. */
async function assemblyShell() {
  const viewer = new ViewerDouble();
  const rendered = renderShell({ languages: ['en'], answer: assemblyAnswer, viewer });
  await waitFor(() => expect(rendered.app.store.getState().part).not.toBeNull());
  await rendered.app.actions.newAssembly('Machine');
  const tree = await screen.findByRole('tree', { name: t('left.assemblyTree') });
  return { ...rendered, tree, viewer };
}

/** The requests of the assembly of the type `type` sent so far. */
function sent<T extends AssemblyRequest['type']>(rendered: Awaited<ReturnType<typeof assemblyShell>>, type: T) {
  return rendered.transport
    .requestsOf('assembly')
    .map((body) => body.request)
    .filter((request): request is AssemblyRequest & { type: T } => request.type === type);
}

/** The row of the tree whose name is `text`. */
function row(tree: HTMLElement, text: string): HTMLElement {
  const found = within(tree).getByText(text, { selector: '.tree-name' }).closest('.tree-row');
  if (!(found instanceof HTMLElement)) {
    throw new Error(`no row ${text}`);
  }
  return found;
}

/** What the left column reports as failed. */
function alerts(): Element[] {
  return [...document.querySelectorAll('.pm-error')];
}

describe('the frame on an assembly', () => {
  it('shows the tab of the assembly alone, and the components in the tree with their states', async () => {
    const { tree } = await assemblyShell();
    const tabs = document.querySelector('.cm-tabs');
    if (!(tabs instanceof HTMLElement)) {
      throw new Error('the command toolbar has tabs');
    }
    expect(
      within(tabs)
        .getAllByRole('tab')
        .map((tab) => tab.textContent),
    ).toEqual([t('tab.assembly')]);
    expect(row(tree, 'Bracket<1>').textContent).toContain(t('tree.state.free'));
    expect(row(tree, 'Bracket<2>').textContent).toContain(t('tree.state.fixed'));
    expect(row(tree, 'Bolt<1>').className).toContain('hidden-feature');
    expect(within(tree).queryByText('Pin<1>')).toBeNull();
    const toggle = row(tree, 'Hinge<1>').querySelector('.tree-toggle');
    if (!(toggle instanceof HTMLElement)) {
      throw new Error('a nested assembly opens');
    }
    fireEvent.click(toggle);
    expect(row(tree, 'Pin<1>')).toBeTruthy();
  });

  it('says above the tree what of the assembly could not be brought up to date, as long as it is so', async () => {
    const problem = {
      code: 'InContext.Lost.Reference.Missing',
      objects: [11, 12],
      numbers: [],
      position: null,
    };
    const { app, tree } = await assemblyShell();
    expect(alerts()).toEqual([]);
    const show = (problems: (typeof problem)[]) =>
      act(() =>
        app.store.setState(({ assembly }) => ({
          assembly: assembly && { ...assembly, view: { ...assembly.view, problems } },
        })),
      );
    show([problem]);
    const [alert, ...others] = alerts();
    expect(others).toEqual([]);
    const [before] = t('error.InContext.Lost', { o0: '', error: '' }).split(':');
    expect(alert?.textContent).toContain(before?.trim());
    expect(alert?.nextElementSibling).toBe(tree);
    // The part edited in context has its own tree, and the update is asked for there.
    await act(() => app.actions.assemblyRequest({ type: 'editInContext', path: [11], quality: null }));
    show([problem]);
    expect(alerts()[0]?.nextElementSibling).toBe(screen.getByRole('tree', { name: t('left.tree') }));
    show([]);
    expect(alerts()).toEqual([]);
  });

  it('says in the status bar how many degrees of freedom the one component selected has left', async () => {
    const rendered = await assemblyShell();
    const bar = document.querySelector('.statusbar');
    if (!(bar instanceof HTMLElement)) {
      throw new Error('the frame has a status bar');
    }
    const free = t('component.dof.other', { count: '3' });
    expect(bar.textContent).not.toContain(free);
    fireEvent.click(row(rendered.tree, 'Bracket<1>'));
    await waitFor(() => expect(bar.textContent).toContain(free));
    // Two components selected: neither is the one the bar speaks of.
    act(() => rendered.app.store.setState({ selection: [11, 12] }));
    expect(bar.textContent).not.toContain(free);
    act(() => rendered.app.store.setState({ selection: [12] }));
    expect(bar.textContent).toContain(t('tree.state.fixedTip'));
  });

  it('opens the menu of a component on it, and its commands act on it', async () => {
    const rendered = await assemblyShell();
    fireEvent.contextMenu(row(rendered.tree, 'Bracket<1>'));
    expect(rendered.app.store.getState().selection).toEqual([11]);
    fireEvent.click(await screen.findByRole('menuitem', { name: t('asm.menu.fix') }));
    await waitFor(() => expect(sent(rendered, 'setComponent')).toMatchObject([{ component: 11, fixed: true }]));
  });

  it('lists the bill of materials, numbered, and exports it as a CSV file', async () => {
    const rendered = await assemblyShell();
    fireEvent.click(barCommand(t('command.bom')));
    const dialog = await screen.findByRole('dialog');
    await within(dialog).findByText('Bolt');
    const rows = within(dialog)
      .getAllByRole('row')
      .map((tableRow) => [...tableRow.querySelectorAll('td')].map((cell) => cell.textContent));
    expect(rows.filter((cells) => cells.length > 0)).toEqual([
      ['1', 'Bracket', '2', '1,500'],
      ['2', 'Bolt', '1', t('bom.noVolume')],
    ]);
    fireEvent.click(within(dialog).getByRole('button', { name: t('bom.export') }));
    const [file] = rendered.environment.saved;
    expect(file?.fileName).toBe(`${t('bom.fileName', { name: t('document.unnamedAssembly') })}.csv`);
    expect(typeof file?.content === 'string' && file.content.split(CSV_LINE_END)[1]).toBe('1;Bracket;2;1,500');
  });

  it('lists the mates in their folder and under their components, and edits one on a double click', async () => {
    const rendered = await assemblyShell();
    // The root has the name the title bar shows, not the label the assembly was begun with, whatever language that is
    // in.
    expect(rendered.tree.querySelector('.tree-root')?.textContent).toBe(t('document.unnamedAssembly'));
    const mate = t('name.unknown', { id: String(MATE) });
    expect(within(rendered.tree).queryByText(mate)).toBeNull();
    fireEvent.click(row(rendered.tree, t('tree.mates')));
    fireEvent.click(row(rendered.tree, mate));
    expect(rendered.app.store.getState().selection).toEqual([MATE]);
    const toggle = row(rendered.tree, 'Bracket<1>').querySelector('.tree-toggle');
    if (!(toggle instanceof HTMLElement)) {
      throw new Error('a component with mates opens');
    }
    fireEvent.click(toggle);
    const [underComponent, ...inFolder] = within(rendered.tree).getAllByText(mate, { selector: '.tree-name' });
    expect(inFolder).toHaveLength(1);
    if (underComponent === undefined) {
      throw new Error('the mate stands under its component');
    }
    fireEvent.doubleClick(underComponent);
    const kind = await screen.findByRole('combobox', { name: t('mate.type') });
    expect(kind.textContent).toContain(t('mate.kind.coincident'));
    // The page asks which kinds the pair supports and offers only those, in its own order.
    await waitFor(() => expect(sent(rendered, 'mateKinds')).toHaveLength(1));
    const offered = (['coincident', 'parallel', 'lock', 'distance'] as const).map((code) => t(`mate.kind.${code}`));
    expect(MATE_KINDS.kinds).toHaveLength(offered.length);
    await waitFor(() =>
      expect(
        within(kind)
          .getAllByRole('option')
          .map((option) => option.textContent),
      ).toEqual(offered),
    );
    // The kernel double sends the bracket without faces: the face is an object of its component.
    expect(screen.getByText(t('asm.onObject', { component: 'Bracket<2>' }))).toBeTruthy();
    // The page previews the mate it holds; the 3D view shows the poses the kernel found.
    await waitFor(() => expect(sent(rendered, 'previewMate')).toMatchObject([{ mate: MATE }]));
    await waitFor(() => expect(rendered.app.store.getState().assembly?.placed).not.toBeNull());
    const [ok] = screen.getAllByRole('button', { name: t('common.ok') });
    if (ok === undefined) {
      throw new Error('the page has an OK');
    }
    fireEvent.click(ok);
    await waitFor(() => expect(sent(rendered, 'editMate')).toMatchObject([{ mate: MATE }]));
    await waitFor(() => expect(rendered.app.store.getState().assembly?.placed).toBeNull());
  });

  it('offers the kinds of a group with the boxes of their roles and their values, and sends what the page holds', async () => {
    const rendered = await assemblyShell();
    fireEvent.click(barCommand(t('command.mate')));
    const group = await screen.findByRole('combobox', { name: t('mate.group') });
    fireEvent.change(group, { target: { value: 'advanced' } });
    const kind = screen.getByRole('combobox', { name: t('mate.type') });
    const advanced = (['profileCentre', 'symmetric', 'width', 'path', 'linearCoupler'] as const).map((code) =>
      t(`mate.kind.${code}`),
    );
    expect(
      within(kind)
        .getAllByRole('option')
        .map((option) => option.textContent),
    ).toEqual(advanced);
    expect(screen.getByLabelText(t('mate.offset'))).toBeTruthy();
    // A path: its point and its pieces, and where along it the point is.
    fireEvent.change(kind, { target: { value: 'path' } });
    expect(screen.getByRole('listbox', { name: t('mate.ref.point') })).toBeTruthy();
    expect(screen.getByRole('listbox', { name: t('mate.ref.path') })).toBeTruthy();
    fireEvent.change(screen.getByRole('combobox', { name: t('mate.mode') }), { target: { value: 'share' } });
    expect(screen.getByLabelText(t('mate.share'))).toBeTruthy();
    // A width: the tab, its optional second face, the groove and its second face.
    fireEvent.change(kind, { target: { value: 'width' } });
    const boxes = ['mate.ref.tab', 'mate.ref.a2', 'mate.ref.groove', 'mate.ref.b2'] as const;
    for (const box of boxes) {
      expect(screen.getByRole('listbox', { name: t(box) })).toBeTruthy();
    }
    const page = rendered.app.store.getState().mode;
    expect(page.kind === 'assembly' && page.page.kind === 'mate' && page.page.draft.kind).toEqual({
      type: 'width',
      a2: null,
      b2: null,
    });
    // A linear coupler: its ratio, and the components its travels are measured in.
    fireEvent.change(kind, { target: { value: 'linearCoupler' } });
    expect(screen.getByLabelText(t('mate.ratio'))).toBeTruthy();
    expect(screen.getByRole('listbox', { name: t('mate.ref.aReference') }).textContent).toContain(
      t('mate.refHintOccurrence'),
    );
  });

  it('offers the mechanical kinds with the boxes of their roles and their values', async () => {
    const rendered = await assemblyShell();
    fireEvent.click(barCommand(t('command.mate')));
    const group = await screen.findByRole('combobox', { name: t('mate.group') });
    fireEvent.change(group, { target: { value: 'mechanical' } });
    const kind = screen.getByRole('combobox', { name: t('mate.type') });
    const mechanical = (['cam', 'slot', 'hinge', 'gear', 'rackPinion', 'screw', 'universalJoint'] as const).map(
      (code) => t(`mate.kind.${code}`),
    );
    expect(
      within(kind)
        .getAllByRole('option')
        .map((option) => option.textContent),
    ).toEqual(mechanical);
    // A cam: its follower and its faces.
    expect(screen.getByRole('listbox', { name: t('mate.ref.follower') })).toBeTruthy();
    expect(screen.getByRole('listbox', { name: t('mate.ref.cam') }).textContent).toContain(t('mate.refHintCam'));
    // A hinge: its axes, its planes and its optional stops.
    fireEvent.change(kind, { target: { value: 'hinge' } });
    const boxes = [
      'mate.ref.axisA',
      'mate.ref.axisB',
      'mate.ref.planeA',
      'mate.ref.planeB',
      'mate.ref.stopA',
      'mate.ref.stopB',
    ] as const;
    for (const box of boxes) {
      expect(screen.getByRole('listbox', { name: t(box) })).toBeTruthy();
    }
    // A slot: the pin, its two ends, and where along the slot the pin stands.
    fireEvent.change(kind, { target: { value: 'slot' } });
    expect(screen.getByRole('listbox', { name: t('mate.ref.slotEnd') })).toBeTruthy();
    const mode = screen.getByRole('combobox', { name: t('mate.mode') });
    expect(within(mode).getByRole('option', { name: t('mate.mode.slotDistance') })).toBeTruthy();
    // A gear, a rack and pinion and a screw: their values and whether they are reversed.
    for (const [code, value] of [
      ['gear', 'mate.ratio'],
      ['rackPinion', 'mate.perRev'],
      ['screw', 'mate.pitch'],
    ] as const) {
      fireEvent.change(kind, { target: { value: code } });
      expect(screen.getByLabelText(t(value))).toBeTruthy();
      fireEvent.click(screen.getByLabelText(t('mate.reverse')));
      const page = rendered.app.store.getState().mode;
      expect(page.kind === 'assembly' && page.page.kind === 'mate' && page.page.draft.kind).toMatchObject({
        type: code,
        reverse: true,
      });
    }
  });

  it('opens a page of the assembly in the left column, and sends what it holds on OK', async () => {
    const rendered = await assemblyShell();
    fireEvent.click(barCommand(t('command.insertComponent')));
    const definitions = await screen.findByRole('listbox', { name: t('asm.insert.definitions') });
    fireEvent.click(within(definitions).getByRole('option', { name: 'Bracket' }));
    const [ok] = screen.getAllByRole('button', { name: t('common.ok') });
    if (ok === undefined) {
      throw new Error('the page has an OK');
    }
    fireEvent.click(ok);
    await waitFor(() =>
      expect(sent(rendered, 'insertComponent')).toMatchObject([
        { source: { type: 'existing', definition: BRACKET }, at: [0, 0, 0] },
      ]),
    );
    await waitFor(() => expect(rendered.app.store.getState().mode.kind).toBe('model'));
  });

  it('inserts a file of the earlier application as the earlier kernel located it', async () => {
    const saved = '{"format":"formwerk-part","features":[]}';
    const located = '{"format":"formwerk-part","kind":"part","located":{"version":1},"features":[]}';
    const earlier: EarlierFiles = {
      locate: (content) => Promise.resolve({ kind: 'located', content: content === saved ? located : content }),
      cancel: () => undefined,
    };
    const viewer = new ViewerDouble();
    const rendered = renderShell({ languages: ['en'], answer: assemblyAnswer, viewer, earlier });
    await waitFor(() => expect(rendered.app.store.getState().part).not.toBeNull());
    await rendered.app.actions.newAssembly('Machine');
    rendered.environment.opened = { kind: 'read', name: 'lever.fwpart', content: saved };
    fireEvent.click(barCommand(t('command.insertComponent')));
    fireEvent.click(await screen.findByRole('button', { name: t('asm.insert.file') }));
    await waitFor(() => expect(screen.getByText('lever')).toBeDefined());
    const [ok] = screen.getAllByRole('button', { name: t('common.ok') });
    if (ok === undefined) {
      throw new Error('the page has an OK');
    }
    fireEvent.click(ok);
    await waitFor(() => {
      const requests = rendered.transport.requestsOf('assembly').map((body) => body.request);
      expect(requests.filter((request) => request.type === 'insertComponent')).toMatchObject([
        { source: { type: 'file', content: located, label: 'lever', library: null } },
      ]);
    });
  });

  it('checks the interference of the components, lists the pairs and shows the region of a chosen one', async () => {
    const rendered = await assemblyShell();
    fireEvent.click(barCommand(t('command.interference')));
    fireEvent.click(await screen.findByRole('button', { name: t('interf.calculate') }));
    const table = await screen.findByRole('table', { name: t('interf.group.interferences', { count: 1 }) });
    expect(within(table).getByRole('rowheader').textContent).toBe('Bracket<1> and Bracket<2>');
    expect(within(table).getByRole('cell').textContent).toBe('24 mm³');
    expect(sent(rendered, 'interference')).toEqual([
      {
        type: 'interference',
        scope: [],
        options: { contacts: false, subAssemblies: false, multiBody: false, hidden: false },
      },
    ]);
    fireEvent.click(within(table).getByRole('row'));
    await waitFor(() => expect(rendered.viewer.marks?.areas).toHaveLength(1));
    expect(sent(rendered, 'interferenceRegion')).toMatchObject([{ a: { path: [11] }, b: { path: [12] } }]);
    // The two brackets as they are, the pin, the instance and the mirror image faded.
    const placements = rendered.viewer.assemblies.at(-1)?.placements ?? [];
    expect(placements.map((placement) => placement.emphasis)).toEqual([null, null, 'faded', 'faded', 'faded']);
    // OK closes the page without a request, and the region goes with it.
    const [ok] = screen.getAllByRole('button', { name: t('common.ok') });
    if (ok === undefined) {
      throw new Error('the page has an OK');
    }
    const before = rendered.transport.requestsOf('assembly').length;
    fireEvent.click(ok);
    await waitFor(() => expect(rendered.app.store.getState().mode.kind).toBe('model'));
    expect(rendered.transport.requestsOf('assembly')).toHaveLength(before);
    expect(rendered.viewer.marks).toBeNull();
  });

  it('offers a circular pattern of components the rows of a circular pattern of features', async () => {
    const rendered = await assemblyShell();
    rendered.app.actions.select([11]);
    await waitFor(() => expect(commandEnabled(t('token.CircularPattern'))).toBe(true));
    fireEvent.click(barCommand(t('token.CircularPattern')));
    const axis = await screen.findByRole('combobox', { name: t('pattern.worldAxis') });
    expect(axis.textContent).toContain(t('pattern.worldAxis.Z'));
    fireEvent.click(screen.getByRole('checkbox', { name: t('pattern.useSecond') }));
    expect(rendered.app.store.getState().mode).toMatchObject({
      kind: 'assembly',
      page: { kind: 'pattern', spec: { seeds: [11], layout: { type: 'circular', second: { type: 'symmetric' } } } },
    });
  });

  it('edits the part of a component in context under a banner, whose Exit ends the edit', async () => {
    const rendered = await assemblyShell();
    rendered.app.actions.select([11]);
    await waitFor(() => expect(commandEnabled(t('command.editInContext'))).toBe(true));
    fireEvent.click(barCommand(t('command.editInContext')));
    const text = await screen.findByText(t('asm.inContext.banner', { component: 'Bracket<1>' }));
    const banner = text.closest('[role="status"]');
    if (!(banner instanceof HTMLElement)) {
      throw new Error('the text stands in the banner');
    }
    // The banner stands in the column at the top of the view, under the HUD, which it so never covers.
    const column = banner.parentElement;
    expect(column?.classList.contains('vp-top')).toBe(true);
    expect(column?.firstElementChild?.classList.contains('hud')).toBe(true);
    fireEvent.click(within(banner).getByRole('button', { name: t('command.exitInContext') }));
    await waitFor(() => expect(sent(rendered, 'exitInContext')).toHaveLength(1));
  });
});
