// @vitest-environment jsdom
import { DOCS_PATH } from '@purrametric/kernel-client/debug-server';
import { act, cleanup, fireEvent, screen, waitFor, within } from '@testing-library/react';
import { DapClient } from '@purrametric/kernel-client';
import { base64, Refusal, type ScriptedAnswer, ScriptedDebugBridge, settle } from '@purrametric/kernel-client/testing';
import {
  createBugReporter,
  createDebugger,
  createPartTests,
  type Debugger,
  dragQuality,
  fineQuality,
  memoryLibrary,
  nameLabel,
  partName,
  type PartTests,
} from '@purrametric/store';
import type { BugReportRequest, EarlierFiles, Located } from '@purrametric/kernel-client';
import {
  encodeEnvelope,
  type EvaluationView,
  type PartTestResult,
  PROTOCOL_VERSION,
  type Request,
} from '@purrametric/protocol';
import { afterEach, describe, expect, it, vi } from 'vitest';

import { formatTime, type MessageKey, type MessageParams, translate } from '../i18n/i18n';
import { nameVocabulary } from '../i18n/vocabulary';
import type { Preferences } from '../ui-store';
import { DEFAULT_CHAMFER_ANGLE, DEFAULT_CHAMFER_WIDTH } from '../features/chamfer-feature';
import { DEFAULT_FILLET_RADIUS } from '../features/fillet-feature';
import { DEFAULT_PLANE_DISTANCE } from '../features/plane-feature';
import { keepView, recallView } from '../view-memory';
import { MENU_MARGIN } from './menu-place';
import {
  answer,
  barCommand,
  CREATED_NAMES,
  NAMES,
  renderShell,
  TANGENT_CHAIN,
  TEST_BUILD,
  titleCommand,
  ViewerDouble,
  MemoryPreferences,
} from './shell.fixture';

afterEach(cleanup);

/** A text in the language the tests render in (the browser prefers German). */
/** The text of the busy badge while it shows, else none. */
function reading(): string {
  return document.querySelector('.busy-badge.on')?.textContent ?? '';
}

function t(key: MessageKey, params?: MessageParams): string {
  return translate('de', key, params);
}

/** The text of a feature's name. */
function feature(token: 'Sketch' | 'Extrude' | 'Plane', number: number): string {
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

/** The overlay canvas of the 3D view, which takes the pointer events. */
function overlayOf(container: HTMLElement): HTMLElement {
  const overlay = container.querySelector('canvas.overlay');
  if (!(overlay instanceof HTMLElement)) {
    throw new Error('no overlay canvas');
  }
  return overlay;
}

/** Opens the sketch, chooses the slot tool and places the two centres of a slot. */
async function slotCentres() {
  const rendered = renderShell({ viewer: new ViewerDouble() });
  fireEvent.doubleClick(await row(feature('Sketch', 1)));
  await screen.findByText(t('sketch.status.full'), { selector: '.pm-note' });
  fireEvent.click(barCommand(t('tool.slot')));
  const overlay = overlayOf(rendered.container);
  fireEvent.pointerDown(overlay, { button: 0, clientX: 100, clientY: 0 });
  fireEvent.pointerDown(overlay, { button: 0, clientX: 140, clientY: 0 });
  return { ...rendered, overlay };
}

/** A right click that does not move, which opens the context menu of the 3D view. */
function rightClick(overlay: HTMLElement): void {
  fireEvent.pointerDown(overlay, { button: 2, clientX: 10, clientY: 10 });
  fireEvent.pointerUp(overlay, { button: 2, clientX: 10, clientY: 10 });
}

/** Opens the sketch, selects face 13 of the model in it and opens the page of Offset Entities. */
async function offsetPage() {
  const viewer = new ViewerDouble();
  const rendered = renderShell({ viewer });
  fireEvent.doubleClick(await row(feature('Sketch', 1)));
  await screen.findByText(t('sketch.status.full'), { selector: '.pm-note' });
  viewer.hit = { kind: 'face', name: 13, point: [300, -300, 5] };
  fireEvent.pointerDown(overlayOf(rendered.container), { button: 0, clientX: 300, clientY: 300 });
  const offset = screen.getByRole('button', { name: t('command.offsetEntities') });
  await waitFor(() => expect(offset.hasAttribute('disabled')).toBe(false));
  fireEvent.click(offset);
  const field = await screen.findByRole('textbox', { name: t('dimension.title.offset') });
  return { ...rendered, field };
}

/** The distances of the offsets the requests of a kind asked for, in order. */
function offsetDistances(ops: readonly { readonly ops: readonly unknown[] }[]): unknown[] {
  return ops.flatMap((request) =>
    request.ops.map((op) => (typeof op === 'object' && op !== null && 'kind' in op ? op.kind : null)),
  );
}

/** Where the open menu stands on the page: the element that holds it. */
function menuPlace(): HTMLElement | null {
  return screen.getByRole('menu').parentElement;
}

/** The item of the open context menu with a label. */
function menuItem(key: MessageKey): HTMLElement {
  return screen.getByRole('menuitem', { name: t(key) });
}

/** The answers for the test part, a loft with connections previewed without connectors, as one whose connections cross. */
function crossing(request: Request): ScriptedAnswer {
  const scripted = answer(request);
  const body = request.body;
  const connected =
    body.type === 'preview' && 'spec' in body.edit && body.edit.spec.type === 'loft'
      ? body.edit.spec.connections.length > 0
      : false;
  return connected && scripted.kind === 'ok' && scripted.body.type === 'previewed'
    ? { ...scripted, body: { ...scripted.body, connectors: null } }
    : scripted;
}

/** The message shown with a text; the objects it names are elements of their own within it. */
async function message(text: string): Promise<HTMLElement> {
  return screen.findByText(
    (_, element) => element?.classList.contains('message-text') === true && element.textContent === text,
  );
}

/** The short label of a name of the session, in the language the tests render in. */
function labelOf(app: ReturnType<typeof renderShell>['app'], name: number): string {
  return nameLabel(app.store.getState().names, name, nameVocabulary('de'));
}

/** The answers for the test part, whose extrusion fails, with the side face 15 and a place in its error. */
function failingAtSide(request: Request): ScriptedAnswer {
  const scripted = answer(request);
  if (scripted.kind !== 'ok' || scripted.body.type !== 'part') {
    return scripted;
  }
  const position: [number, number, number] = [1, 2, 3];
  const features = scripted.body.part.features.map((f) =>
    f.status.type === 'failed'
      ? { ...f, status: { ...f.status, error: { ...f.status.error, objects: [15], position } } }
      : f,
  );
  return { ...scripted, body: { ...scripted.body, part: { ...scripted.body.part, features } } };
}

/** The answers for the test part with a place in the error of its extrusion, which fails, as previewed. */
function placed(request: Request): ScriptedAnswer {
  const scripted = answer(request);
  if (scripted.kind !== 'ok' || scripted.body.type !== 'previewed') {
    return scripted;
  }
  const position: [number, number, number] = [1, 2, 3];
  const features = scripted.body.part.features.map((f) =>
    f.status.type === 'failed' ? { ...f, status: { ...f.status, error: { ...f.status.error, position } } } : f,
  );
  return { ...scripted, body: { ...scripted.body, part: { ...scripted.body.part, features } } };
}

/**
 * Answers as the test part does, and evaluates the texts of `results` as given, none of them naming a variable; any
 * other text is a syntax error at its first character.
 */
function evaluating(results: Readonly<Record<string, EvaluationView>>): (request: Request) => ScriptedAnswer {
  return (request) => {
    const { body } = request;
    if (body.type !== 'evaluate') {
      return answer(request);
    }
    const result: EvaluationView = results[body.text] ?? {
      type: 'error',
      error: { code: 'Expression.Syntax', objects: [], numbers: [0], position: null },
    };
    return { kind: 'ok', body: { type: 'evaluated', result, namesVariable: false } };
  };
}

describe('Shell', () => {
  it('shows the frame and the features of the part', async () => {
    renderShell();
    expect(screen.getByRole('button', { name: t('menu.file') })).toBeDefined();
    expect(screen.getByRole('tab', { name: t('tab.features') })).toBeDefined();
    expect(await row(feature('Sketch', 1))).toBeDefined();
    expect(await row(feature('Extrude', 1))).toBeDefined();
  });

  it('opens the X-Ray on the Evaluate tab, which shows the selected object until it closes', async () => {
    const { app, transport } = renderShell();
    await row(feature('Extrude', 1));
    fireEvent.click(screen.getByRole('tab', { name: t('tab.evaluate') }));
    const xray = await screen.findByRole('button', { name: t('command.xray') });
    fireEvent.click(xray);
    expect(await screen.findByText(t('xray.hint'))).toBeDefined();
    act(() => app.actions.select([13]));
    expect(await screen.findByText(t('measure.surface.plane'))).toBeDefined();
    expect(transport.requestsOf('xray')).toEqual([{ type: 'xray', view: 'Main', object: 13, mesh: false }]);
    expect(transport.requestsOf('inspect')).toEqual([]);
    fireEvent.click(xray);
    await waitFor(() => expect(screen.queryByText(t('xray.topology'))).toBeNull());
    expect(app.store.getState().evaluations.xray).toBeNull();
    expect(await row(feature('Extrude', 1))).toBeDefined();
  });

  it('marks a failed feature with the text of its error', async () => {
    renderShell();
    const failed = await row(feature('Extrude', 1));
    expect(failed.className).toContain('has-error');
    expect(failed.title).toBe(t('error.Operation.Sweep.TooShort', { n0: 0.001 }));
  });

  it('marks the objects and the place of the error of a failed feature whose row is hovered or selected', async () => {
    const viewer = new ViewerDouble();
    renderShell({ viewer, answer: failingAtSide });
    const failed = await row(feature('Extrude', 1));
    const marked = () => viewer.emphasis.find((set) => set.emphasis === 'error')?.names;
    await waitFor(() => expect(marked()).toEqual([]));
    expect(viewer.errorMarkers).toEqual([]);
    fireEvent.pointerEnter(failed);
    await waitFor(() => expect(marked()).toEqual([15]));
    expect(viewer.errorMarkers).toEqual([[1, 2, 3]]);
    fireEvent.pointerLeave(failed);
    await waitFor(() => expect(marked()).toEqual([]));
    expect(viewer.errorMarkers).toEqual([]);
    // Selected, the marks stay while the pointer is elsewhere, e.g. turning the view.
    fireEvent.click(failed);
    await waitFor(() => expect(marked()).toEqual([15]));
    expect(viewer.errorMarkers).toEqual([[1, 2, 3]]);
    // A feature that built has nothing to mark.
    fireEvent.click(await row(feature('Sketch', 1)));
    await waitFor(() => expect(marked()).toEqual([]));
    expect(viewer.errorMarkers).toEqual([]);
  });

  it('opens the sketch of a sketch feature on a double click, and hides the construction planes meanwhile', async () => {
    const viewer = new ViewerDouble();
    const { transport, container } = renderShell({ viewer });
    fireEvent.doubleClick(await row(feature('Sketch', 1)));
    await screen.findByText(t('sketch.status.full'), { selector: '.pm-note' });
    expect(transport.requestsOf('openSketch')).toEqual([
      { type: 'openSketch', feature: 10, quality: fineQuality(viewer.pixel) },
    ]);
    expect(screen.getByRole('tab', { name: t('tab.sketch'), selected: true })).toBeDefined();
    expect(viewer.constructionPlanesShown).toBe(false);
    // The corner of the view of a sketch in a plane has only the commands that end it.
    const corner = [...container.querySelectorAll('.corner button')];
    expect(corner.map((button) => button.getAttribute('data-command'))).toEqual(['finishSketch', 'cancelSketch']);
    fireEvent.click(screen.getAllByRole('button', { name: t('command.finishSketch') })[0] ?? document.body);
    await waitFor(() => expect(transport.requestsOf('finishSketch')).toHaveLength(1));
    await waitFor(() => expect(viewer.constructionPlanesShown).toBe(true));
  });

  it('opens every sketch selecting and drawing real geometry, whatever the one before was left with', async () => {
    const { app } = renderShell();
    const settings = () => [
      barCommand(t('tool.circle')).getAttribute('aria-pressed'),
      barCommand(t('command.construction')).getAttribute('aria-pressed'),
    ];
    fireEvent.doubleClick(await row(feature('Sketch', 1)));
    await screen.findByText(t('sketch.status.full'), { selector: '.pm-note' });
    fireEvent.click(barCommand(t('tool.circle')));
    fireEvent.click(barCommand(t('command.construction')));
    expect(settings()).toEqual(['true', 'true']);
    await act(() => app.actions.finishSketch());
    await act(() => app.actions.openSketch(10));
    await screen.findByText(t('sketch.status.full'), { selector: '.pm-note' });
    expect(settings()).toEqual(['false', 'false']);
  });

  it('starts a sketch on a base plane double-clicked in the tree', async () => {
    const { app } = renderShell();
    await row(feature('Sketch', 1));
    fireEvent.doubleClick(await row(t('plane.Front')));
    const { mode } = app.store.getState();
    expect(mode.kind === 'editFeature' && mode.draft.spec).toEqual({
      type: 'sketch',
      placement: { type: 'base', plane: 'Front' },
      flip: false,
    });
  });

  it('suppresses a feature from its context menu', async () => {
    const { transport } = renderShell();
    fireEvent.contextMenu(await row(feature('Extrude', 1)));
    fireEvent.click(screen.getByRole('menuitem', { name: t('command.suppress') }));
    await waitFor(() =>
      expect(transport.requestsOf('edit')).toEqual([
        { type: 'edit', edit: { type: 'suppress', feature: 11, suppressed: true }, quality: null },
      ]),
    );
  });

  it('acts with the menu of one of several selected features on all of them, in one step', async () => {
    const { app, transport } = renderShell();
    const [sketch, extrude] = [await row(feature('Sketch', 1)), await row(feature('Extrude', 1))];
    fireEvent.click(sketch);
    fireEvent.click(extrude, { ctrlKey: true });
    expect(app.store.getState().selection).toEqual([10, 11]);
    fireEvent.contextMenu(extrude);
    expect(app.store.getState().selection).toEqual([10, 11]);
    // Edit takes one feature.
    expect(screen.getByRole('menuitem', { name: t('command.editFeature') }).getAttribute('aria-disabled')).toBe('true');
    fireEvent.click(screen.getByRole('menuitem', { name: t('command.deleteFeature') }));
    const removals = [10, 11].map((name) => ({ type: 'remove', feature: name }));
    await waitFor(() =>
      expect(transport.requestsOf('edit')).toEqual([
        { type: 'edit', edit: { type: 'several', edits: removals }, quality: null },
      ]),
    );
    // The menu of another row acts on that row.
    app.actions.select([11]);
    fireEvent.contextMenu(await row(feature('Sketch', 1)));
    expect(app.store.getState().selection).toEqual([10]);
  });

  it('starts a 3D sketch from the menu of the panel of sketches on the Features tab', async () => {
    const { transport } = renderShell();
    await row(feature('Sketch', 1));
    fireEvent.click(barCommand(t('token.SpatialSketch')));
    await waitFor(() =>
      expect(transport.requestsOf('edit')).toEqual([
        { type: 'edit', edit: { type: 'insert', spec: { type: 'spatialSketch' }, expressions: [] }, quality: null },
      ]),
    );
  });

  it('moves a context menu that would pass the bottom or the right edge of the window back inside it', async () => {
    // jsdom lays nothing out: the menu has the size given here, the window its default size.
    const size = { width: 220, height: 300 };
    const measured = vi.spyOn(HTMLElement.prototype, 'getBoundingClientRect').mockImplementation(function (
      this: HTMLElement,
    ) {
      return this.classList.contains('ctx-place') ? new DOMRect(0, 0, size.width, size.height) : new DOMRect();
    });
    renderShell();
    fireEvent.contextMenu(await row(feature('Extrude', 1)), { clientX: 40, clientY: 50 });
    expect([menuPlace()?.style.left, menuPlace()?.style.top]).toEqual(['40px', '50px']);
    fireEvent.keyDown(window, { key: 'Escape' });
    fireEvent.contextMenu(await row(feature('Extrude', 1)), {
      clientX: window.innerWidth - 10,
      clientY: window.innerHeight - 10,
    });
    expect([menuPlace()?.style.left, menuPlace()?.style.top]).toEqual([
      `${window.innerWidth - size.width - MENU_MARGIN}px`,
      `${window.innerHeight - size.height - MENU_MARGIN}px`,
    ]);
    // A window made smaller takes the open menu along.
    const { innerWidth } = window;
    window.innerWidth = 600;
    fireEvent(window, new Event('resize'));
    expect(menuPlace()?.style.left).toBe(`${600 - size.width - MENU_MARGIN}px`);
    window.innerWidth = innerWidth;
    measured.mockRestore();
  });

  it('keeps the menu of a panel under its button when the window changes its size', async () => {
    let left = 500;
    const measured = vi.spyOn(HTMLElement.prototype, 'getBoundingClientRect').mockImplementation(() => {
      return new DOMRect(left, 10, 80, 20);
    });
    const { container } = renderShell();
    await row(feature('Extrude', 1));
    const button = container.querySelector('[aria-haspopup="menu"]');
    fireEvent.click(button ?? document.body);
    expect(menuPlace()?.style.left).toBe('500px');
    left = 300;
    fireEvent(window, new Event('resize'));
    expect(menuPlace()?.style.left).toBe('300px');
    measured.mockRestore();
  });

  it('hides a sketch from its context menu, which offers it for sketches only', async () => {
    const { transport } = renderShell();
    fireEvent.contextMenu(await row(feature('Extrude', 1)));
    expect(screen.queryByRole('menuitem', { name: t('command.hideSketch') })).toBeNull();
    fireEvent.contextMenu(await row(feature('Sketch', 1)));
    expect(menuItem('command.showSketch').getAttribute('aria-disabled')).toBe('true');
    fireEvent.click(menuItem('command.hideSketch'));
    await waitFor(() =>
      expect(transport.requestsOf('edit')).toEqual([
        { type: 'edit', edit: { type: 'hide', feature: 10, hidden: true }, quality: null },
      ]),
    );
  });

  it('hides a construction plane from its context menu, which offers the commands of planes only', async () => {
    const { transport } = renderShell();
    fireEvent.contextMenu(await row(feature('Plane', 1)));
    expect(screen.queryByRole('menuitem', { name: t('command.hideSketch') })).toBeNull();
    expect(menuItem('command.showPlane').getAttribute('aria-disabled')).toBe('true');
    fireEvent.click(menuItem('command.hidePlane'));
    await waitFor(() =>
      expect(transport.requestsOf('edit')).toEqual([
        { type: 'edit', edit: { type: 'hide', feature: 17, hidden: true }, quality: null },
      ]),
    );
  });

  it('opens the page of a new extrusion, which waits for regions', async () => {
    renderShell();
    await row(feature('Extrude', 1));
    fireEvent.click(screen.getByRole('button', { name: t('token.Extrude') }));
    expect(await screen.findByText(t('toolBody.regionsHint'))).toBeDefined();
    const buttons = screen.getAllByRole('button', { name: t('common.ok') });
    expect(buttons.map((button) => button.hasAttribute('disabled'))).toEqual([true, true]);
  });

  it('opens the bodies by their chevron and lists each body by its short label', async () => {
    renderShell();
    const folder = await row(t('tree.bodies', { count: 1 }));
    expect(folder.getAttribute('aria-expanded')).toBe('false');
    expect(folder.querySelector('.tree-toggle svg')).not.toBeNull();
    fireEvent.click(folder);
    expect(folder.getAttribute('aria-expanded')).toBe('true');
    expect(await row(t('name.owned', { part: t('token.Body'), whole: feature('Extrude', 1) }))).toBeDefined();
  });

  it('hides a Body from drawing and picking and shows it again from the same row', async () => {
    const viewer = new ViewerDouble();
    const { app } = renderShell({ viewer });
    fireEvent.click(await row(t('tree.bodies', { count: 1 })));
    const body = await row(t('name.owned', { part: t('token.Body'), whole: feature('Extrude', 1) }));
    fireEvent.contextMenu(body);
    expect(menuItem('command.showBody').getAttribute('aria-disabled')).toBe('true');
    fireEvent.click(menuItem('command.hideBody'));
    await waitFor(() => expect(viewer.views.at(-1)?.Main.bodies).toEqual([]));
    expect(app.store.getState().views.Main.bodies).toHaveLength(1);
    expect(body.className).toContain('hidden-feature');
    fireEvent.contextMenu(body);
    fireEvent.click(menuItem('command.showBody'));
    await waitFor(() => expect(viewer.views.at(-1)?.Main.bodies).toHaveLength(1));
    expect(body.className).not.toContain('hidden-feature');
  });

  it('starts Delete Body from a Body row without picking a Face', async () => {
    const { app } = renderShell();
    fireEvent.click(await row(t('tree.bodies', { count: 1 })));
    const body = await row(t('name.owned', { part: t('token.Body'), whole: feature('Extrude', 1) }));
    fireEvent.click(body);
    expect(app.store.getState().selection).toEqual([14]);
    fireEvent.contextMenu(body);
    fireEvent.click(menuItem('token.DeleteBody'));
    const mode = app.store.getState().mode;
    expect(mode.kind === 'editFeature' && mode.draft.spec).toEqual({ type: 'deleteBody', bodies: [14] });
  });

  it('lists the objects of a selection field by their short labels', async () => {
    renderShell();
    fireEvent.doubleClick(await row(feature('Extrude', 1)));
    const regions = await screen.findByRole('listbox', { name: t('toolBody.regions') });
    expect(within(regions).getByRole('option').textContent).toContain(
      t('name.owned', { part: t('token.Region'), whole: feature('Sketch', 1) }),
    );
  });

  it('offers translated preview modes for an edit, defaulting to Ghost, and None sends nothing', async () => {
    const viewer = new ViewerDouble();
    const { app, transport } = renderShell({ viewer });
    fireEvent.doubleClick(await row(feature('Extrude', 1)));
    const choice = await screen.findByRole('combobox', { name: t('preview.label') });
    expect(choice.textContent).toBe(t('preview.ghost'));
    const choose = (label: MessageKey) => {
      fireEvent.click(choice);
      expect(
        screen
          .getAllByRole('option')
          .filter((option) => option.closest('.pm-select') !== null)
          .map((option) => option.textContent),
      ).toEqual([t('preview.none'), t('preview.ghost'), t('preview.full')]);
      fireEvent.pointerDown(screen.getByRole('option', { name: t(label) }));
    };
    await waitFor(() => expect(viewer.ghost).toEqual([13]));
    expect(viewer.activeView).toBe('Base');
    choose('preview.none');
    await waitFor(() => expect(viewer.ghost).toEqual([]));
    const before = transport.requests.length;
    const length = screen.getByRole('textbox', { name: t('extrude.length') });
    fireEvent.change(length, { target: { value: '23' } });
    fireEvent.blur(length);
    expect(transport.requests).toHaveLength(before);
    expect(app.store.getState().mode).toMatchObject({ draft: { previewMode: 'none', preview: { status: 'none' } } });
    choose('preview.full');
    await waitFor(() => expect(viewer.activeView).toBe('Preview'));
    expect(viewer.ghost).toEqual([]);
    expect(viewer.pickView).toBe('Base');
    choose('preview.ghost');
    await waitFor(() => expect(viewer.activeView).toBe('Base'));
    expect(viewer.ghost).toEqual([13]);
  });

  it('offers no preview modes on the page of a sketch, which has no result to show in them', async () => {
    const { app } = renderShell();
    await row(feature('Extrude', 1));
    act(() =>
      app.actions.beginFeature({ type: 'sketch', placement: { type: 'base', plane: 'Top' }, flip: false }, null, false),
    );
    await screen.findByRole('listbox', { name: t('sketch.placement') });
    expect(screen.queryByRole('combobox', { name: t('preview.label') })).toBeNull();
  });

  it('shows what the fields of a draft hold as selected', async () => {
    const viewer = new ViewerDouble();
    const { app } = renderShell({ viewer });
    await row(feature('Extrude', 1));
    act(() =>
      app.actions.beginFeature(
        {
          type: 'fillet',
          sets: [{ targets: [16], size: 1, controls: [] }],
          sizeKind: 'radius',
          propagate: true,
          propagatesOver: 'bodyAsRounded',
          overflow: 'byConvexity',
          crossSection: { type: 'circular' },
          transition: 'straight',
        },
        null,
        true,
      ),
    );
    await waitFor(() => expect(viewer.emphasis.find((set) => set.emphasis === 'selected')?.names).toEqual([16]));
  });

  it('highlights selected regions, faces and edges on hover and clears them on leave', async () => {
    const viewer = new ViewerDouble();
    const { app } = renderShell({ viewer });
    fireEvent.doubleClick(await row(feature('Extrude', 1)));
    const regions = await screen.findByRole('listbox', { name: t('toolBody.regions') });
    const region = within(regions).getByRole('option');
    fireEvent.pointerEnter(region);
    const name = app.store.getState().hover;
    expect(name).not.toBeNull();
    expect(app.store.getState().hoverReference).toBe(true);
    await waitFor(() => expect(viewer.emphasis.find((set) => set.emphasis === 'hover')?.names).toEqual([name]));
    fireEvent.pointerLeave(region);
    expect(app.store.getState().hover).toBeNull();
  });

  it.each([13, 16])('highlights selected topology %i on hover and clears it on leave', async (target) => {
    const viewer = new ViewerDouble();
    const { app } = renderShell({ viewer });
    await row(feature('Extrude', 1));
    act(() =>
      app.actions.beginFeature(
        {
          type: 'fillet',
          sets: [{ targets: [target], size: 1, controls: [] }],
          sizeKind: 'radius',
          propagate: true,
          propagatesOver: 'bodyAsRounded',
          overflow: 'byConvexity',
          crossSection: { type: 'circular' },
          transition: 'straight',
        },
        null,
        true,
      ),
    );
    const targets = await screen.findByRole('listbox', { name: t('fillet.targets') });
    const item = within(targets).getByRole('option');
    fireEvent.pointerEnter(item);
    await waitFor(() => expect(viewer.emphasis.find((set) => set.emphasis === 'hover')?.names).toEqual([target]));
    fireEvent.pointerLeave(item);
    expect(app.store.getState().hover).toBeNull();
  });

  it('reverses the direction of an extrusion by the button in front of its length', async () => {
    const { app } = renderShell();
    fireEvent.doubleClick(await row(feature('Extrude', 1)));
    const reverse = await screen.findByRole('button', { name: t('pm.reverse') });
    expect(reverse.getAttribute('aria-pressed')).toBe('false');
    expect(reverse.nextElementSibling?.querySelector('input')).not.toBeNull();
    fireEvent.click(reverse);
    const { mode } = app.store.getState();
    expect(mode.kind === 'editFeature' && mode.draft.spec).toMatchObject({ flip: true });
    expect(screen.getByRole('button', { name: t('pm.reverse') }).getAttribute('aria-pressed')).toBe('true');
  });

  it('chooses the operation of an extrusion by its icon', async () => {
    const { app } = renderShell();
    fireEvent.doubleClick(await row(feature('Extrude', 1)));
    const operations = await screen.findByRole('radiogroup', { name: t('toolBody.operation') });
    expect(within(operations).getByRole('radio', { checked: true }).getAttribute('aria-label')).toBe(
      t('toolBody.operation.newBody'),
    );
    fireEvent.click(within(operations).getByRole('radio', { name: t('toolBody.operation.remove') }));
    const { mode } = app.store.getState();
    expect(mode.kind === 'editFeature' && mode.draft.spec).toMatchObject({
      result: { type: 'solid', operation: { type: 'remove', scope: [14] } },
    });
  });

  it('builds sheets instead of solids by the list of the profile, which takes the operation away', async () => {
    const { app } = renderShell();
    fireEvent.doubleClick(await row(feature('Extrude', 1)));
    const builds = await screen.findByRole('combobox', { name: t('toolBody.result') });
    expect(builds.textContent).toBe(t('toolBody.result.solid'));
    fireEvent.click(builds);
    const kinds = screen.getAllByRole('option').filter((option) => option.closest('.pm-select') !== null);
    expect(kinds.map((option) => option.textContent)).toEqual([
      t('toolBody.result.solid'),
      t('toolBody.result.thin'),
      t('toolBody.result.surface'),
    ]);
    expect(kinds.every((option) => option.querySelector('svg') !== null)).toBe(true);
    fireEvent.pointerDown(screen.getByRole('option', { name: t('toolBody.result.surface') }));
    const { mode } = app.store.getState();
    expect(mode.kind === 'editFeature' && mode.draft.spec).toMatchObject({ result: { type: 'surface' } });
    await waitFor(() => expect(screen.queryByRole('radiogroup', { name: t('toolBody.operation') })).toBeNull());
    expect(screen.getByRole('listbox', { name: t('toolBody.contours') })).not.toBeNull();
    expect(builds.textContent).toBe(t('toolBody.result.surface'));
  });

  it('builds a wall by the list of the profile, with the operation of solids, a thickness and its side', async () => {
    const { app } = renderShell();
    const spec = () => {
      const { mode } = app.store.getState();
      return mode.kind === 'editFeature' ? mode.draft.spec : null;
    };
    fireEvent.doubleClick(await row(feature('Extrude', 1)));
    fireEvent.click(await screen.findByRole('combobox', { name: t('toolBody.result') }));
    fireEvent.pointerDown(screen.getByRole('option', { name: t('toolBody.result.thin') }));
    expect(spec()).toMatchObject({ result: { type: 'thin', wall: { type: 'front' } } });
    expect(screen.getByRole('radiogroup', { name: t('toolBody.operation') })).not.toBeNull();
    expect(screen.getByRole('listbox', { name: t('toolBody.contours') })).not.toBeNull();
    const thickness = screen.getByRole('textbox', { name: (name) => name.startsWith(t('thin.thickness')) });
    fireEvent.change(thickness, { target: { value: '3' } });
    expect(spec()).toMatchObject({ result: { wall: { type: 'front', thickness: 3 } } });
    expect(screen.queryByRole('textbox', { name: (name) => name.startsWith(t('thin.secondThickness')) })).toBeNull();
    fireEvent.change(screen.getByRole('combobox', { name: t('thin.side') }), { target: { value: 'twoSides' } });
    expect(spec()).toMatchObject({ result: { wall: { type: 'twoSides', front: 3, back: 3 } } });
    const second = screen.getByRole('textbox', { name: (name) => name.startsWith(t('thin.secondThickness')) });
    fireEvent.change(second, { target: { value: '1' } });
    expect(spec()).toMatchObject({ result: { wall: { type: 'twoSides', front: 3, back: 1 } } });
  });

  it('shows a draft of sheets in full and one of solids as a ghost, until the user chooses a mode for what it builds', async () => {
    const { app } = renderShell();
    const draft = () => {
      const { mode } = app.store.getState();
      return mode.kind === 'editFeature' ? mode.draft : null;
    };
    const build = (kind: 'toolBody.result.solid' | 'toolBody.result.surface') => {
      fireEvent.click(screen.getByRole('combobox', { name: t('toolBody.result') }));
      fireEvent.pointerDown(screen.getByRole('option', { name: t(kind) }));
    };
    fireEvent.doubleClick(await row(feature('Extrude', 1)));
    await screen.findByRole('combobox', { name: t('toolBody.result') });
    expect(draft()?.previewMode).toBe('ghost');
    build('toolBody.result.surface');
    expect(draft()?.previewMode).toBe('full');
    // A mode the user chooses stays while the draft builds the same; another kind brings its own mode.
    fireEvent.click(screen.getByRole('combobox', { name: t('preview.label') }));
    fireEvent.pointerDown(screen.getByRole('option', { name: t('preview.none') }));
    expect(draft()?.previewMode).toBe('none');
    const length = screen.getByRole('textbox', { name: (name) => name.startsWith(t('extrude.length')) });
    fireEvent.change(length, { target: { value: '7' } });
    expect(draft()?.previewMode).toBe('none');
    build('toolBody.result.solid');
    expect(draft()?.previewMode).toBe('ghost');
  });

  it('lists on the Surfaces tab the features that work with sheets, which start there as sheets shown in full', async () => {
    const { app } = renderShell();
    await row(feature('Extrude', 1));
    const draft = () => {
      const { mode } = app.store.getState();
      return mode.kind === 'editFeature' ? mode.draft : null;
    };
    const cancel = () =>
      fireEvent.click(screen.getAllByRole('button', { name: t('common.cancel') })[0] ?? document.body);
    // On the Features tab an extrusion starts as a solid, shown as a ghost.
    fireEvent.click(screen.getByRole('button', { name: t('token.Extrude') }));
    expect(draft()).toMatchObject({ spec: { type: 'extrude', result: { type: 'solid' } }, previewMode: 'ghost' });
    cancel();
    fireEvent.click(screen.getByRole('tab', { name: t('tab.surfaces') }));
    const tools = within(screen.getByRole('toolbar', { name: t('tab.surfaces') }));
    // The bar shows what each panel promotes; the rest of a panel is in its menu.
    expect(
      [...screen.getByRole('toolbar').querySelectorAll('.cm-buttons [data-command]')].map((button) =>
        button.getAttribute('data-command'),
      ),
    ).toEqual([
      'sketch',
      'plane',
      'extrude',
      'revolve',
      'sweep',
      'planarSurface',
      'meowNurbs',
      'trimSurface',
      'knit',
      'thicken',
      'mirror',
      'linearPattern',
      'circularPattern',
      'boolean',
      'deleteFace',
    ]);
    fireEvent.click(tools.getByRole('button', { name: t('token.Extrude') }));
    expect(draft()).toMatchObject({ spec: { type: 'extrude', result: { type: 'surface' } }, previewMode: 'full' });
    expect(screen.getByRole('combobox', { name: t('toolBody.result') }).textContent).toBe(t('toolBody.result.surface'));
    cancel();
    // A mirror keeps its image apart there, and a boolean subtracts: the kernel unites no sheet.
    fireEvent.click(tools.getByRole('button', { name: t('token.Mirror') }));
    expect(draft()?.spec).toMatchObject({ type: 'mirror', seed: { operation: { type: 'newBody' } } });
    cancel();
    fireEvent.click(tools.getByRole('button', { name: t('token.Boolean') }));
    expect(draft()?.spec).toMatchObject({ type: 'boolean', operation: { type: 'subtract' } });
    cancel();
    // A meowNURBS fill starts without a boundary, its pieces in position only.
    fireEvent.click(tools.getByRole('button', { name: t('token.MeowNurbs') }));
    expect(draft()).toMatchObject({ spec: { type: 'meowNurbs', boundary: [], guides: [] }, previewMode: 'full' });
    const all = screen.getByRole('combobox', { name: t('meowNurbs.allEdges') });
    expect(all.querySelector('option:checked')?.textContent).toBe(t('continuity.name.G0'));
  });

  it('returns to the Surfaces tab when a sketch opened from it closes', async () => {
    const { transport } = renderShell();
    await row(feature('Sketch', 1));
    fireEvent.click(screen.getByRole('tab', { name: t('tab.surfaces') }));
    fireEvent.doubleClick(await row(feature('Sketch', 1)));
    await screen.findByText(t('sketch.status.full'), { selector: '.pm-note' });
    expect(screen.getByRole('tab', { name: t('tab.sketch'), selected: true })).toBeDefined();
    fireEvent.click(screen.getAllByRole('button', { name: t('command.finishSketch') })[0] ?? document.body);
    await waitFor(() => expect(transport.requestsOf('finishSketch')).toHaveLength(1));
    await waitFor(() => expect(screen.getByRole('tab', { name: t('tab.surfaces'), selected: true })).toBeDefined());
  });

  it('takes a length on a feature page as an expression with units, which the kernel evaluates', async () => {
    const { app } = renderShell({
      answer: evaluating({
        '1in + 2': { type: 'value', value: 27.4, quantity: 'length' },
        '1 apple': { type: 'error', error: { code: 'Expression.Syntax', objects: [], numbers: [2], position: null } },
      }),
    });
    fireEvent.doubleClick(await row(feature('Extrude', 1)));
    const length = await screen.findByRole('textbox', { name: (name) => name.startsWith(t('extrude.length')) });
    fireEvent.change(length, { target: { value: '1in + 2' } });
    const draft = () => {
      const { mode } = app.store.getState();
      return mode.kind === 'editFeature' ? mode.draft : null;
    };
    await waitFor(() =>
      expect(draft()?.spec).toMatchObject({ extent: { type: 'oneSide', end: { type: 'blind', length: 27.4 } } }),
    );
    // An expression without a variable leaves its value, without a driver.
    await waitFor(() => expect(draft()?.expressions).toEqual([]));
    fireEvent.change(length, { target: { value: '1 apple' } });
    await waitFor(() => expect(length.classList).toContain('invalid'));
    expect(length.getAttribute('title')).toBe(t('error.Expression.Syntax'));
  });

  it('extrudes through all without a length field, previews it, and gives the second direction its own choice', async () => {
    const { app, transport } = renderShell();
    fireEvent.doubleClick(await row(feature('Extrude', 1)));
    const extent = await screen.findByRole('combobox', { name: t('extent.label') });
    const lengths = () => screen.queryAllByRole('textbox', { name: (name) => name.startsWith(t('extrude.length')) });
    expect(lengths()).toHaveLength(1);
    fireEvent.change(extent, { target: { value: 'throughAll' } });
    expect(lengths()).toHaveLength(0);
    const draft = () => {
      const { mode } = app.store.getState();
      return mode.kind === 'editFeature' ? mode.draft : null;
    };
    expect(draft()?.spec).toMatchObject({ extent: { type: 'oneSide', end: { type: 'throughAll' } } });
    await waitFor(() =>
      expect(transport.requestsOf('preview').at(-1)).toMatchObject({
        edit: { spec: { extent: { type: 'oneSide', end: { type: 'throughAll' } } } },
      }),
    );

    fireEvent.change(extent, { target: { value: 'twoSides' } });
    const second = screen.getByRole('combobox', { name: t('extrude.secondEnd') });
    fireEvent.change(second, { target: { value: 'throughAll' } });
    expect(draft()?.spec).toMatchObject({
      extent: { type: 'twoSides', first: { type: 'throughAll' }, second: { type: 'throughAll' } },
    });
    expect(lengths()).toHaveLength(0);
    expect(draft()?.awaiting).toEqual([]);
  });

  it('opens a construction plane on its page, where its distance and its normal are changed', async () => {
    const { app } = renderShell();
    fireEvent.doubleClick(await row(feature('Plane', 1)));
    const distance = await screen.findByRole('textbox', { name: (name) => name.startsWith(t('plane.distance')) });
    fireEvent.change(distance, { target: { value: '12' } });
    fireEvent.click(screen.getByRole('checkbox', { name: t('plane.flip') }));
    const { mode } = app.store.getState();
    expect(mode.kind === 'editFeature' && mode.draft.target).toBe(17);
    expect(mode.kind === 'editFeature' && mode.draft.spec).toEqual({
      type: 'plane',
      definition: { type: 'offset', base: { type: 'base', plane: 'Top' }, distance: 12, reverse: false },
      flip: true,
    });
  });

  it('steps a length on a feature page by the wheel over its field, a millimetre per notch', async () => {
    const { app } = renderShell();
    fireEvent.doubleClick(await row(feature('Extrude', 1)));
    const length = await screen.findByRole('textbox', { name: (name) => name.startsWith(t('extrude.length')) });
    const lengthOfDraft = () => {
      const { mode } = app.store.getState();
      return mode.kind === 'editFeature' &&
        mode.draft.spec.type === 'extrude' &&
        mode.draft.spec.extent.type === 'oneSide'
        ? mode.draft.spec.extent.end
        : null;
    };
    expect(fireEvent.wheel(length, { deltaY: -100 })).toBe(false);
    expect(lengthOfDraft()).toEqual({ type: 'blind', length: 6 });
    expect(length instanceof HTMLInputElement && length.value).toBe('6');
    fireEvent.wheel(length, { deltaY: 100 });
    fireEvent.wheel(length, { deltaY: 100 });
    expect(lengthOfDraft()).toEqual({ type: 'blind', length: 4 });
  });

  it('opens the page of a new revolution, which waits for its axis and takes its angle in degrees', async () => {
    const { app } = renderShell({
      answer: evaluating({ '45 + 45': { type: 'value', value: Math.PI / 2, quantity: 'plain' } }),
    });
    await row(feature('Extrude', 1));
    fireEvent.click(screen.getByRole('button', { name: t('token.Revolve') }));
    expect(await screen.findByText(t('revolve.axisHint'))).toBeDefined();
    const angle = screen.getByRole('textbox', { name: (name) => name.startsWith(t('revolve.angle')) });
    expect(angle instanceof HTMLInputElement && angle.value).toBe('360');
    expect(angle.nextElementSibling?.textContent).toBe(t('unit.deg'));
    fireEvent.change(angle, { target: { value: '45 + 45' } });
    const spec = () => {
      const { mode } = app.store.getState();
      return mode.kind === 'editFeature' ? mode.draft.spec : null;
    };
    // The kernel answers an angle in radians, as the number stores it.
    await waitFor(() => {
      const revolve = spec();
      expect(revolve?.type === 'revolve' && revolve.extent.type === 'oneSide' && revolve.extent.angle).toBeCloseTo(
        Math.PI / 2,
      );
    });
    expect(spec()).toMatchObject({ axis: null, flip: false });
  });

  it('opens the page of a new hole, which waits for points, and shows the measures of its head, end and thread', async () => {
    const { app } = renderShell();
    await row(feature('Extrude', 1));
    fireEvent.click(barCommand(t('token.Hole')));
    expect(await screen.findByText(t('hole.locationsHint'))).toBeDefined();
    const field = (key: MessageKey) => screen.queryByRole('textbox', { name: t(key) });
    const draft = () => {
      const { mode } = app.store.getState();
      return mode.kind === 'editFeature' && mode.draft.spec.type === 'hole' ? mode.draft.spec : null;
    };
    const tip = field('hole.tipAngle');
    expect(tip instanceof HTMLInputElement && tip.value).toBe('118');
    expect(tip?.nextElementSibling?.textContent).toBe(t('unit.deg'));
    expect(field('hole.counterboreDepth')).toBeNull();
    fireEvent.change(screen.getByRole('combobox', { name: t('hole.head') }), { target: { value: 'counterbore' } });
    expect(field('hole.counterboreDepth')).not.toBeNull();
    expect(draft()?.shape.head.type).toBe('counterbore');
    fireEvent.change(screen.getByRole('combobox', { name: t('extent.label') }), { target: { value: 'throughAll' } });
    expect(field('hole.depth')).toBeNull();
    expect(field('hole.tipAngle')).toBeNull();
    expect(draft()?.end).toEqual({ type: 'throughAll' });
    expect(field('hole.pitch')).toBeNull();
    fireEvent.click(screen.getByRole('checkbox', { name: t('hole.thread') }));
    const pitch = field('hole.pitch');
    expect(pitch instanceof HTMLInputElement && pitch.value).toBe('1');
    expect(draft()?.thread).toEqual({ majorDiameter: 6, pitch: 1, extent: { type: 'full' }, designation: null });
    expect(screen.getByRole('listbox', { name: t('hole.threadFaces') }).textContent).toBe(t('hole.threadFacesEmpty'));
  });

  it('fills the measures of a hole from the presets of the standard holes of metric screws', async () => {
    const { app } = renderShell();
    await row(feature('Extrude', 1));
    fireEvent.click(barCommand(t('token.Hole')));
    expect(await screen.findByText(t('hole.locationsHint'))).toBeDefined();
    const draft = () => {
      const { mode } = app.store.getState();
      return mode.kind === 'editFeature' && mode.draft.spec.type === 'hole' ? mode.draft.spec : null;
    };
    const choice = (key: MessageKey) => screen.queryByRole('combobox', { name: t(key) });
    const chosen = (key: MessageKey) => {
      const select = choice(key);
      return select instanceof HTMLSelectElement ? select.value : null;
    };
    const choose = (key: MessageKey, value: string) => {
      const select = choice(key);
      if (select === null) throw new Error(`the choice ${key}`);
      fireEvent.change(select, { target: { value } });
    };
    // A new hole is a custom one, without a size.
    expect(chosen('hole.preset')).toBe('custom');
    expect(choice('hole.size')).toBeNull();
    choose('hole.preset', 'tapped');
    expect(draft()?.shape.diameter).toBe(5);
    expect(draft()?.thread?.designation?.size).toBe('M6');
    expect(choice('hole.fit')).toBeNull();
    choose('hole.size', 'M8');
    expect(draft()?.shape.diameter).toBe(6.8);
    expect(draft()?.thread).toMatchObject({ majorDiameter: 8, pitch: 1.25 });
    // The custom one is no choice of a standard hole.
    expect(screen.queryByRole('option', { name: t('hole.preset.custom') })).toBeNull();
    choose('hole.preset', 'counterbore');
    expect(draft()?.thread).toBeNull();
    expect(draft()?.shape).toMatchObject({ diameter: 9, head: { type: 'counterbore', diameter: 15, depth: 8.6 } });
    choose('hole.fit', 'fine');
    expect(draft()?.shape.diameter).toBe(8.4);
    // A measure typed by hand makes it a custom hole again.
    const diameter = screen.getByRole('textbox', { name: t('hole.diameter') });
    fireEvent.change(diameter, { target: { value: '8.5' } });
    fireEvent.blur(diameter);
    expect(chosen('hole.preset')).toBe('custom');
  });

  it('opens the page of a new sweep, which waits for regions and the path', async () => {
    renderShell();
    await row(feature('Extrude', 1));
    fireEvent.click(screen.getByRole('button', { name: t('token.Sweep') }));
    expect(await screen.findByText(t('toolBody.regionsHint'))).toBeDefined();
    expect(screen.getByText(t('sweep.pathHint'))).toBeDefined();
    const buttons = screen.getAllByRole('button', { name: t('common.ok') });
    expect(buttons.map((button) => button.hasAttribute('disabled'))).toEqual([true, true]);
  });

  it('opens the page of a new helix, which waits for its circle and maps its size and its taper', async () => {
    const { app } = renderShell();
    await row(feature('Extrude', 1));
    fireEvent.click(barCommand(t('token.Helix')));
    expect(await screen.findByText(t('helix.circleHint'))).toBeDefined();
    const spec = () => {
      const { mode } = app.store.getState();
      return mode.kind === 'editFeature' && mode.draft.spec.type === 'helix' ? mode.draft.spec : null;
    };
    const field = (key: MessageKey) => screen.queryByRole('textbox', { name: (name) => name.startsWith(t(key)) });
    const revolutions = field('helix.revolutions');
    expect(revolutions instanceof HTMLInputElement && revolutions.value).toBe('3');
    expect(revolutions?.nextElementSibling?.textContent).toBe(t('unit.revolutions'));
    expect(field('helix.height')).toBeNull();
    // By height and pitch, the height follows from the pitch and the revolutions given before.
    fireEvent.change(screen.getByRole('combobox', { name: t('helix.definedBy') }), {
      target: { value: 'heightPitch' },
    });
    expect(spec()?.size).toEqual({ type: 'heightPitch', height: 15, pitch: 5 });
    expect(field('helix.revolutions')).toBeNull();
    fireEvent.change(screen.getByRole('combobox', { name: t('helix.hand') }), { target: { value: 'left' } });
    expect(spec()?.leftHanded).toBe(true);
    // A taper starts outward; turned inward, its angle goes on the wire negative.
    expect(field('helix.taperAngle')).toBeNull();
    fireEvent.click(screen.getByRole('checkbox', { name: t('helix.taper') }));
    expect(spec()?.taper).toBeGreaterThan(0);
    fireEvent.change(field('helix.taperAngle') ?? document.body, { target: { value: '10' } });
    fireEvent.click(screen.getByRole('checkbox', { name: t('helix.taperOutward') }));
    expect(spec()?.taper).toBeCloseTo((-10 * Math.PI) / 180);
    fireEvent.click(screen.getByRole('checkbox', { name: t('helix.taper') }));
    expect(spec()?.taper).toBe(0);
  });

  it('changes the language', async () => {
    renderShell();
    await row(feature('Sketch', 1));
    fireEvent.change(screen.getByRole('combobox', { name: t('title.language') }), { target: { value: 'en' } });
    expect(await row(`${translate('en', 'token.Sketch')} 1`)).toBeDefined();
    expect(screen.getByRole('button', { name: translate('en', 'menu.file') })).toBeDefined();
  });

  it('shows that no 3D view is available without a viewer', () => {
    renderShell();
    expect(screen.getByText(t('viewport.missing'))).toBeDefined();
  });
});

/** The name of the part in the title bar. */
function title(): HTMLElement {
  return screen.getByTitle(t('title.renameTip'));
}

/** Renames the part in the title bar, once the kernel is ready. */
async function renameInTitle(name: string) {
  await waitFor(() => expect(title().hasAttribute('disabled')).toBe(false));
  fireEvent.click(title());
  const field = screen.getByRole('textbox', { name: t('title.rename') });
  fireEvent.change(field, { target: { value: name } });
  fireEvent.keyDown(field, { key: 'Enter' });
}

/** A kernel as for the test part that refuses a STEP file for the side face of the extrusion (15). */
function refusingSurfaces(request: Request): ScriptedAnswer {
  return request.body.type === 'exportStep'
    ? {
        kind: 'failed',
        error: { type: 'refused', error: { code: 'Export.Surface', objects: [15], numbers: [], position: null } },
      }
    : answer(request);
}

describe('The part as a document', () => {
  it('shows an unnamed part in the title bar and the tree', async () => {
    renderShell();
    await row(feature('Sketch', 1));
    expect(title().textContent).toBe(t('document.unnamed'));
    expect(screen.getAllByText(t('document.unnamed'))).toHaveLength(2);
  });

  it('stores an unnamed part under the name the user gives it, offering one no stored part has', async () => {
    const library = memoryLibrary(() => 0);
    await library.store(t('document.defaultName', { number: 1 }), 'other', false);
    const { app } = renderShell({ library });
    await row(feature('Sketch', 1));
    fireEvent.click(titleCommand(t('command.savePart')));
    const field = await screen.findByRole('textbox', { name: t('naming.name') });
    expect(field).toHaveProperty('value', t('document.defaultName', { number: 2 }));
    fireEvent.change(field, { target: { value: '  Bracket ' } });
    fireEvent.submit(field);
    await waitFor(() => expect(screen.queryByRole('dialog')).toBeNull());
    expect(await library.load('Bracket')).toBe('saved');
    expect(app.store.getState().document).toEqual({ name: 'Bracket', stored: true });
    expect(title().textContent).toBe('Bracket');
    expect(await screen.findByText(t('notice.stored', { name: 'Bracket' }))).toBeDefined();
  });

  it('stores a named part without asking for the name, and replaces its own entry', async () => {
    const { library, environment } = renderShell();
    await row(feature('Sketch', 1));
    await renameInTitle('Bracket');
    await waitFor(() => expect(title().textContent).toBe('Bracket'));
    fireEvent.click(titleCommand(t('command.savePart')));
    await waitFor(async () => expect(await library.load('Bracket')).toBe('saved'));
    fireEvent.click(titleCommand(t('command.savePart')));
    await screen.findAllByText(t('notice.stored', { name: 'Bracket' }));
    expect(screen.queryByRole('dialog')).toBeNull();
    expect(environment.questions).toEqual([]);
  });

  it('asks before another stored part of the name is replaced, and stays when the user keeps it', async () => {
    const library = memoryLibrary(() => 0);
    await library.store('Gear', 'other', false);
    const { environment } = renderShell({ library });
    await row(feature('Sketch', 1));
    environment.confirms = false;
    fireEvent.click(titleCommand(t('command.savePart')));
    const field = await screen.findByRole('textbox', { name: t('naming.name') });
    fireEvent.change(field, { target: { value: 'Gear' } });
    fireEvent.submit(field);
    await waitFor(() => expect(environment.questions).toEqual([t('confirm.replaceStored', { name: 'Gear' })]));
    expect(await library.load('Gear')).toBe('other');
    const submit = within(screen.getByRole('dialog')).getByRole('button', { name: t('command.savePart') });
    await waitFor(() => expect(submit.hasAttribute('disabled')).toBe(false));
    environment.confirms = true;
    fireEvent.submit(field);
    await waitFor(() => expect(screen.queryByRole('dialog')).toBeNull());
    expect(await library.load('Gear')).toBe('saved');
  });

  it('downloads the part as a file named after it, without the characters a file name cannot hold', async () => {
    const { environment } = renderShell();
    await row(feature('Sketch', 1));
    await renameInTitle('Bracket 1/2');
    await waitFor(() => expect(title().textContent).toBe('Bracket 1/2'));
    fireEvent.click(titleCommand(t('command.downloadPart')));
    await waitFor(() => expect(environment.saved).toEqual([{ content: 'saved', fileName: 'Bracket 1_2.purr' }]));
  });

  it('exports the solid bodies as a STEP file named after the part, each body named as the user sees it', async () => {
    const { environment, transport } = renderShell();
    await row(feature('Sketch', 1));
    await renameInTitle('Bracket 1/2');
    await waitFor(() => expect(title().textContent).toBe('Bracket 1/2'));
    fireEvent.click(titleCommand(t('command.exportStep')));
    await waitFor(() =>
      expect(environment.saved).toEqual([{ content: 'ISO-10303-21; Bracket 1/2', fileName: 'Bracket 1_2.step' }]),
    );
    const [request] = transport.requestsOf('exportStep');
    const body = t('name.owned', { part: t('token.Body'), whole: feature('Extrude', 1) });
    expect(request).toMatchObject({
      fileName: 'Bracket 1_2.step',
      product: 'Bracket 1/2',
      bodies: [{ body: 14, name: body }],
    });
    expect(Number.isNaN(Date.parse(request?.timeStamp ?? ''))).toBe(false);
  });

  it('names an unnamed part before it is exported, and tells why the kernel refused the file', async () => {
    const { app, environment } = renderShell({ answer: refusingSurfaces });
    await row(feature('Sketch', 1));
    fireEvent.click(titleCommand(t('command.exportStep')));
    expect(await screen.findByText(t('naming.titleExportStep'))).toBeDefined();
    fireEvent.submit(await screen.findByRole('textbox', { name: t('naming.name') }));
    await waitFor(() => expect(screen.queryByRole('dialog')).toBeNull());
    expect(title().textContent).toBe(t('document.defaultName', { number: 1 }));
    expect(await message(t('error.Export.Surface', { o0: labelOf(app, 15) }))).toBeDefined();
    expect(environment.saved).toEqual([]);
  });

  it('names an object in a message by its short label, as a reference that hovers the object', async () => {
    const viewer = new ViewerDouble();
    const { app } = renderShell({ viewer, answer: refusingSurfaces });
    await row(feature('Sketch', 1));
    fireEvent.click(titleCommand(t('command.exportStep')));
    fireEvent.submit(await screen.findByRole('textbox', { name: t('naming.name') }));
    const toast = await message(t('error.Export.Surface', { o0: labelOf(app, 15) }));
    const reference = within(toast).getByText(labelOf(app, 15));
    expect(reference.className).toBe('object-ref');
    fireEvent.pointerEnter(reference);
    expect(app.store.getState().hover).toBe(15);
    await waitFor(() => expect(viewer.emphasis.find((set) => set.emphasis === 'hover')?.names).toEqual([15]));
    expect(reference.className).toBe('object-ref hover');
    fireEvent.pointerLeave(reference);
    expect(app.store.getState().hover).toBeNull();
    expect(reference.className).toBe('object-ref');
    // The object hovered elsewhere lights its reference too.
    act(() => app.actions.setHover(15));
    expect(reference.className).toBe('object-ref hover');
    act(() => app.actions.setHover(null));
    // A message that leaves the page from under the pointer ends the hover of its reference.
    fireEvent.pointerEnter(reference);
    fireEvent.click(toast);
    await waitFor(() => expect(screen.queryByText(labelOf(app, 15))).toBeNull());
    expect(app.store.getState().hover).toBeNull();
  });

  it('names an unnamed part before it is downloaded', async () => {
    const { environment, library } = renderShell();
    await row(feature('Sketch', 1));
    fireEvent.click(titleCommand(t('command.downloadPart')));
    const field = await screen.findByRole('textbox', { name: t('naming.name') });
    fireEvent.submit(field);
    const name = t('document.defaultName', { number: 1 });
    await waitFor(() => expect(environment.saved).toEqual([{ content: 'saved', fileName: `${name}.purr` }]));
    expect(screen.queryByRole('dialog')).toBeNull();
    expect(title().textContent).toBe(name);
    expect(await library.list()).toEqual([]);
  });

  it('keeps the name when the renaming is left with Escape, or with nothing typed', async () => {
    const { app } = renderShell();
    await row(feature('Sketch', 1));
    await renameInTitle('Bracket');
    await waitFor(() => expect(title().textContent).toBe('Bracket'));
    fireEvent.click(title());
    const field = screen.getByRole('textbox', { name: t('title.rename') });
    fireEvent.change(field, { target: { value: 'Gear' } });
    fireEvent.keyDown(field, { key: 'Escape' });
    expect(title().textContent).toBe('Bracket');
    await renameInTitle('   ');
    expect(title().textContent).toBe('Bracket');
    expect(app.store.getState().document).toEqual({ name: 'Bracket', stored: false });
  });

  it('renames a stored part with its entry, asking before another entry is replaced', async () => {
    const library = memoryLibrary(() => 0);
    await library.store('Gear', 'other', false);
    const { environment, app } = renderShell({ library });
    await row(feature('Sketch', 1));
    await renameInTitle('Bracket');
    await waitFor(() => expect(title().textContent).toBe('Bracket'));
    fireEvent.click(titleCommand(t('command.savePart')));
    await waitFor(() => expect(app.store.getState().document.stored).toBe(true));
    await renameInTitle('Gear');
    await waitFor(() => expect(title().textContent).toBe('Gear'));
    expect(environment.questions).toEqual([t('confirm.replaceStored', { name: 'Gear' })]);
    expect((await library.list())?.map((entry) => entry.name)).toEqual(['Gear']);
    expect(await library.load('Gear')).toBe('saved');
  });

  it('opens a stored part from the library, which marks the part that is open', async () => {
    let time = 0;
    const library = memoryLibrary(() => time);
    await library.store('Bracket', 'bracket', false);
    time = 1;
    await library.store('Gear', 'gear', false);
    const { transport } = renderShell({ library });
    await row(feature('Sketch', 1));
    fireEvent.click(titleCommand(t('command.openPart')));
    const list = await screen.findByRole('list', { name: t('library.list') });
    const entries = within(list).getAllByRole('listitem');
    expect(entries.map((entry) => entry.querySelector('.library-name')?.textContent)).toEqual(['Gear', 'Bracket']);
    fireEvent.click(within(list).getByText('Bracket'));
    await waitFor(() => expect(transport.requestsOf('openPart').map((r) => r.content)).toEqual(['bracket']));
    expect(screen.queryByRole('dialog')).toBeNull();
    await waitFor(() => expect(title().textContent).toBe('Bracket'));
    fireEvent.click(titleCommand(t('command.openPart')));
    const reopened = await screen.findByRole('list', { name: t('library.list') });
    expect(within(reopened).getByText('Bracket').closest('li')?.textContent).toContain(t('library.current'));
    expect(within(reopened).getByText('Gear').closest('li')?.textContent).not.toContain(t('library.current'));
  });

  it('creates the view again when the graphics context comes back, with the model and the camera it had', async () => {
    const viewer = new ViewerDouble();
    renderShell({ viewer });
    await row(feature('Sketch', 1));
    await waitFor(() => expect(viewer.views.at(-1)?.Main.bodies.length).toBeGreaterThan(0));
    const views = viewer.views.at(-1);
    viewer.cameraState = { orientation: [0, 0, 0, 1], target: [5, 5, 5], height: 9 };
    viewer.views.length = 0;
    viewer.calls.length = 0;
    act(() => viewer.restoreContext());
    expect(viewer.calls).toContain('dispose');
    expect(viewer.calls).toContain('enableNavigation');
    expect(viewer.calls).not.toContain('showStandardView isometric');
    expect(viewer.cameraState).toEqual({ orientation: [0, 0, 0, 1], target: [5, 5, 5], height: 9 });
    expect(viewer.views.at(-1)).toEqual(views);
  });

  it('shows an opened and a new part as a whole, and leaves the view where it is while the part changes', async () => {
    const viewer = new ViewerDouble();
    const { app } = renderShell({ viewer });
    await row(feature('Sketch', 1));
    const shown = () => viewer.calls.filter((call) => call === 'showStandardView isometric').length;
    const before = shown();
    await act(async () => app.actions.undo());
    expect(shown()).toBe(before);
    await act(async () => app.actions.openPart('bracket', 'Bracket'));
    await waitFor(() => expect(shown()).toBe(before + 1));
    await act(async () => app.actions.newPart());
    await waitFor(() => expect(shown()).toBe(before + 2));
  });

  it('opens a file from the library, named after the file, and says so when the file cannot be read', async () => {
    const { environment, transport } = renderShell();
    await row(feature('Sketch', 1));
    fireEvent.click(titleCommand(t('command.openPart')));
    expect(await screen.findByText(t('library.empty'))).toBeDefined();
    fireEvent.click(screen.getByRole('button', { name: t('library.openFile') }));
    await waitFor(() => expect(transport.requestsOf('openPart').map((r) => r.content)).toEqual(['opened file']));
    await waitFor(() => expect(title().textContent).toBe('opened'));
    environment.opened = { kind: 'unreadable' };
    fireEvent.click(titleCommand(t('command.openPart')));
    fireEvent.click(await screen.findByRole('button', { name: t('library.openFile') }));
    expect(await screen.findByText(t('notice.fileUnreadable'))).toBeDefined();
    expect(transport.requestsOf('openPart')).toHaveLength(1);
  });

  it('lets the earlier kernel locate a file of the earlier application before it opens, and can cancel that', async () => {
    const saved = '{"format":"formwerk-part","features":[]}';
    const located = '{"format":"formwerk-part","kind":"part","located":{"version":1},"features":[]}';
    const ends: ((outcome: Located) => void)[] = [];
    const earlier: EarlierFiles = {
      locate: () => new Promise((resolve) => ends.push(resolve)),
      cancel: () => ends.splice(0).forEach((end) => end({ kind: 'cancelled' })),
    };
    const { environment, transport } = renderShell({ earlier });
    await row(feature('Sketch', 1));
    environment.opened = { kind: 'read', name: 'bracket.fwpart', content: saved };
    const openFile = async () => {
      fireEvent.click(titleCommand(t('command.openPart')));
      fireEvent.click(await screen.findByRole('button', { name: t('library.openFile') }));
    };
    // While the earlier kernel reads the file, the badge says so, and nothing is sent to the kernel.
    const says = t('busy.locating', { seconds: 0 }).split('…')[0] ?? '';
    await openFile();
    await waitFor(() => expect(reading()).toContain(says));
    expect(transport.requestsOf('openPart')).toEqual([]);
    ends.splice(0).forEach((end) => end({ kind: 'located', content: located }));
    await waitFor(() => expect(transport.requestsOf('openPart').map((r) => r.content)).toEqual([located]));
    await waitFor(() => expect(title().textContent).toBe('bracket'));
    await waitFor(() => expect(reading()).not.toContain(says));
    // Cancelled from the badge: the file is not opened, and no notice says so.
    await openFile();
    await waitFor(() => expect(reading()).toContain(says));
    const badge = document.querySelector('.busy-badge.on');
    if (!(badge instanceof HTMLElement)) {
      throw new Error('the badge shows');
    }
    fireEvent.click(within(badge).getByRole('button', { name: t('common.cancel') }));
    await waitFor(() => expect(reading()).not.toContain(says));
    expect(transport.requestsOf('openPart')).toHaveLength(1);
    // A file the earlier kernel does not take: the user reads why it did not open.
    await openFile();
    await waitFor(() => expect(reading()).toContain(says));
    ends.splice(0).forEach((end) => end({ kind: 'refused', detail: 'no part document' }));
    expect(await screen.findByText(t('notice.notLocated.refused'))).toBeDefined();
    expect(transport.requestsOf('openPart')).toHaveLength(1);
  });

  it('removes a stored part after asking', async () => {
    const library = memoryLibrary(() => 0);
    await library.store('Gear', 'gear', false);
    const { environment } = renderShell({ library });
    await row(feature('Sketch', 1));
    fireEvent.click(titleCommand(t('command.openPart')));
    fireEvent.click(await screen.findByRole('button', { name: t('library.remove', { name: 'Gear' }) }));
    expect(environment.questions).toEqual([t('confirm.removeStored', { name: 'Gear' })]);
    expect(await screen.findByText(t('library.empty'))).toBeDefined();
    expect(await library.list()).toEqual([]);
  });

  it('closes a dialog with Escape, wherever the focus is, and keeps the shortcuts while it is open', async () => {
    const { transport } = renderShell();
    await row(feature('Sketch', 1));
    fireEvent.click(titleCommand(t('command.openPart')));
    await screen.findByRole('dialog');
    fireEvent.keyDown(window, { key: 'z', ctrlKey: true });
    fireEvent.keyDown(document.body, { key: 'Escape' });
    expect(screen.queryByRole('dialog')).toBeNull();
    expect(transport.requestsOf('undo')).toEqual([]);
  });
});

describe('Viewport', () => {
  it('feeds the viewer the views and the state', async () => {
    const viewer = new ViewerDouble();
    renderShell({ viewer });
    await row(feature('Sketch', 1));
    await waitFor(() => expect([...(viewer.views.at(-1)?.Main.faces.keys() ?? [])]).toEqual([13, 15]));
    expect(viewer.calls).toContain('enableNavigation');
    expect(viewer.pickable).toEqual(['face', 'edge', 'vertex', 'region', 'plane', 'curve', 'basePlane']);
  });

  it('shows the origin of the world until the HUD hides it', async () => {
    const viewer = new ViewerDouble();
    renderShell({ viewer });
    const toggle = await screen.findByRole('button', { name: t('command.origin') });
    expect(viewer.originShown).toBe(true);
    fireEvent.click(toggle);
    await waitFor(() => expect(viewer.originShown).toBe(false));
    fireEvent.click(toggle);
    await waitFor(() => expect(viewer.originShown).toBe(true));
  });

  it('draws the model in the display style chosen in the HUD, shaded with edges until chosen', async () => {
    const viewer = new ViewerDouble();
    renderShell({ viewer });
    const menu = await screen.findByRole('button', { name: t('view.displayStyle') });
    expect(viewer.displayStyle).toBe('shadedWithEdges');
    fireEvent.click(menu);
    fireEvent.click(screen.getByRole('button', { name: t('command.displayWireframe') }));
    await waitFor(() => expect(viewer.displayStyle).toBe('wireframe'));
    // The menu closes on the choice and opens again for the next.
    expect(screen.queryByRole('button', { name: t('command.displayShaded') })).toBeNull();
    fireEvent.click(menu);
    fireEvent.click(screen.getByRole('button', { name: t('command.displayShaded') }));
    await waitFor(() => expect(viewer.displayStyle).toBe('shaded'));
    fireEvent.click(menu);
    fireEvent.click(screen.getByRole('button', { name: t('command.displayShadedWithEdgesAndTriangles') }));
    await waitFor(() => expect(viewer.displayStyle).toBe('shadedWithEdgesAndTriangles'));
  });

  it("moves as the user's system asks, from the start and after the user changed it, the view and the style alike", async () => {
    const viewer = new ViewerDouble();
    const { container, environment } = renderShell({ viewer, motion: 'reduced' });
    await screen.findByRole('button', { name: t('view.displayStyle') });
    expect(viewer.motion).toBe('reduced');
    expect(container.querySelector('.app')?.getAttribute('data-motion')).toBe('reduced');
    act(() => environment.setMotion('full'));
    await waitFor(() => expect(viewer.motion).toBe('full'));
    expect(container.querySelector('.app')?.getAttribute('data-motion')).toBe('full');
  });

  it('shows the theme the system asks for, from the start and after the user changed it, the view and the style alike', async () => {
    const viewer = new ViewerDouble();
    const { environment } = renderShell({ viewer, systemTheme: 'dark' });
    await screen.findByRole('button', { name: t('view.displayStyle') });
    expect(viewer.theme).toBe('dark');
    expect(document.documentElement.dataset.theme).toBe('dark');
    act(() => environment.setSystemTheme('light'));
    await waitFor(() => expect(viewer.theme).toBe('light'));
    expect(document.documentElement.dataset.theme).toBe('light');
  });

  it("shows the theme chosen in the title bar whatever the system asks for, across a reload, and the system's again", async () => {
    const viewer = new ViewerDouble();
    const preferences = new MemoryPreferences();
    const first = renderShell({ viewer, preferences });
    const choice = await screen.findByRole<HTMLSelectElement>('combobox', { name: t('title.theme') });
    expect(choice.value).toBe('system');
    fireEvent.change(choice, { target: { value: 'dark' } });
    await waitFor(() => expect(viewer.theme).toBe('dark'));
    expect(document.documentElement.dataset.theme).toBe('dark');
    first.unmount();
    const reloaded = new ViewerDouble();
    renderShell({ viewer: reloaded, preferences });
    const kept = await screen.findByRole<HTMLSelectElement>('combobox', { name: t('title.theme') });
    expect(kept.value).toBe('dark');
    await waitFor(() => expect(reloaded.theme).toBe('dark'));
    fireEvent.change(kept, { target: { value: 'system' } });
    await waitFor(() => expect(reloaded.theme).toBe('light'));
  });

  it('sizes the view anew on a screen with another scale', async () => {
    const viewer = new ViewerDouble();
    const { environment } = renderShell({ viewer });
    await screen.findByText(`${t('token.Extrude')} 1`);
    const before = viewer.calls.filter((call) => call === 'resize').length;
    act(() => environment.changePixelRatio());
    expect(viewer.calls.filter((call) => call === 'resize')).toHaveLength(before + 1);
  });

  it('shows the view selector from its HUD button, until a click on one of its faces or beside them', async () => {
    const viewer = new ViewerDouble();
    const { app, container } = renderShell({ viewer });
    await row(feature('Sketch', 1));
    const button = screen.getByRole('button', { name: t('view.selector') });
    fireEvent.click(button);
    expect(button.getAttribute('aria-pressed')).toBe('true');
    // A click beside the faces puts the selector away without selecting what lies under the pointer.
    viewer.hit = { kind: 'face', name: 13, point: [0, 0, 0] };
    fireEvent.pointerDown(overlayOf(container), { button: 0, clientX: 300, clientY: 300 });
    expect(button.getAttribute('aria-pressed')).toBe('false');
    expect(app.store.getState().selection).toEqual([]);
    fireEvent.click(button);
    viewer.selectorFaces = { front: 'front', behind: 'back' };
    fireEvent.pointerDown(overlayOf(container), { button: 0, clientX: 300, clientY: 300 });
    expect(viewer.calls).toContain('showStandardView front');
    expect(button.getAttribute('aria-pressed')).toBe('false');
    expect(app.store.getState().selection).toEqual([]);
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
    // Away from the origin and its axes, which a click on them would snap to.
    fireEvent.pointerDown(overlay, { button: 0, clientX: 100, clientY: 30 });
    fireEvent.pointerDown(overlay, { button: 0, clientX: 140, clientY: 30 });
    await waitFor(() => expect(transport.requestsOf('editSketch')).toHaveLength(1));
    const [batch] = transport.requestsOf('editSketch');
    expect(batch?.ops.map((op) => op.type)).toEqual(['addPoint', 'addPoint', 'addEntity', 'addConstraint']);
    expect(batch?.ops[3]).toEqual({
      type: 'addConstraint',
      constraint: { type: 'horizontalLine', line: { type: 'created', op: 2, index: 0 } },
    });
  });

  it('makes no relation for a click with Ctrl held, on an axis of the origin or along the start', async () => {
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
    fireEvent.pointerDown(overlay, { button: 0, clientX: 100, clientY: 0, ctrlKey: true });
    fireEvent.pointerDown(overlay, { button: 0, clientX: 140, clientY: 0, ctrlKey: true });
    await waitFor(() => expect(transport.requestsOf('editSketch')).toHaveLength(1));
    const [batch] = transport.requestsOf('editSketch');
    expect(batch?.ops.map((op) => op.type)).toEqual(['addPoint', 'addPoint', 'addEntity']);
  });

  it('puts a point on an axis of the origin it is clicked on', async () => {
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
    fireEvent.pointerDown(overlay, { button: 0, clientX: 100, clientY: 3 });
    fireEvent.pointerDown(overlay, { button: 0, clientX: 140, clientY: 40 });
    await waitFor(() => expect(transport.requestsOf('editSketch')).toHaveLength(1));
    const [batch] = transport.requestsOf('editSketch');
    expect(batch?.ops[0]).toEqual({ type: 'addPoint', position: [100, 0, 0] });
    expect(batch?.ops[1]).toMatchObject({ type: 'addConstraint', constraint: { type: 'horizontalPoints' } });
  });

  it('starts a line on the origin when the first click snaps to it', async () => {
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
    fireEvent.pointerDown(overlay, { button: 0, clientX: 40, clientY: 30 });
    await waitFor(() => expect(transport.requestsOf('editSketch')).toHaveLength(1));
    const [batch] = transport.requestsOf('editSketch');
    expect(batch?.ops.map((op) => op.type)).toEqual(['addPoint', 'addEntity']);
    expect(batch?.ops[1]).toMatchObject({
      type: 'addEntity',
      geometry: { type: 'line', start: { type: 'name', name: 50 }, end: { type: 'created', op: 0, index: 0 } },
    });
  });

  it('snaps to no origin it hides', async () => {
    const viewer = new ViewerDouble();
    const { container, transport } = renderShell({ viewer });
    fireEvent.doubleClick(await row(feature('Sketch', 1)));
    await screen.findByText(t('sketch.status.full'), { selector: '.pm-note' });
    fireEvent.click(screen.getByRole('button', { name: t('command.origin') }));
    act(() => {
      fireEvent.keyDown(window, { key: 'l' });
    });
    const overlay = container.querySelector('canvas.overlay');
    if (!overlay) {
      throw new Error('no overlay canvas');
    }
    // The painter records the screen index when the view paints, as after every change.
    viewer.requestPaint();
    fireEvent.pointerDown(overlay, { button: 0, clientX: 0, clientY: 0 });
    fireEvent.pointerDown(overlay, { button: 0, clientX: 40, clientY: 30 });
    await waitFor(() => expect(transport.requestsOf('editSketch')).toHaveLength(1));
    const [batch] = transport.requestsOf('editSketch');
    expect(batch?.ops.map((op) => op.type)).toEqual(['addPoint', 'addPoint', 'addEntity']);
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
    fireEvent.pointerDown(overlay, { button: 0, clientX: 100, clientY: 30 });
    fireEvent.pointerDown(overlay, { button: 0, clientX: 140, clientY: 30 });
    fireEvent.pointerDown(overlay, { button: 0, clientX: 140, clientY: 70 });
    await waitFor(() => expect(transport.requestsOf('editSketch')).toHaveLength(2));
    const [first, second] = transport.requestsOf('editSketch').map((body) => body.ops);
    const firstId = transport.requests.find((request) => request.body.type === 'editSketch')?.id ?? 0;
    expect(second?.[1]).toMatchObject({
      type: 'addEntity',
      geometry: { type: 'line', start: { type: 'name', name: CREATED_NAMES * firstId + 1 } },
    });
    expect(first).toHaveLength(4);
  });

  it('starts a line on a vertex of the model under the pointer, which the batch names', async () => {
    const viewer = new ViewerDouble();
    const { container, transport } = renderShell({ viewer });
    fireEvent.doubleClick(await row(feature('Sketch', 1)));
    await screen.findByText(t('sketch.status.full'), { selector: '.pm-note' });
    act(() => {
      fireEvent.keyDown(window, { key: 'l' });
    });
    const overlay = overlayOf(container);
    viewer.hit = { kind: 'vertex', name: 17, point: [100, 0, 0] };
    fireEvent.pointerDown(overlay, { button: 0, clientX: 100, clientY: 0 });
    viewer.hit = null;
    fireEvent.pointerDown(overlay, { button: 0, clientX: 140, clientY: 30 });
    await waitFor(() => expect(transport.requestsOf('editSketch')).toHaveLength(1));
    const [batch] = transport.requestsOf('editSketch');
    expect(batch?.ops[1]).toMatchObject({
      type: 'addEntity',
      geometry: { type: 'line', start: { type: 'name', name: 17 }, end: { type: 'created', op: 0, index: 0 } },
    });
  });

  it('has the kernel preview a shape at the pointer and applies the same batch on the last click', async () => {
    const { overlay, transport } = await slotCentres();
    expect(transport.requestsOf('previewSketch')).toEqual([]);
    fireEvent.pointerMove(overlay, { clientX: 120, clientY: 20 });
    await waitFor(() => expect(transport.requestsOf('previewSketch')).toHaveLength(1));
    const [preview] = transport.requestsOf('previewSketch');
    expect(preview?.ops.at(-1)).toMatchObject({ type: 'addShape', shape: { type: 'slot' } });
    fireEvent.pointerDown(overlay, { button: 0, clientX: 120, clientY: 20 });
    await waitFor(() => expect(transport.requestsOf('editSketch')).toHaveLength(1));
    expect(transport.requestsOf('editSketch')[0]?.ops).toEqual(preview?.ops);
    expect(transport.requestsOf('endSketchPreview')).toEqual([]);
  });

  it('previews a position once and ends the preview on Escape', async () => {
    const { overlay, transport } = await slotCentres();
    fireEvent.pointerMove(overlay, { clientX: 120, clientY: 20 });
    fireEvent.pointerMove(overlay, { clientX: 120, clientY: 20 });
    await waitFor(() => expect(transport.requestsOf('previewSketch')).toHaveLength(1));
    fireEvent.keyDown(window, { key: 'Escape' });
    await waitFor(() => expect(transport.requestsOf('endSketchPreview')).toHaveLength(1));
    expect(transport.requestsOf('editSketch')).toEqual([]);
  });

  it('converts a face of the model selected in the sketch', async () => {
    const viewer = new ViewerDouble();
    const { app, container, transport } = renderShell({ viewer });
    fireEvent.doubleClick(await row(feature('Sketch', 1)));
    await screen.findByText(t('sketch.status.full'), { selector: '.pm-note' });
    const convert = screen.getByRole('button', { name: t('command.convertEntities') });
    expect(convert.hasAttribute('disabled')).toBe(true);
    viewer.hit = { kind: 'face', name: 13, point: [300, -300, 5] };
    // Away from the origin of the sketch, which lies before the model.
    fireEvent.pointerDown(overlayOf(container), { button: 0, clientX: 300, clientY: 300 });
    expect(app.store.getState().selection).toEqual([13]);
    await waitFor(() => expect(convert.hasAttribute('disabled')).toBe(false));
    fireEvent.click(convert);
    await waitFor(() => expect(transport.requestsOf('editSketch')).toHaveLength(1));
    expect(transport.requestsOf('editSketch')[0]?.ops).toEqual([
      { type: 'derive', kind: { type: 'convert' }, sources: [13], construction: false },
    ]);
  });

  it('asks for the distance of an offset on a page of the feature settings and previews it as typed', async () => {
    const { container, transport, field } = await offsetPage();
    expect(container.querySelector('.pm-title')?.textContent).toBe(t('command.offsetEntities'));
    expect(field).toHaveProperty('value', '5');
    await waitFor(() => expect(transport.requestsOf('previewSketch')).toHaveLength(1));
    fireEvent.click(screen.getByRole('checkbox', { name: t('pm.reverse') }));
    fireEvent.change(field, { target: { value: '2' } });
    await waitFor(() =>
      expect(offsetDistances(transport.requestsOf('previewSketch')).at(-1)).toEqual({ type: 'offset', distance: -2 }),
    );
    const ok = container.querySelector('.pm-ok');
    if (!(ok instanceof HTMLButtonElement)) {
      throw new Error('no OK button');
    }
    fireEvent.click(ok);
    await waitFor(() => expect(transport.requestsOf('editSketch')).toHaveLength(1));
    expect(offsetDistances(transport.requestsOf('editSketch'))).toEqual([{ type: 'offset', distance: -2 }]);
    expect(transport.requestsOf('endSketchPreview')).toEqual([]);
    expect(container.querySelector('.pm-title')?.textContent).not.toBe(t('command.offsetEntities'));
  });

  it('ends the preview of the offset when its page is cancelled', async () => {
    const { container, transport, field } = await offsetPage();
    await waitFor(() => expect(transport.requestsOf('previewSketch')).toHaveLength(1));
    fireEvent.keyDown(field, { key: 'Escape' });
    await waitFor(() => expect(transport.requestsOf('endSketchPreview')).toHaveLength(1));
    expect(transport.requestsOf('editSketch')).toEqual([]);
    expect(container.querySelector('.pm-title')?.textContent).not.toBe(t('command.offsetEntities'));
  });

  it('drags a length of the open page by the knob of its mark, and steps it by the wheel over the knob', async () => {
    const viewer = new ViewerDouble();
    const { app, container, transport } = renderShell({ viewer });
    fireEvent.doubleClick(await row(feature('Extrude', 1)));
    const lengthOfDraft = () => {
      const { mode } = app.store.getState();
      const spec = mode.kind === 'editFeature' ? mode.draft.spec : null;
      return spec?.type === 'extrude' && spec.extent.type === 'oneSide' && spec.extent.end.type === 'blind'
        ? spec.extent.end.length
        : null;
    };
    await waitFor(() => {
      const { mode } = app.store.getState();
      expect(mode.kind === 'editFeature' && mode.draft.preview.status).toBe('shown');
    });
    // The knob of the length 5 along the x axis: at (5, 0) on the screen of the double.
    const overlay = overlayOf(container);
    viewer.hit = { kind: 'face', name: 13, point: [5, 0, 0] };
    // A press on the knob drags it instead of picking the face behind it.
    fireEvent.pointerDown(overlay, { button: 0, clientX: 6, clientY: 1 });
    fireEvent.pointerMove(overlay, { button: 0, clientX: 13.4, clientY: 3 });
    expect(lengthOfDraft()).toBe(12);
    fireEvent.pointerUp(overlay, { button: 0, clientX: 13.4, clientY: 3 });
    // Coarse while dragged, then once more at the quality of the view.
    await waitFor(() =>
      expect(transport.requestsOf('preview').map((body) => body.quality)).toEqual([
        fineQuality(viewer.pixel),
        dragQuality(viewer.pixel),
        fineQuality(viewer.pixel),
      ]),
    );
    fireEvent.pointerMove(overlay, { button: 0, clientX: 30, clientY: 3 });
    expect(lengthOfDraft()).toBe(12);
    expect(fireEvent.wheel(overlay, { deltaY: -100, clientX: 12, clientY: 0 })).toBe(false);
    expect(lengthOfDraft()).toBe(13);
    // The knob moves away from the pointer with every step; the wheel stays with it while the pointer stands still.
    for (let notch = 0; notch < 11; notch++) {
      fireEvent.wheel(overlay, { deltaY: -100, clientX: 12, clientY: 0 });
    }
    expect(lengthOfDraft()).toBe(24);
    fireEvent.pointerMove(overlay, { button: 0, clientX: 12, clientY: 0 });
    expect(fireEvent.wheel(overlay, { deltaY: -100, clientX: 12, clientY: 0 })).toBe(true);
    expect(fireEvent.wheel(overlay, { deltaY: -100, clientX: 100, clientY: 100 })).toBe(true);
    expect(lengthOfDraft()).toBe(24);
  });

  it('brings the page back without the preview that ended the kernel, says so, and asks again for a change', async () => {
    const { app, transport } = renderShell({
      answer: (request) =>
        request.body.type === 'preview' ? { kind: 'transport', failure: 'sessionLost' } : answer(request),
    });
    await row(feature('Extrude', 1));
    const spec = app.store.getState().part?.features.find(({ name }) => name === 11)?.spec;
    if (spec?.type !== 'extrude') throw new Error('the extrusion of the test part');
    act(() => app.actions.beginFeature(spec, 11, true));
    await waitFor(() => expect(screen.queryByText(t('preview.lost'))).not.toBeNull());
    await act(settle);
    expect(transport.requestsOf('preview')).toHaveLength(1);
    // A change without an action of the user asks nothing.
    act(() => app.actions.updateDraft({ ...spec, flip: !spec.flip }, true));
    await act(settle);
    expect(transport.requestsOf('preview')).toHaveLength(1);
    fireEvent.pointerDown(document.body);
    act(() => app.actions.updateDraft(spec, true));
    await waitFor(() => expect(transport.requestsOf('preview')).toHaveLength(2));
    await waitFor(() => expect(screen.queryByText(t('preview.lost'))).not.toBeNull());
    await act(settle);
    expect(transport.requestsOf('preview')).toHaveLength(2);
  });

  it('slides the knob of a connector of a loft along its section into a connection, which a button resets', async () => {
    const viewer = new ViewerDouble();
    const { app, container, transport } = renderShell({ viewer });
    await row(feature('Extrude', 1));
    act(() =>
      app.actions.beginFeature(
        {
          type: 'loft',
          profile: [12, 12],
          start: null,
          connections: [],
          guides: [],
          radial: true,
          influence: 'toNextSharp',
          firstPoint: null,
          lastPoint: null,
          result: { type: 'solid', operation: { type: 'newBody' } },
        },
        null,
        true,
      ),
    );
    const connectionsOfDraft = () => {
      const { mode } = app.store.getState();
      return mode.kind === 'editFeature' && mode.draft.spec.type === 'loft' ? mode.draft.spec.connections : null;
    };
    await waitFor(() => {
      const { mode } = app.store.getState();
      expect(mode.kind === 'editFeature' && mode.draft.preview.status).toBe('shown');
    });
    const reset = screen.getByRole('button', { name: t('loft.resetConnections') });
    expect(reset).toHaveProperty('disabled', true);
    // The first connector is shown, its lower knob at the corner (0, 0) on the screen of the double; a press there
    // grabs it instead of picking what lies behind it.
    const overlay = overlayOf(container);
    viewer.hit = { kind: 'face', name: 13, point: [0, 0, 0] };
    fireEvent.pointerDown(overlay, { button: 0, clientX: 2, clientY: 1 });
    // Along the lower line of the section, line 31, to its middle; the upper point of the connector stays.
    fireEvent.pointerMove(overlay, { button: 0, clientX: 50, clientY: 4 });
    expect(connectionsOfDraft()).toEqual([
      {
        points: [
          { entity: 31, at: 0.5 },
          { entity: 41, at: 0 },
        ],
      },
    ]);
    // Near the next corner it snaps to it; the same connection moves, no second one is added.
    fireEvent.pointerMove(overlay, { button: 0, clientX: 97, clientY: 3 });
    expect(connectionsOfDraft()).toEqual([
      {
        points: [
          { entity: 31, at: 1 },
          { entity: 41, at: 0 },
        ],
      },
    ]);
    fireEvent.pointerUp(overlay, { button: 0, clientX: 97, clientY: 3 });
    // Coarse while dragged (the second step replaces the first, still pending), then once more at the quality of the
    // view.
    await waitFor(() =>
      expect(transport.requestsOf('preview').map((body) => body.quality)).toEqual([
        fineQuality(viewer.pixel),
        dragQuality(viewer.pixel),
        fineQuality(viewer.pixel),
      ]),
    );
    // The regions stay as they were: the press took no pick.
    const { mode } = app.store.getState();
    expect(mode.kind === 'editFeature' && mode.draft.spec.type === 'loft' && mode.draft.spec.profile).toEqual([12, 12]);
    const all = screen.getByRole('checkbox', { name: t('loft.allConnectors') });
    fireEvent.click(all);
    expect(all).toHaveProperty('checked', true);
    expect(reset).toHaveProperty('disabled', false);
    fireEvent.click(reset);
    expect(connectionsOfDraft()).toEqual([]);
  });

  it('skips the instance of a pattern whose marker is clicked, and the list on the page brings it back', async () => {
    const viewer = new ViewerDouble();
    const { app, container } = renderShell({ viewer });
    await row(feature('Extrude', 1));
    act(() =>
      app.actions.beginFeature(
        {
          type: 'linearPattern',
          seed: { type: 'bodies', bodies: [12], operation: { type: 'newBody' } },
          first: {
            direction: { type: 'base', axis: 'X' },
            flip: false,
            spacing: 50,
            count: 3,
            upTo: null,
            increment: 0,
            varySketch: false,
          },
          second: null,
          seedOnly: false,
          skip: [],
          propagate: false,
          vary: { variations: [], modified: [] },
        },
        null,
        true,
      ),
    );
    const skipOfDraft = () => {
      const { mode } = app.store.getState();
      return mode.kind === 'editFeature' && mode.draft.spec.type === 'linearPattern' ? mode.draft.spec.skip : null;
    };
    await waitFor(() => {
      const { mode } = app.store.getState();
      expect(mode.kind === 'editFeature' && mode.draft.preview.status).toBe('shown');
    });
    expect(screen.getByText(t('pattern.skipHint'))).toBeTruthy();
    // The marker of (2, 1) lies at (50, 0) on the screen of the double; a press there skips it instead of picking what
    // lies behind it.
    const overlay = overlayOf(container);
    viewer.hit = { kind: 'face', name: 13, point: [0, 0, 0] };
    fireEvent.pointerDown(overlay, { button: 0, clientX: 51, clientY: 1 });
    fireEvent.pointerUp(overlay, { button: 0, clientX: 51, clientY: 1 });
    expect(skipOfDraft()).toEqual([{ first: 2, second: 1 }]);
    const { mode } = app.store.getState();
    expect(mode.kind === 'editFeature' && mode.draft.spec.type === 'linearPattern' && mode.draft.spec.seed).toEqual({
      type: 'bodies',
      bodies: [12],
      operation: { type: 'newBody' },
    });
    const item = await screen.findByText(t('pattern.instance', { first: 2, second: 1 }));
    const remove = item.parentElement?.querySelector('button');
    if (remove === null || remove === undefined) {
      throw new Error('the item has a button that removes it');
    }
    fireEvent.click(remove);
    expect(skipOfDraft()).toEqual([]);
  });

  it('marks the place of the error of the feature being edited and takes the mark away with the edit', async () => {
    const viewer = new ViewerDouble();
    const { app } = renderShell({ viewer, answer: placed });
    await row(feature('Extrude', 1));
    const spec = app.store.getState().part?.features[1]?.spec;
    if (spec?.type !== 'extrude') {
      throw new Error('the test part has an extrusion second');
    }
    act(() => app.actions.beginFeature(spec, 11, true));
    await waitFor(() => expect(viewer.errorMarkers).toEqual([[1, 2, 3]]));
    await act(() => app.actions.cancelFeature());
    await waitFor(() => expect(viewer.errorMarkers).toEqual([]));
  });

  it('keeps sliding the knob of a connector when the preview of the loft reports no connectors', async () => {
    const viewer = new ViewerDouble();
    const { app, container, transport } = renderShell({ viewer, answer: crossing });
    await row(feature('Extrude', 1));
    act(() =>
      app.actions.beginFeature(
        {
          type: 'loft',
          profile: [12, 12],
          start: null,
          connections: [],
          guides: [],
          radial: true,
          influence: 'toNextSharp',
          firstPoint: null,
          lastPoint: null,
          result: { type: 'solid', operation: { type: 'newBody' } },
        },
        null,
        true,
      ),
    );
    await waitFor(() => {
      const { mode } = app.store.getState();
      expect(mode.kind === 'editFeature' && mode.draft.preview.status).toBe('shown');
    });
    const overlay = overlayOf(container);
    fireEvent.pointerDown(overlay, { button: 0, clientX: 2, clientY: 1 });
    fireEvent.pointerMove(overlay, { button: 0, clientX: 50, clientY: 4 });
    await waitFor(() => expect(transport.requestsOf('preview')).toHaveLength(2));
    await waitFor(() => {
      const { mode } = app.store.getState();
      const preview = mode.kind === 'editFeature' ? mode.draft.preview : null;
      expect(preview?.status === 'shown' && preview.connectors).toBeNull();
    });
    fireEvent.pointerMove(overlay, { button: 0, clientX: 25, clientY: 4 });
    const { mode } = app.store.getState();
    expect(mode.kind === 'editFeature' && mode.draft.spec.type === 'loft' && mode.draft.spec.connections).toEqual([
      {
        points: [
          { entity: 31, at: 0.25 },
          { entity: 41, at: 0 },
        ],
      },
    ]);
    fireEvent.pointerUp(overlay, { button: 0, clientX: 25, clientY: 4 });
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

  it('lights up the rows of the feature and the body of the object under the pointer', async () => {
    const viewer = new ViewerDouble();
    const { container } = renderShell({ viewer });
    const extrusion = await row(feature('Extrude', 1));
    viewer.hit = { kind: 'face', name: 13, point: [0, 0, 0] };
    fireEvent.pointerMove(overlayOf(container), { clientX: 5, clientY: 5 });
    await waitFor(() => expect(extrusion.className).toContain('hovered'));
    expect((await row(feature('Sketch', 1))).className).not.toContain('hovered');
    expect((await row(t('tree.bodies', { count: 1 }))).className).toContain('hovered');
    viewer.hit = { kind: 'basePlane', plane: 'Front', point: [0, 0, 0] };
    fireEvent.pointerMove(overlayOf(container), { clientX: 6, clientY: 5 });
    await waitFor(() => expect(extrusion.className).not.toContain('hovered'));
    expect((await row(t('plane.Front'))).className).toContain('hovered');
  });

  it('emphasizes in the view the faces of a hovered feature and a hovered base plane', async () => {
    const viewer = new ViewerDouble();
    renderShell({ viewer });
    const hovered = () => viewer.emphasis.find((set) => set.emphasis === 'hover');
    fireEvent.pointerEnter(await row(feature('Extrude', 1)));
    await waitFor(() => expect(hovered()?.names).toEqual([13, 15]));
    fireEvent.pointerLeave(await row(feature('Extrude', 1)));
    fireEvent.pointerEnter(await row(t('plane.Front')));
    await waitFor(() => expect(hovered()?.basePlanes).toEqual(['Front']));
    expect(hovered()?.names).toEqual([]);
  });

  it('selects the tangent chain of an edge from its context menu', async () => {
    const viewer = new ViewerDouble();
    const { app, container } = renderShell({ viewer });
    await row(feature('Sketch', 1));
    viewer.hit = { kind: 'edge', name: 18, point: [0, 0, 0] };
    rightClick(overlayOf(container));
    expect(app.store.getState().selection).toEqual([18]);
    fireEvent.click(menuItem('command.selectTangentChain'));
    await waitFor(() => expect(app.store.getState().selection).toEqual(TANGENT_CHAIN));
  });

  it('adds the tangent chain of an edge to the active field of a page, keeping what the field holds', async () => {
    const viewer = new ViewerDouble();
    const { app, container } = renderShell({ viewer });
    await row(feature('Sketch', 1));
    fireEvent.click(screen.getByRole('tab', { name: t('tab.surfaces') }));
    fireEvent.click(screen.getByRole('button', { name: t('token.MeowNurbs') }));
    const boundary = () => {
      const mode = app.store.getState().mode;
      const spec = mode.kind === 'editFeature' ? mode.draft.spec : null;
      return spec?.type === 'meowNurbs' ? spec.boundary.map((piece) => piece.piece) : null;
    };
    await waitFor(() => expect(boundary()).toEqual([]));
    // A click puts the first edge of the chain into the field of the boundary, which the page opened with.
    viewer.hit = { kind: 'edge', name: 16, point: [0, 0, 0] };
    fireEvent.pointerDown(overlayOf(container), { button: 0, clientX: 300, clientY: 300 });
    fireEvent.pointerUp(overlayOf(container), { button: 0, clientX: 300, clientY: 300 });
    await waitFor(() => expect(boundary()).toEqual([16]));
    viewer.hit = { kind: 'edge', name: 18, point: [0, 0, 0] };
    rightClick(overlayOf(container));
    fireEvent.click(menuItem('command.selectTangentChain'));
    await waitFor(() => expect(boundary()).toEqual(TANGENT_CHAIN));
  });

  it('offers a sketch on a planar face from its context menu', async () => {
    const viewer = new ViewerDouble();
    const { app, container } = renderShell({ viewer });
    await row(feature('Sketch', 1));
    viewer.hit = { kind: 'face', name: 13, point: [0, 0, 0] };
    rightClick(overlayOf(container));
    expect(app.store.getState().selection).toEqual([13]);
    fireEvent.click(menuItem('token.Sketch'));
    const mode = app.store.getState().mode;
    expect(mode.kind === 'editFeature' && mode.draft.spec).toEqual({
      type: 'sketch',
      placement: { type: 'on', reference: 13 },
      flip: false,
    });
  });

  it('offers a construction plane on a planar face from its context menu, beside the sketch', async () => {
    const viewer = new ViewerDouble();
    const { app, container } = renderShell({ viewer });
    await row(feature('Sketch', 1));
    viewer.hit = { kind: 'face', name: 13, point: [0, 0, 0] };
    rightClick(overlayOf(container));
    expect(menuItem('token.Sketch')).toBeDefined();
    fireEvent.click(menuItem('token.Plane'));
    const mode = app.store.getState().mode;
    expect(mode.kind === 'editFeature' && mode.draft.spec).toEqual({
      type: 'plane',
      definition: {
        type: 'offset',
        base: { type: 'on', reference: 13 },
        distance: DEFAULT_PLANE_DISTANCE,
        reverse: false,
      },
      flip: false,
    });
    expect(await screen.findByText(t('plane.distance'))).toBeDefined();
    expect(viewer.pickable).toEqual(['basePlane', 'face', 'plane']);
  });

  it('takes a construction plane clicked in the tree into the active field of an open page', async () => {
    const viewer = new ViewerDouble();
    const { app, container } = renderShell({ viewer });
    await row(feature('Sketch', 1));
    viewer.hit = { kind: 'face', name: 13, point: [0, 0, 0] };
    rightClick(overlayOf(container));
    fireEvent.click(menuItem('token.Plane'));
    // The page of the new plane is open with the field of its base active; the tree is one tab away.
    fireEvent.click(screen.getByRole('tab', { name: t('left.tree') }));
    fireEvent.click(await row(feature('Plane', 1)));
    const mode = app.store.getState().mode;
    expect(mode.kind === 'editFeature' && mode.draft.spec).toMatchObject({
      type: 'plane',
      definition: { type: 'offset', base: { type: 'on', reference: 17 } },
    });
    expect(app.store.getState().selection).toEqual([]);
  });

  it('takes a feature clicked in the tree into the features a pattern copies', async () => {
    const viewer = new ViewerDouble();
    const { app } = renderShell({ viewer });
    await row(feature('Extrude', 1));
    const extrude = app.store.getState().part?.features[1]?.name;
    act(() =>
      app.actions.beginFeature(
        {
          type: 'linearPattern',
          seed: { type: 'features', features: [], geometry: false },
          first: {
            direction: { type: 'base', axis: 'X' },
            flip: false,
            spacing: 50,
            count: 3,
            upTo: null,
            increment: 0,
            varySketch: false,
          },
          second: null,
          seedOnly: false,
          skip: [],
          propagate: false,
          vary: { variations: [], modified: [] },
        },
        null,
        true,
      ),
    );
    fireEvent.click(await screen.findByRole('listbox', { name: t('seed.features') }));
    fireEvent.click(screen.getByRole('tab', { name: t('left.tree') }));
    fireEvent.click(await row(feature('Extrude', 1)));
    const { mode } = app.store.getState();
    expect(mode.kind === 'editFeature' && mode.draft.spec.type === 'linearPattern' && mode.draft.spec.seed).toEqual({
      type: 'features',
      features: [extrude],
      geometry: false,
    });
    expect(app.store.getState().selection).toEqual([]);
  });

  it('runs a pattern of features along a dimension of their sketch, which can vary instead of moving', async () => {
    const viewer = new ViewerDouble();
    const { app } = renderShell({ viewer });
    await row(feature('Extrude', 1));
    act(() =>
      app.actions.beginFeature(
        {
          type: 'linearPattern',
          seed: { type: 'features', features: [12], geometry: false },
          first: {
            direction: { type: 'base', axis: 'X' },
            flip: false,
            spacing: 30,
            count: 2,
            upTo: null,
            increment: 0,
            varySketch: false,
          },
          second: null,
          seedOnly: false,
          skip: [],
          propagate: false,
          vary: { variations: [], modified: [] },
        },
        null,
        true,
      ),
    );
    const direction = () => {
      const { mode } = app.store.getState();
      return mode.kind === 'editFeature' && mode.draft.spec.type === 'linearPattern' ? mode.draft.spec.first : null;
    };
    const choice = await screen.findByRole('combobox', { name: t('pattern.dimension') });
    expect(screen.queryByRole('checkbox', { name: t('pattern.varySketch') })).toBeNull();
    // The dimension 41 the preview names.
    fireEvent.change(choice, { target: { value: '41' } });
    expect(direction()?.direction).toEqual({ type: 'dimension', dimension: 41 });
    fireEvent.click(await screen.findByRole('checkbox', { name: t('pattern.varySketch') }));
    expect(direction()?.varySketch).toBe(true);
  });

  it('offers a sketch on a construction plane from its context menu, which selects the plane', async () => {
    const viewer = new ViewerDouble();
    const { app, container } = renderShell({ viewer });
    await row(feature('Sketch', 1));
    viewer.hit = { kind: 'plane', name: 17, point: [0, 0, 5] };
    rightClick(overlayOf(container));
    expect(app.store.getState().selection).toEqual([17]);
    expect(menuItem('token.Plane')).toBeDefined();
    fireEvent.click(menuItem('command.lookAtPlane'));
    expect(viewer.calls).toContain('lookAt');
    rightClick(overlayOf(container));
    fireEvent.click(menuItem('token.Sketch'));
    const mode = app.store.getState().mode;
    expect(mode.kind === 'editFeature' && mode.draft.spec).toEqual({
      type: 'sketch',
      placement: { type: 'on', reference: 17 },
      flip: false,
    });
  });

  it('offers a fillet on an edge from its context menu, which rounds that edge', async () => {
    const viewer = new ViewerDouble();
    const { app, container } = renderShell({ viewer });
    await row(feature('Sketch', 1));
    viewer.hit = { kind: 'edge', name: 16, point: [0, 0, 0] };
    rightClick(overlayOf(container));
    expect(app.store.getState().selection).toEqual([16]);
    expect(screen.queryByRole('menuitem', { name: t('token.Sketch') })).toBeNull();
    fireEvent.click(menuItem('token.Fillet'));
    const mode = app.store.getState().mode;
    expect(mode.kind === 'editFeature' && mode.draft.spec).toEqual({
      type: 'fillet',
      sets: [{ targets: [16], size: DEFAULT_FILLET_RADIUS, controls: [] }],
      sizeKind: 'radius',
      propagate: true,
      propagatesOver: 'bodyAsRounded',
      overflow: 'byConvexity',
      crossSection: { type: 'circular' },
      transition: 'straight',
    });
  });

  it('lets a fillet keep the edge or the surface where a round overflows, and back', async () => {
    const viewer = new ViewerDouble();
    const { app, container } = renderShell({ viewer });
    await row(feature('Sketch', 1));
    viewer.hit = { kind: 'edge', name: 16, point: [0, 0, 0] };
    rightClick(overlayOf(container));
    fireEvent.click(menuItem('token.Fillet'));
    const overflow = await screen.findByRole('combobox', { name: t('fillet.overflow') });
    expect(overflow instanceof HTMLSelectElement && overflow.value).toBe('byConvexity');
    const draftOverflow = () => {
      const { mode } = app.store.getState();
      return mode.kind === 'editFeature' && mode.draft.spec.type === 'fillet' ? mode.draft.spec.overflow : null;
    };
    for (const value of ['keepEdge', 'keepSurface', 'byConvexity']) {
      fireEvent.change(overflow, { target: { value } });
      expect(draftOverflow()).toBe(value);
    }
  });

  it('offers a chamfer on an edge, whose measure changes kind, swaps sides and marks a wrong angle', async () => {
    const viewer = new ViewerDouble();
    const { app, container } = renderShell({ viewer });
    await row(feature('Sketch', 1));
    viewer.hit = { kind: 'edge', name: 16, point: [0, 0, 0] };
    rightClick(overlayOf(container));
    fireEvent.click(menuItem('token.Chamfer'));
    const measure = () => {
      const { mode } = app.store.getState();
      return mode.kind === 'editFeature' && mode.draft.spec.type === 'chamfer'
        ? mode.draft.spec.sets[0]?.measure
        : null;
    };
    expect(measure()).toEqual({ type: 'equal', width: DEFAULT_CHAMFER_WIDTH });
    expect(screen.queryByRole('button', { name: t('chamfer.flip') })).toBeNull();
    const kind = await screen.findByRole('combobox', { name: t('chamfer.measure') });
    fireEvent.change(kind, { target: { value: 'twoOffsets' } });
    expect(measure()).toEqual({ type: 'twoOffsets', first: 1, second: 1, flip: false });
    fireEvent.change(screen.getByRole('textbox', { name: t('chamfer.second') }), { target: { value: '2' } });
    expect(measure()).toEqual({ type: 'twoOffsets', first: 1, second: 2, flip: false });
    const flip = screen.getByRole('button', { name: t('chamfer.flip') });
    fireEvent.click(flip);
    expect(measure()).toEqual({ type: 'twoOffsets', first: 1, second: 2, flip: true });
    expect(flip.getAttribute('aria-pressed')).toBe('true');
    fireEvent.change(kind, { target: { value: 'offsetAngle' } });
    expect(measure()).toEqual({ type: 'offsetAngle', width: 1, angle: DEFAULT_CHAMFER_ANGLE, flip: true });
    const angle = screen.getByRole('textbox', { name: t('chamfer.angle') });
    fireEvent.change(angle, { target: { value: '90' } });
    expect(angle.getAttribute('aria-invalid')).toBe('true');
    expect(angle.title).toBe(t('entry.aboveBelow', { low: '0°', high: '90°' }));
    expect(measure()).toEqual({ type: 'offsetAngle', width: 1, angle: DEFAULT_CHAMFER_ANGLE, flip: true });
    // The draft still holds the angle from before, which the field no longer shows: OK waits.
    const oks = () => screen.getAllByRole<HTMLButtonElement>('button', { name: t('common.ok') });
    expect(oks().every((button) => button.disabled)).toBe(true);
    fireEvent.change(angle, { target: { value: '30' } });
    expect(angle.getAttribute('aria-invalid')).toBe('false');
    expect(angle.title).toBe('');
    expect(oks().every((button) => !button.disabled)).toBe(true);
    expect(measure()).toMatchObject({ type: 'offsetAngle', flip: true });
  });

  it('offers a sketch on a base plane from its context menu', async () => {
    const viewer = new ViewerDouble();
    const { app, container } = renderShell({ viewer });
    await row(feature('Sketch', 1));
    viewer.hit = { kind: 'basePlane', plane: 'Right', point: [0, 0, 0] };
    rightClick(overlayOf(container));
    fireEvent.click(menuItem('token.Sketch'));
    const mode = app.store.getState().mode;
    expect(mode.kind === 'editFeature' && mode.draft.spec).toEqual({
      type: 'sketch',
      placement: { type: 'base', plane: 'Right' },
      flip: false,
    });
  });

  it('offers a sketch on a base plane and to look at it from the context menu of its row in the tree', async () => {
    const viewer = new ViewerDouble();
    const { app } = renderShell({ viewer });
    await row(feature('Sketch', 1));
    fireEvent.contextMenu(await row(t('plane.Front')));
    // The kernel of the test reports the frame of the Right plane only.
    expect(menuItem('command.lookAtPlane').getAttribute('aria-disabled')).toBe('true');
    fireEvent.contextMenu(await row(t('plane.Right')));
    fireEvent.click(menuItem('command.lookAtPlane'));
    expect(viewer.calls).toContain('lookAt');
    fireEvent.contextMenu(await row(t('plane.Right')));
    fireEvent.click(menuItem('token.Sketch'));
    const mode = app.store.getState().mode;
    expect(mode.kind === 'editFeature' && mode.draft.spec).toEqual({
      type: 'sketch',
      placement: { type: 'base', plane: 'Right' },
      flip: false,
    });
  });

  it('offers a sketch on a plane feature and to look at its plane from the context menu of its row', async () => {
    const viewer = new ViewerDouble();
    const { app } = renderShell({ viewer });
    fireEvent.contextMenu(await row(feature('Plane', 1)));
    expect(app.store.getState().selection).toEqual([17]);
    expect(menuItem('command.editFeature')).toBeDefined();
    fireEvent.click(menuItem('command.lookAtPlane'));
    expect(viewer.calls).toContain('lookAt');
    fireEvent.contextMenu(await row(feature('Plane', 1)));
    fireEvent.click(menuItem('token.Sketch'));
    const mode = app.store.getState().mode;
    expect(mode.kind === 'editFeature' && mode.draft.spec).toEqual({
      type: 'sketch',
      placement: { type: 'on', reference: 17 },
      flip: false,
    });
  });

  it('edits the creating feature of a curved Face without selecting it for other feature commands', async () => {
    const viewer = new ViewerDouble();
    const { app, container, transport } = renderShell({ viewer });
    await row(feature('Extrude', 1));
    viewer.hit = { kind: 'face', name: 15, point: [0, 0, 0] };
    rightClick(overlayOf(container));
    expect(app.store.getState().selection).toEqual([15]);
    expect(screen.queryByRole('menuitem', { name: t('command.suppress') })).toBeNull();
    fireEvent.click(menuItem('command.editFeature'));
    await waitFor(() =>
      expect(transport.requestsOf('featureInput')).toContainEqual(expect.objectContaining({ feature: 11 })),
    );
    const mode = app.store.getState().mode;
    expect(mode.kind === 'editFeature' && mode.draft.spec.type).toBe('extrude');
  });

  it('opens the feature that made the face under a double click, and nothing where nothing is hit', async () => {
    const viewer = new ViewerDouble();
    const { app, container } = renderShell({ viewer });
    await row(feature('Extrude', 1));
    viewer.hit = null;
    fireEvent.doubleClick(overlayOf(container));
    // An edge lies between faces, so it stands for no feature.
    viewer.hit = { kind: 'edge', name: 16, point: [0, 0, 0] };
    fireEvent.doubleClick(overlayOf(container));
    expect(app.store.getState().mode.kind).toBe('model');
    viewer.hit = { kind: 'face', name: 15, point: [0, 0, 0] };
    fireEvent.doubleClick(overlayOf(container));
    const mode = app.store.getState().mode;
    expect(mode.kind === 'editFeature' && [mode.draft.target, mode.draft.spec.type]).toEqual([11, 'extrude']);
  });

  it('offers no sketch on a curved face', async () => {
    const viewer = new ViewerDouble();
    const { container } = renderShell({ viewer });
    await row(feature('Sketch', 1));
    viewer.hit = { kind: 'face', name: 15, point: [0, 0, 0] };
    rightClick(overlayOf(container));
    expect(screen.queryByRole('menuitem', { name: t('token.Sketch') })).toBeNull();
    expect(menuItem('command.fit')).toBeDefined();
  });

  it('shows that the browser cannot run the 3D view', async () => {
    renderShell({ viewer: 'unavailable' });
    expect(await screen.findByText(t('viewport.unavailable'))).toBeDefined();
  });

  it('runs a command by its shortcut, the Sketch by Shift+S, since S opens the search', async () => {
    const viewer = new ViewerDouble();
    renderShell({ viewer });
    await row(feature('Sketch', 1));
    act(() => {
      fireEvent.keyDown(window, { key: 'S', shiftKey: true });
    });
    expect(await screen.findByText(t('sketch.placement'))).toBeDefined();
    expect(viewer.pickable).toEqual(['basePlane', 'face', 'plane']);
  });
});

/** The source the debugger of the tests shows: the function `handle` on line 2. */
const SOURCE = '/kernel/crates/api/src/session.rs';

/** The envelope the debug server of the tests draws a curve as: a value without shapes. */
const CURVE_ENVELOPE = encodeEnvelope({ values: [{ description: 'line over [-100, 100]', shapes: [], names: [] }] });

/** The answers of the debugger of the tests to the evaluations of the tools: hover, the commands, drawing calls. */
function evaluation(args: Readonly<Record<string, unknown>>): unknown {
  const expression = String(args['expression']);
  if (args['context'] === 'hover') {
    return expression === 'request'
      ? { result: '&[u8](size=44)', type: '&[u8]', variablesReference: 0 }
      : new Refusal(`No symbol '${expression}' in current context`);
  }
  if (expression === 'pm-declaration request') {
    return { result: `{"path": "${SOURCE}", "line": 2}\n`, variablesReference: 0 };
  }
  if (expression === 'pm-text request') {
    return { result: '{"text": "{\\"id\\":1}", "truncated": false}\n', variablesReference: 0 };
  }
  return expression.endsWith('pm_debug_len()')
    ? { result: String(CURVE_ENVELOPE.byteLength), variablesReference: 0 }
    : { result: '(*mut u8) 0x1000', variablesReference: 0 };
}

/** A debugger on a scripted bridge, stopped in `handle` unless `available` is false. */
function scriptedDebugger(available = true): { readonly debug: Debugger; readonly bridge: ScriptedDebugBridge } {
  const bridge = new ScriptedDebugBridge({
    pmSession: () => ({
      available,
      stoppedThread: available ? 1 : null,
      exited: false,
      breakpoints: [],
      kernel: '/kernel',
    }),
    stackTrace: () => ({
      stackFrames: [{ id: 7, name: 'pm_api::session::Session::handle', line: 2, column: 0, source: { path: SOURCE } }],
    }),
    scopes: () => ({ scopes: [{ name: 'Arguments', variablesReference: 1, expensive: false }] }),
    variables: () => ({
      variables: [
        { name: 'request', value: '&[u8](size=44)', type: '&[u8]', variablesReference: 0 },
        { name: 'curve', value: 'Line(…)', type: '&pm_geometry::curve::Curve', variablesReference: 0 },
      ],
    }),
    evaluate: evaluation,
    readMemory: () => ({ address: '0x1000', data: base64(CURVE_ENVELOPE) }),
    setBreakpoints: () => ({ breakpoints: [{ verified: true, line: 1 }] }),
    next: () => ({}),
  });
  const debug = createDebugger({
    client: new DapClient(bridge),
    loadSource: () => Promise.resolve('fn a() {}\nfn handle(request: &[u8]) { request }\n'),
  });
  return { debug, bridge };
}

/** The innermost frame of the stack of the debugger of the tests. */
function stackFrame(): HTMLElement {
  return screen.getByText('pm_api::session::Session::handle');
}

describe('Shell with a debugger', () => {
  it('has no Debug tab without a debugger', () => {
    renderShell();
    expect(screen.queryByRole('tab', { name: t('tab.debug') })).toBeNull();
  });

  it('opens the documentation of the kernel from the Debug tab', () => {
    const { debug } = scriptedDebugger();
    const { environment } = renderShell({ debugger: debug });
    fireEvent.click(screen.getByRole('tab', { name: t('tab.debug') }));
    fireEvent.click(screen.getByRole('button', { name: t('command.debugDocs') }));
    expect(environment.pages).toEqual([`${DOCS_PATH}/`]);
  });

  it('shows where the kernel stopped: the stack, the variables with their types and the source', async () => {
    const { debug } = scriptedDebugger();
    renderShell({ debugger: debug });
    fireEvent.click(screen.getByRole('tab', { name: t('tab.debug') }));
    expect(await screen.findByText('pm_api::session::Session::handle')).toBeDefined();
    expect(screen.getByText('crates/api/src/session.rs:2')).toBeDefined();
    expect(await screen.findByText('&[u8](size=44)')).toBeDefined();
    expect(screen.getByText('&pm_geometry::curve::Curve')).toBeDefined();
    const gutter = await screen.findByRole('button', { name: t('debug.breakpoint', { line: 2 }) });
    const current = gutter.closest('.source-line');
    expect(current?.className).toContain('current');
    // The source is highlighted as Rust.
    expect(current?.querySelector('.tok-keyword')?.textContent).toBe('fn');
    expect(current?.querySelector('.tok-function')?.textContent).toBe('handle');
  });

  it('inspects the variable under the pointer: its type, its value and where it is declared', async () => {
    const { debug, bridge } = scriptedDebugger();
    renderShell({ debugger: debug });
    fireEvent.click(screen.getByRole('tab', { name: t('tab.debug') }));
    await screen.findByRole('button', { name: t('debug.breakpoint', { line: 2 }) });
    const source = within(screen.getByRole('region', { name: t('debug.source') }));
    // The use of `request` in the body, after its declaration among the parameters.
    const use = source.getAllByText('request').at(-1) ?? document.body;
    fireEvent.mouseMove(use);
    const card = await screen.findByRole('tooltip');
    expect(within(card).getAllByText('&[u8]').length).toBeGreaterThan(0);
    expect(within(card).getByText('&[u8](size=44)')).toBeDefined();
    expect(bridge.requests.find((r) => r.command === 'evaluate')?.arguments).toEqual({
      expression: 'request',
      frameId: 7,
      context: 'hover',
    });
    const declared = await within(card).findByRole('button', {
      name: t('debug.declaredAt', { place: 'crates/api/src/session.rs:2' }),
    });
    fireEvent.click(declared);
    const line = screen.getByRole('button', { name: t('debug.breakpoint', { line: 2 }) }).closest('.source-line');
    expect(line?.className).toContain('revealed');
    // A keyword asks the debugger nothing, and the card goes when the pointer leaves the source.
    fireEvent.mouseMove(source.getAllByText('fn')[0] ?? document.body);
    fireEvent.mouseLeave(source.getAllByRole('list')[0] ?? document.body);
    await waitFor(() => expect(screen.queryByRole('tooltip')).toBeNull());
  });

  it('shows a variable that holds bytes as text', async () => {
    const { debug } = scriptedDebugger();
    renderShell({ debugger: debug });
    fireEvent.click(screen.getByRole('tab', { name: t('tab.debug') }));
    await screen.findByText('&[u8](size=44)');
    // Only the slice of bytes has the button.
    const show = screen.getAllByRole('button', { name: t('debug.showText') });
    expect(show).toHaveLength(1);
    fireEvent.click(show[0] ?? document.body);
    expect(await screen.findByText('{"id":1}')).toBeDefined();
    fireEvent.click(screen.getByRole('button', { name: t('debug.hideText') }));
    await waitFor(() => expect(screen.queryByText('{"id":1}')).toBeNull());
  });

  it('steps the stopped kernel and sets a breakpoint by a click in the gutter', async () => {
    const { debug, bridge } = scriptedDebugger();
    renderShell({ debugger: debug });
    fireEvent.click(screen.getByRole('tab', { name: t('tab.debug') }));
    const gutter = await screen.findByRole('button', { name: t('debug.breakpoint', { line: 1 }) });
    fireEvent.click(gutter);
    await waitFor(() => expect(gutter.getAttribute('aria-pressed')).toBe('true'));
    fireEvent.click(screen.getByRole('button', { name: t('command.debugStepOver') }));
    await waitFor(() => expect(bridge.commands()).toContain('next'));
    expect(bridge.requests.find((r) => r.command === 'setBreakpoints')?.arguments).toEqual({
      source: { path: SOURCE },
      breakpoints: [{ line: 1 }],
    });
    // While the kernel runs, the stop stays in its place, inert, until the next stop replaces it.
    expect(stackFrame().closest('[inert]')).not.toBeNull();
    expect(screen.getByText('&[u8](size=44)')).toBeDefined();
    bridge.emit('stopped', { reason: 'step', threadId: 1 });
    await waitFor(() => expect(stackFrame().closest('[inert]')).toBeNull());
  });

  it('draws a variable whose type the kernel draws in the 3D view, and lists it with what was drawn', async () => {
    const { debug, bridge } = scriptedDebugger();
    const viewer = new ViewerDouble();
    renderShell({ debugger: debug, viewer });
    fireEvent.click(screen.getByRole('tab', { name: t('tab.debug') }));
    await screen.findByText('&[u8](size=44)');
    // Only the curve has a button: no function draws a slice of bytes.
    const draw = screen.getAllByRole('button', { name: t('debug.draw') });
    expect(draw).toHaveLength(1);
    fireEvent.click(draw[0] ?? document.body);
    expect(await screen.findByText('line over [-100, 100]')).toBeDefined();
    expect(bridge.requests.find((r) => r.command === 'evaluate')?.arguments).toMatchObject({
      expression: 'pm_server::debug::pm_debug_curve(curve)',
      frameId: 7,
    });
    expect(viewer.debugValues.map((v) => [v.value.description, v.placement])).toEqual([
      ['line over [-100, 100]', 'free'],
    ]);
  });

  it('picks the drawn values on the Debug tab and tells at the pointer what the shape under it draws', async () => {
    const { debug } = scriptedDebugger();
    const viewer = new ViewerDouble();
    const { container } = renderShell({ debugger: debug, viewer });
    fireEvent.click(screen.getByRole('tab', { name: t('tab.debug') }));
    await waitFor(() => expect(viewer.pickable).toContain('debug'));
    await screen.findByText('&[u8](size=44)');
    fireEvent.click(screen.getAllByRole('button', { name: t('debug.draw') })[0] ?? document.body);
    await screen.findByText('line over [-100, 100]');
    viewer.hit = { kind: 'debug', value: 0, shape: 0, object: { kind: 'Edge', index: 16 }, point: [0, 0, 0] };
    const overlay = container.querySelector('canvas.overlay');
    if (!overlay) {
      throw new Error('no overlay canvas');
    }
    fireEvent.pointerMove(overlay, { clientX: 5, clientY: 5 });
    const card = await screen.findByRole('tooltip');
    expect(within(card).getByText('EdgeId(16)')).toBeDefined();
    expect(within(card).getByText('line over [-100, 100]')).toBeDefined();
    fireEvent.pointerLeave(overlay);
    await waitFor(() => expect(screen.queryByRole('tooltip')).toBeNull());
  });

  it('has an inspector on the Debug tab that asks to select an object of the model', async () => {
    const { debug } = scriptedDebugger();
    renderShell({ debugger: debug });
    fireEvent.click(screen.getByRole('tab', { name: t('tab.debug') }));
    expect(await screen.findByText(t('debug.inspector'))).toBeDefined();
    expect(screen.getByText(t('debug.inspectHint'))).toBeDefined();
  });

  it('hides the model while the Debug tab asks so, and shows it again outside the tab', async () => {
    const { debug } = scriptedDebugger();
    const viewer = new ViewerDouble();
    renderShell({ debugger: debug, viewer });
    fireEvent.click(screen.getByRole('tab', { name: t('tab.debug') }));
    const hide = await screen.findByRole('button', { name: t('command.debugHideModel') });
    fireEvent.click(hide);
    await waitFor(() => expect(viewer.modelShown).toBe(false));
    fireEvent.click(screen.getByRole('tab', { name: t('tab.features') }));
    await waitFor(() => expect(viewer.modelShown).toBe(true));
    fireEvent.click(screen.getByRole('tab', { name: t('tab.debug') }));
    await waitFor(() => expect(viewer.modelShown).toBe(false));
  });

  it('says how to start a debugger when none runs, with the steps disabled', async () => {
    const { debug } = scriptedDebugger(false);
    renderShell({ debugger: debug });
    fireEvent.click(screen.getByRole('tab', { name: t('tab.debug') }));
    expect(await screen.findByText(t('debug.unavailable'))).toBeDefined();
    const step = screen.getByRole('button', { name: t('command.debugStepOver') });
    expect(step.hasAttribute('disabled')).toBe(true);
  });
});

/** A result of a part test as the runner reports it. */
function partTest(test: string, verdict: PartTestResult['verdict']): PartTestResult {
  return {
    test,
    description: `the test ${test}`,
    verdict,
    failures:
      verdict === 'failed'
        ? [{ reason: 'Extrude 1 fails with Parameter.LengthNotPositive', position: null, counter: false }]
        : [],
    changes: [],
    times: [{ feature: 'Extrude 1', time: 0.25, budget: null, check: 'unbudgeted' }],
    counterBudgets: [],
    snapshot: {
      test,
      outcome: { type: 'built' },
      bodies: [
        {
          name: 'Extrude 1 · Body()',
          solid: true,
          shells: 1,
          faces: 6,
          edges: 12,
          vertices: 8,
          genus: 0,
          volume: 2000,
          area: 1000,
          centroid: [10, 5, 5],
          min: [0, 0, 0],
          max: [20, 10, 10],
          faceNames: [],
        },
      ],
      counters: [],
    },
  };
}

/** The frame with part tests on a client that answers with `reports` in turn and records what it was asked. */
function withTests(reports: { tests: PartTestResult[] }[]) {
  const { debug } = scriptedDebugger();
  const asked: string[] = [];
  const next = () => Promise.resolve({ tests: reports.shift()?.tests ?? [], intersections: [] });
  const made: { tests: PartTests | null } = { tests: null };
  const rendered = renderShell({
    debugger: debug,
    partTests: (app) =>
      (made.tests ??= createPartTests({
        client: {
          run: next,
          approve: (tests) => {
            asked.push(`approve ${tests.join(',')}`);
            return next();
          },
          save: (test, description) => {
            asked.push(`save ${test} ${description}`);
            return next();
          },
          part: (test) => {
            asked.push(`part ${test}`);
            return Promise.resolve('{"part":true}');
          },
        },
        openPart: (content, test) => app.actions.openPart(content, partName(test)),
        savePart: () => app.actions.saveDocument(),
      })),
  });
  fireEvent.click(screen.getByRole('tab', { name: t('tab.debug') }));
  if (made.tests === null) {
    throw new Error('the frame made its part tests');
  }
  return { ...rendered, asked, tests: made.tests };
}

describe('Shell with part tests', () => {
  it('shows the tests by directory as soon as shown, with their details, and opens the part of one', async () => {
    const { asked, transport } = withTests([
      { tests: [partTest('extrude/blind/box', 'unchanged'), partTest('sketch/x', 'failed')] },
    ]);
    fireEvent.click(screen.getByRole('button', { name: t('command.partTests') }));
    expect(
      await screen.findByText(t('tests.summary', { count: 2, unchanged: 1, changed: 0, failed: 1 })),
    ).toBeDefined();
    expect(screen.getByText('extrude/blind')).toBeDefined();
    fireEvent.click(screen.getByText('box'));
    expect(screen.getByText('the test extrude/blind/box')).toBeDefined();
    expect(screen.getByText('Extrude 1 · Body()')).toBeDefined();
    expect(screen.getByText('2000')).toBeDefined();
    expect(screen.queryByRole('button', { name: t('tests.approve') })).toBeNull();
    fireEvent.click(screen.getByText('x'));
    expect(screen.getByText('Extrude 1 fails with Parameter.LengthNotPositive')).toBeDefined();
    fireEvent.click(screen.getByRole('button', { name: t('tests.open') }));
    await waitFor(() => expect(asked).toEqual(['part sketch/x']));
    await waitFor(() => expect(transport.requestsOf('openPart').map((r) => r.content)).toEqual(['{"part":true}']));
  });

  it('approves a changed test, and every changed test from the command toolbar', async () => {
    const changed = { tests: [partTest('a/b', 'changed'), partTest('a/c', 'changed')] };
    const { asked } = withTests([changed, changed, changed]);
    fireEvent.click(screen.getByRole('tab', { name: t('command.partTests') }));
    fireEvent.click(await screen.findByText('b'));
    fireEvent.click(screen.getByRole('button', { name: t('tests.approve') }));
    await waitFor(() => expect(asked).toEqual(['approve a/b']));
    const all = screen.getByRole('button', { name: t('command.approveChanged') });
    await waitFor(() => expect(all.hasAttribute('disabled')).toBe(false));
    fireEvent.click(all);
    await waitFor(() => expect(asked).toEqual(['approve a/b', 'approve a/b,a/c']));
  });

  it('keeps the open part as a new test from the form and shows it', async () => {
    const { asked } = withTests([{ tests: [] }, { tests: [partTest('extrude/blind/slot', 'changed')] }]);
    fireEvent.click(screen.getByRole('tab', { name: t('command.partTests') }));
    await screen.findByText(t('tests.summary', { count: 0, unchanged: 0, changed: 0, failed: 0 }));
    fireEvent.click(screen.getByRole('button', { name: t('command.saveAsTest') }));
    fireEvent.change(screen.getByLabelText(t('tests.draftName')), { target: { value: 'extrude/blind/slot' } });
    fireEvent.change(screen.getByLabelText(t('tests.draftDescription')), { target: { value: 'a slot' } });
    fireEvent.click(screen.getByRole('button', { name: t('tests.draftSave') }));
    await waitFor(() => expect(asked).toEqual(['save extrude/blind/slot a slot']));
    expect(await screen.findByText('the test extrude/blind/slot')).toBeDefined();
    expect(screen.queryByText(t('tests.draftTitle'))).toBeNull();
  });

  it('has no tab for the part tests where the build has none', () => {
    const { debug } = scriptedDebugger();
    renderShell({ debugger: debug });
    fireEvent.click(screen.getByRole('tab', { name: t('tab.debug') }));
    expect(screen.queryByRole('tab', { name: t('command.partTests') })).toBeNull();
  });
});

/** A storage of this tab in memory. */
function tabStorage(): Preferences {
  const items = new Map<string, string>();
  return {
    read: (key) => items.get(key) ?? null,
    write: (key, value) => {
      items.set(key, value);
      return true;
    },
  };
}

/** The nodes of the region of the fixture's sketch and the sketch, as an earlier session sent them. */
const HELD_NODES = NAMES.filter((node) => node.id === 10 || node.id === 12);

describe('Shell after a reload', () => {
  it('starts where the page was: the camera, the view, the open page with its draft and its active field', async () => {
    const memory = tabStorage();
    const camera = { orientation: [0, 0, 0.6, 0.8], target: [1, 2, 3], height: 40 } as const;
    keepView(memory, {
      camera,
      basePlanesShown: false,
      originShown: false,
      displayStyle: 'wireframe',
      commandTab: 'features',
      featureTab: 'features',
      debugColumn: 'debugger',
      evaluateTool: null,
      activeField: 'regions',
      held: {
        mode: {
          kind: 'editFeature',
          spec: {
            type: 'extrude',
            profile: [12],
            extent: { type: 'oneSide', end: { type: 'blind', length: 7 } },
            flip: false,
            start: { type: 'sketch' },
            draft: null,
            secondDraft: null,
            direction: null,
            result: { type: 'solid', operation: { type: 'newBody' } },
          },
          target: null,
          awaiting: [],
          preview: true,
        },
        selection: [],
        nodes: HELD_NODES,
      },
    });
    const viewer = new ViewerDouble();
    const { app, transport, getByRole } = renderShell({ viewer, memory });
    await waitFor(() => expect(app.store.getState().mode.kind).toBe('editFeature'));
    expect(transport.requestsOf('resync')).toEqual([{ type: 'resync', nodes: HELD_NODES, names: [12] }]);
    const { mode } = app.store.getState();
    expect(mode.kind === 'editFeature' && mode.draft.spec).toMatchObject({
      profile: [12],
      extent: { end: { length: 7 } },
    });
    expect(getByRole('listbox', { name: 'Bereiche' }).classList).toContain('active');
    expect(viewer.cameraState).toEqual(camera);
    expect(viewer.calls).not.toContain('showStandardView isometric');
    expect(viewer.originShown).toBe(false);
    expect(viewer.displayStyle).toBe('wireframe');

    // Leaving the page keeps where it is now, with the nodes of the names it holds.
    viewer.cameraState = { orientation: [0, 0, 0, 1], target: [5, 5, 5], height: 9 };
    act(() => {
      window.dispatchEvent(new Event('pagehide'));
    });
    expect(recallView(memory)).toMatchObject({
      camera: { target: [5, 5, 5], height: 9 },
      basePlanesShown: false,
      held: { mode: { kind: 'editFeature' } },
    });
  });

  it('opens the sketch again and keeps the camera instead of turning to the sketch', async () => {
    const memory = tabStorage();
    const camera = { orientation: [0, 0, 0, 1], target: [0, 0, 0], height: 12 } as const;
    keepView(memory, {
      camera,
      basePlanesShown: true,
      originShown: true,
      displayStyle: 'shadedWithEdges',
      commandTab: 'sketch',
      featureTab: 'features',
      debugColumn: 'debugger',
      evaluateTool: null,
      activeField: null,
      held: {
        mode: { kind: 'sketch', feature: 10 },
        selection: [],
        nodes: [{ id: 10, body: { type: 'numbered', owner: null, kind: 'Sketch', number: 1 } }],
      },
    });
    const viewer = new ViewerDouble();
    const { app, transport } = renderShell({ viewer, memory });
    await waitFor(() => expect(app.store.getState().mode.kind).toBe('sketch'));
    expect(transport.requestsOf('openSketch')).toEqual([
      { type: 'openSketch', feature: 10, quality: fineQuality(viewer.pixel) },
    ]);
    expect(viewer.calls).not.toContain('lookAt');
    expect(viewer.cameraState).toEqual(camera);
  });
  it('brings back the Evaluate tab', async () => {
    const memory = tabStorage();
    keepView(memory, {
      camera: null,
      basePlanesShown: true,
      originShown: true,
      displayStyle: 'shadedWithEdges',
      commandTab: 'evaluate',
      featureTab: 'features',
      debugColumn: 'debugger',
      evaluateTool: null,
      activeField: null,
      held: null,
    });
    const { app } = renderShell({ viewer: new ViewerDouble(), memory });
    await waitFor(() => expect(app.store.getState().part).not.toBeNull());
    expect(screen.getByRole('tab', { name: t('tab.evaluate') }).getAttribute('aria-selected')).toBe('true');
  });

  it('brings back the Debug tab with the sketch that was open, and follows a sketch that closes', async () => {
    const memory = tabStorage();
    keepView(memory, {
      camera: null,
      basePlanesShown: true,
      originShown: true,
      displayStyle: 'shadedWithEdges',
      commandTab: 'debug',
      featureTab: 'features',
      debugColumn: 'debugger',
      evaluateTool: null,
      activeField: null,
      held: {
        mode: { kind: 'sketch', feature: 10 },
        selection: [],
        nodes: [{ id: 10, body: { type: 'numbered', owner: null, kind: 'Sketch', number: 1 } }],
      },
    });
    const { debug } = scriptedDebugger();
    const { app } = renderShell({ viewer: new ViewerDouble(), memory, debugger: debug });
    await waitFor(() => expect(app.store.getState().mode.kind).toBe('sketch'));
    expect(screen.getByRole('tab', { name: t('tab.debug') }).getAttribute('aria-selected')).toBe('true');
    await act(() => app.actions.finishSketch());
    expect(screen.getByRole('tab', { name: t('tab.features') }).getAttribute('aria-selected')).toBe('true');
  });
  it('awaits the vertex of an extent up to a vertex: no OK, no preview, and the choice survives a reload', async () => {
    const memory = tabStorage();
    const first = renderShell({ viewer: new ViewerDouble(), memory });
    fireEvent.doubleClick(await row(feature('Extrude', 1)));
    const extent = await screen.findByRole('combobox', { name: t('extent.label') });
    fireEvent.change(extent, { target: { value: 'upToVertex' } });
    expect(await screen.findByText(t('extrude.vertexHint'))).toBeDefined();
    const oks = screen.getAllByRole('button', { name: t('common.ok') });
    expect(oks.map((button) => button.hasAttribute('disabled'))).toEqual([true, true]);
    const { mode } = first.app.store.getState();
    expect(mode.kind === 'editFeature' && mode.draft).toMatchObject({
      awaiting: ['end.upToVertex'],
      spec: { extent: { type: 'oneSide', end: { type: 'blind' } } },
      preview: { status: 'none' },
    });
    expect(await act(() => first.app.actions.commitFeature())).toBe(false);
    expect(first.transport.requestsOf('edit')).toEqual([]);

    act(() => {
      window.dispatchEvent(new Event('pagehide'));
    });
    cleanup();
    const second = renderShell({ viewer: new ViewerDouble(), memory });
    await waitFor(() => expect(second.app.store.getState().mode.kind).toBe('editFeature'));
    const shown = await screen.findByRole('combobox', { name: t('extent.label') });
    expect(shown instanceof HTMLSelectElement && shown.value).toBe('upToVertex');
    expect(second.transport.requestsOf('preview')).toEqual([]);
  });
});

describe('Shell with bug reports', () => {
  it('reports a bug from the title bar with a note, the captured part and where it went', async () => {
    const sent: BugReportRequest[] = [];
    renderShell({
      bugReporter: (app) =>
        createBugReporter({
          app,
          client: {
            report: (report) => {
              sent.push(report);
              return Promise.resolve('bug-reports/2026-10-26-120000');
            },
          },
        }),
    });
    fireEvent.click(await screen.findByRole('button', { name: t('command.bugReport') }));
    const dialog = screen.getByRole('dialog', { name: t('command.bugReport') });
    fireEvent.change(within(dialog).getByLabelText(t('bug.note')), { target: { value: 'the extrusion vanished' } });
    fireEvent.click(within(dialog).getByRole('button', { name: t('bug.send') }));
    expect(
      await within(dialog).findByText(t('bug.written', { directory: 'bug-reports/2026-10-26-120000' })),
    ).toBeDefined();
    expect(sent).toHaveLength(1);
    expect(sent[0]).toMatchObject({ note: 'the extrusion vanished', part: 'saved', attempted: null });
    fireEvent.click(within(dialog).getByRole('button', { name: t('common.close') }));
    expect(screen.queryByRole('dialog')).toBeNull();
  });

  it('marks faces in the 3D view with a note on each while the report is open, and selects nothing', async () => {
    const sent: BugReportRequest[] = [];
    const viewer = new ViewerDouble();
    const { app, container } = renderShell({
      viewer,
      bugReporter: (made) =>
        createBugReporter({
          app: made,
          client: {
            report: (report) => {
              sent.push(report);
              return Promise.resolve('bug-reports/r');
            },
          },
        }),
    });
    await row(feature('Sketch', 1));
    fireEvent.click(await screen.findByRole('button', { name: t('command.bugReport') }));
    const overlay = container.querySelector('canvas.overlay');
    if (!overlay) {
      throw new Error('no overlay canvas');
    }
    viewer.hit = { kind: 'face', name: 13, point: [0, 0, 0] };
    fireEvent.pointerDown(overlay, { button: 0, clientX: 5, clientY: 5 });
    expect(app.store.getState().selection).toEqual([]);
    expect(viewer.emphasis.find((set) => set.emphasis === 'selected')?.names).toEqual([13]);
    const dialog = screen.getByRole('dialog', { name: t('command.bugReport') });
    const note = within(dialog).getByPlaceholderText(t('bug.objectNotePlaceholder'));
    fireEvent.change(note, { target: { value: 'this face is missing' } });
    fireEvent.click(within(dialog).getByRole('button', { name: t('bug.send') }));
    await waitFor(() => expect(sent).toHaveLength(1));
    expect(sent[0]?.objects).toEqual([
      {
        kind: 'face',
        id: 13,
        name: 'object 13',
        note: 'this face is missing',
        fields: [{ label: 'id', value: '#13' }],
      },
    ]);
    fireEvent.click(within(dialog).getByRole('button', { name: t('common.close') }));
    fireEvent.pointerDown(overlay, { button: 0, clientX: 5, clientY: 5 });
    // With the report closed, a click selects again.
    expect(app.store.getState().selection).toEqual([13]);
  });

  it('offers no bug report where the build has none', async () => {
    renderShell();
    const button = await screen.findByRole('button', { name: t('command.bugReport') });
    expect(button.hasAttribute('disabled')).toBe(true);
  });
});

describe('Shell title bar', () => {
  it('runs the commands of the file from its menu', async () => {
    renderShell();
    await row(feature('Sketch', 1));
    fireEvent.click(screen.getByRole('button', { name: t('menu.file') }));
    const menu = screen.getByRole('menu', { name: t('menu.file') });
    expect(
      within(menu)
        .getAllByRole('menuitem')
        .map((item) => item.dataset['command']),
    ).toEqual([
      'newPart',
      'newAssembly',
      'openPart',
      'savePart',
      'downloadPart',
      'importStep',
      'exportStep',
      'exportStl',
    ]);
    fireEvent.click(within(menu).getByRole('menuitem', { name: t('command.openPart') }));
    expect(screen.queryByRole('menu')).toBeNull();
    expect(await screen.findByRole('dialog')).toBeDefined();
  });

  it('shows the versions of the application, the kernel and the protocol, copies them, and closes on Escape', async () => {
    const { environment } = renderShell();
    await row(feature('Sketch', 1));
    fireEvent.click(titleCommand(t('command.showVersion')));
    const dialog = await screen.findByRole('dialog', { name: t('command.showVersion') });
    const values = within(dialog)
      .getAllByRole('definition')
      .map((value) => value.textContent);
    expect(values).toEqual([
      TEST_BUILD.version,
      TEST_BUILD.commit,
      formatTime('de', TEST_BUILD.builtAt),
      'test',
      String(PROTOCOL_VERSION),
    ]);
    fireEvent.click(within(dialog).getByRole('button', { name: t('version.copy') }));
    expect(environment.copied).toHaveLength(1);
    expect(environment.copied[0]).toContain(`${t('version.commit')}: ${TEST_BUILD.commit ?? ''}`);
    fireEvent.keyDown(within(dialog).getByRole('button', { name: t('common.close') }), { key: 'Escape' });
    expect(screen.queryByRole('dialog')).toBeNull();
  });

  it('ends with the request log and then the bug report', () => {
    renderShell();
    const buttons = [...document.querySelectorAll<HTMLElement>('.titlebar .tb-btn')].map(
      (button) => button.dataset['command'],
    );
    expect(buttons.slice(-2)).toEqual(['requestLog', 'bugReport']);
  });
});
