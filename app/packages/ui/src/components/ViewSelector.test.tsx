// @vitest-environment jsdom
// The view selector in the shell: what shows it and puts it away, what the pointer and the keys do while it is shown.
// The viewer's double says which face lies under the pointer; the faces themselves are tested with the viewer.
import { act, cleanup, fireEvent, screen } from '@testing-library/react';
import { afterEach, describe, expect, it } from 'vitest';

import { SPACE_KEY } from '../commands/command';
import { type MessageKey, translate } from '../i18n/i18n';
import { POINTER_CARD_OFFSET } from './DebugHoverCard';
import { renderShell, ViewerDouble } from './shell.fixture';

afterEach(cleanup);

/** The space bar pressed without a modifier. */
const SPACE = { key: SPACE_KEY, code: 'Space' };

/** A position of the pointer on the view, in CSS pixels. */
const AT = { clientX: 300, clientY: 200 };

/** A text in the language these tests render in. */
function t(key: MessageKey): string {
  return translate('en', key);
}

/** The shell with a part, once its tree shows; with the overlay canvas, which takes the pointer of the view. */
async function setup(viewer: ViewerDouble | 'unavailable' = new ViewerDouble()) {
  const rendered = renderShell({ viewer, languages: ['en'] });
  await screen.findByText(`${t('token.Sketch')} 1`);
  const overlay = rendered.container.querySelector('canvas.overlay');
  if (!(overlay instanceof HTMLElement)) {
    throw new Error('the viewport has an overlay canvas');
  }
  return { ...rendered, overlay };
}

/** The button of the selector's command in the HUD. */
function button(): HTMLElement {
  return screen.getByRole('button', { name: t('view.selector') });
}

/** Whether the selector is shown: its command is on. */
function shown(): boolean {
  return button().getAttribute('aria-pressed') === 'true';
}

/** How often the viewer was asked for something, by the name of the call. */
function count(viewer: ViewerDouble, call: string): number {
  return viewer.calls.filter((made) => made === call).length;
}

describe('the view selector', () => {
  it('is shown by Space and by its button, which names the key', async () => {
    const viewer = new ViewerDouble();
    await setup(viewer);
    expect(shown()).toBe(false);
    expect(button().getAttribute('aria-keyshortcuts')).toBe('Space');
    expect(button().title).toContain(t('key.space'));
    // The key is taken: the page does not scroll.
    expect(fireEvent.keyDown(window, SPACE)).toBe(false);
    expect(shown()).toBe(true);
    expect(count(viewer, 'showViewSelector')).toBe(1);
    fireEvent.click(button());
    expect(shown()).toBe(false);
    expect(count(viewer, 'closeViewSelector')).toBe(1);
    fireEvent.click(button());
    expect(shown()).toBe(true);
    expect(count(viewer, 'showViewSelector')).toBe(2);
  });

  it('highlights and names the face under the pointer, the one behind it with Alt', async () => {
    const viewer = new ViewerDouble();
    const { overlay } = await setup(viewer);
    fireEvent.keyDown(window, SPACE);
    expect(screen.queryByRole('tooltip')).toBeNull();
    viewer.selectorFaces = { front: 'frontTop', behind: 'backBottom' };
    fireEvent.pointerMove(overlay, AT);
    const tag = screen.getByRole('tooltip');
    expect(tag.textContent).toBe(t('view.frontTop'));
    expect(tag.style.left).toBe(`${AT.clientX + POINTER_CARD_OFFSET}px`);
    expect(tag.style.top).toBe(`${AT.clientY + POINTER_CARD_OFFSET}px`);
    expect(viewer.selectorHighlight).toBe('frontTop');
    fireEvent.pointerMove(overlay, { ...AT, altKey: true });
    expect(screen.getByRole('tooltip').textContent).toBe(t('view.backBottom'));
    expect(viewer.selectorHighlight).toBe('backBottom');
    // Beside the faces and away from the view there is nothing to name.
    viewer.selectorFaces = { front: null, behind: null };
    fireEvent.pointerMove(overlay, AT);
    expect(screen.queryByRole('tooltip')).toBeNull();
    expect(viewer.selectorHighlight).toBeNull();
    viewer.selectorFaces = { front: 'left', behind: null };
    fireEvent.pointerMove(overlay, AT);
    expect(viewer.selectorHighlight).toBe('left');
    fireEvent.pointerLeave(overlay);
    expect(screen.queryByRole('tooltip')).toBeNull();
    expect(viewer.selectorHighlight).toBeNull();
  });

  it('names the face under a pointer that rests on the view as soon as it is shown', async () => {
    const viewer = new ViewerDouble();
    const { overlay } = await setup(viewer);
    viewer.selectorFaces = { front: 'top', behind: null };
    fireEvent.pointerMove(overlay, AT);
    expect(screen.queryByRole('tooltip')).toBeNull();
    fireEvent.keyDown(window, SPACE);
    expect(screen.getByRole('tooltip').textContent).toBe(t('view.top'));
    expect(viewer.selectorHighlight).toBe('top');
    // A pointer that left the view names nothing when the selector is shown again.
    fireEvent.keyDown(window, SPACE);
    fireEvent.pointerLeave(overlay);
    fireEvent.keyDown(window, SPACE);
    expect(shown()).toBe(true);
    expect(screen.queryByRole('tooltip')).toBeNull();
  });

  it('names the face the camera moves under a resting pointer', async () => {
    const viewer = new ViewerDouble();
    const { overlay } = await setup(viewer);
    fireEvent.keyDown(window, SPACE);
    viewer.selectorFaces = { front: 'top', behind: null };
    fireEvent.pointerMove(overlay, AT);
    expect(screen.getByRole('tooltip').textContent).toBe(t('view.top'));
    act(() => viewer.selectorPointed?.('frontTop'));
    const tag = screen.getByRole('tooltip');
    expect(tag.textContent).toBe(t('view.frontTop'));
    expect(tag.style.left).toBe(`${AT.clientX + POINTER_CARD_OFFSET}px`);
    act(() => viewer.selectorPointed?.(null));
    expect(screen.queryByRole('tooltip')).toBeNull();
    // Without a pointer on the view there is no place for a tag.
    fireEvent.pointerLeave(overlay);
    act(() => viewer.selectorPointed?.('front'));
    expect(screen.queryByRole('tooltip')).toBeNull();
  });

  it('finds the face under a resting pointer again when Alt is pressed or released', async () => {
    const viewer = new ViewerDouble();
    const { overlay } = await setup(viewer);
    fireEvent.keyDown(window, SPACE);
    viewer.selectorFaces = { front: 'front', behind: 'back' };
    fireEvent.pointerMove(overlay, AT);
    // Alt alone would move the focus to the browser's menu: its default is prevented.
    expect(fireEvent.keyDown(window, { key: 'Alt', altKey: true })).toBe(false);
    expect(screen.getByRole('tooltip').textContent).toBe(t('view.back'));
    expect(viewer.selectorHighlight).toBe('back');
    expect(fireEvent.keyUp(window, { key: 'Alt' })).toBe(false);
    expect(screen.getByRole('tooltip').textContent).toBe(t('view.front'));
    expect(shown()).toBe(true);
    // Without the selector the key is the browser's again.
    fireEvent.keyDown(window, { key: 'Escape' });
    expect(fireEvent.keyDown(window, { key: 'Alt', altKey: true })).toBe(true);
  });

  it.each([
    { name: 'the nearest face', altKey: false, view: 'rightTop' },
    { name: 'with Alt the face behind it', altKey: true, view: 'isometricBackLeftBottom' },
  ] as const)('turns the view to $name on a click and goes away', async ({ altKey, view }) => {
    const viewer = new ViewerDouble();
    const { app, overlay } = await setup(viewer);
    const mode = app.store.getState().mode;
    viewer.calls.length = 0;
    fireEvent.keyDown(window, SPACE);
    viewer.selectorFaces = { front: 'rightTop', behind: 'isometricBackLeftBottom' };
    // What of the model lies under the pointer is not selected: the pointer is the selector's.
    viewer.hit = { kind: 'face', name: 13, point: [0, 0, 0] };
    fireEvent.pointerMove(overlay, { ...AT, altKey });
    fireEvent.pointerDown(overlay, { ...AT, button: 0, altKey });
    expect(viewer.calls.filter((call) => call.startsWith('showStandardView'))).toEqual([`showStandardView ${view}`]);
    expect(shown()).toBe(false);
    expect(count(viewer, 'closeViewSelector')).toBe(1);
    expect(screen.queryByRole('tooltip')).toBeNull();
    expect(app.store.getState().selection).toEqual([]);
    expect(app.store.getState().mode).toBe(mode);
  });

  it('goes away on a click beside its faces, leaving the view and the selection alone', async () => {
    const viewer = new ViewerDouble();
    const { app, overlay } = await setup(viewer);
    viewer.calls.length = 0;
    fireEvent.keyDown(window, SPACE);
    viewer.hit = { kind: 'face', name: 13, point: [0, 0, 0] };
    // The other buttons move the view (the navigation's part) and leave the selector.
    fireEvent.pointerDown(overlay, { ...AT, button: 1 });
    expect(shown()).toBe(true);
    fireEvent.pointerDown(overlay, { ...AT, button: 0 });
    expect(shown()).toBe(false);
    expect(viewer.calls.filter((call) => call.startsWith('showStandardView'))).toEqual([]);
    expect(app.store.getState().selection).toEqual([]);
    // The pointer is the mode's again.
    fireEvent.pointerDown(overlay, { ...AT, button: 0 });
    expect(app.store.getState().selection).toEqual([13]);
  });

  it.each(['Escape', SPACE_KEY])('goes away on %j without ending the sketch that is open', async (key) => {
    const viewer = new ViewerDouble();
    const { app } = await setup(viewer);
    fireEvent.doubleClick(screen.getByText(`${t('token.Sketch')} 1`));
    await screen.findByText(t('sketch.status.full'), { selector: '.pm-note' });
    const mode = app.store.getState().mode;
    viewer.calls.length = 0;
    fireEvent.keyDown(window, SPACE);
    expect(shown()).toBe(true);
    fireEvent.keyDown(window, { key });
    expect(shown()).toBe(false);
    expect(app.store.getState().mode).toBe(mode);
    expect(viewer.calls.filter((call) => call.startsWith('showStandardView'))).toEqual([]);
    expect(count(viewer, 'closeViewSelector')).toBe(1);
  });

  it('goes away on a press outside of the view and when the context menu of the view opens', async () => {
    const viewer = new ViewerDouble();
    const { overlay } = await setup(viewer);
    fireEvent.keyDown(window, SPACE);
    fireEvent.pointerDown(screen.getByText(`${t('token.Sketch')} 1`));
    expect(shown()).toBe(false);
    // A press on its own button leaves the selector to the button's click, which puts it away once.
    fireEvent.keyDown(window, SPACE);
    fireEvent.pointerDown(button());
    expect(shown()).toBe(true);
    fireEvent.click(button());
    expect(shown()).toBe(false);
    fireEvent.keyDown(window, SPACE);
    fireEvent.pointerDown(overlay, { ...AT, button: 2 });
    fireEvent.pointerUp(overlay, { ...AT, button: 2 });
    expect(screen.getByRole('menu')).toBeTruthy();
    expect(shown()).toBe(false);
  });

  it('takes the hover of the mode away while it is shown', async () => {
    const viewer = new ViewerDouble();
    const { app, overlay } = await setup(viewer);
    viewer.hit = { kind: 'face', name: 13, point: [0, 0, 0] };
    fireEvent.pointerMove(overlay, AT);
    expect(app.store.getState().hover).toBe(13);
    fireEvent.keyDown(window, SPACE);
    expect(app.store.getState().hover).toBeNull();
    fireEvent.pointerMove(overlay, AT);
    expect(app.store.getState().hover).toBeNull();
  });

  it('is not shown and hidden in turn by a held Space', async () => {
    await setup();
    fireEvent.keyDown(window, { ...SPACE, repeat: true });
    expect(shown()).toBe(false);
    fireEvent.keyDown(window, SPACE);
    fireEvent.keyDown(window, { ...SPACE, repeat: true });
    expect(shown()).toBe(true);
  });

  it.each(['ctrlKey', 'metaKey', 'altKey', 'shiftKey', 'isComposing'])(
    'leaves Space with %s alone',
    async (modifier) => {
      await setup();
      expect(fireEvent.keyDown(window, { ...SPACE, [modifier]: true })).toBe(true);
      expect(shown()).toBe(false);
    },
  );

  it.each(['input', 'textarea', 'select', 'button', 'a', 'contenteditable'])(
    'leaves Space in %s alone',
    async (kind) => {
      const { container } = await setup();
      const field = document.createElement(kind === 'contenteditable' ? 'div' : kind);
      if (kind === 'contenteditable') {
        field.setAttribute('contenteditable', 'true');
      }
      if (kind === 'a') {
        field.setAttribute('href', '#');
      }
      container.append(field);
      expect(fireEvent.keyDown(field, SPACE)).toBe(true);
      expect(shown()).toBe(false);
    },
  );

  it('leaves a Space alone that something else has taken', async () => {
    const { container } = await setup();
    container.addEventListener('keydown', (event) => event.preventDefault());
    fireEvent.keyDown(container, SPACE);
    expect(shown()).toBe(false);
  });

  it('cannot be shown without a 3D view', async () => {
    await setup('unavailable');
    expect(button().hasAttribute('disabled')).toBe(true);
    expect(fireEvent.keyDown(window, SPACE)).toBe(true);
    expect(shown()).toBe(false);
  });
});
