// @vitest-environment jsdom
// The sketcher in the shell: what the pointer shows, what a click then sends, and the order in which clicks, answers of
// the kernel and other commands meet. The scripted kernel solves nothing; it answers with the sketch it was given.
import { cleanup, fireEvent, waitFor } from '@testing-library/react';
import { afterEach, describe, expect, it } from 'vitest';

import { translate } from '../../i18n/i18n';
import { openSketchShell, pointerAt } from './sketch-shell.fixture';

afterEach(cleanup);

/** The origin of the test sketch. */
const ORIGIN = 50;

/** How the status line writes a position of the sketch. */
function coordinates(x: number, y: number): string {
  return translate('en', 'status.coordinates', { x, y });
}

/** Chooses a tool by its key. */
function press(key: string): void {
  fireEvent.keyDown(window, { key });
}

describe('What the pointer shows', () => {
  it('is what the click takes: beside the origin on its axis a free position with a tool, the origin to select', async () => {
    const { app, container, overlay } = await openSketchShell();
    const hover = () => app.store.getState().hover;
    const status = () => container.querySelector('.st-coords')?.textContent;
    fireEvent.pointerMove(overlay, pointerAt(20, 3));
    expect(hover()).toBe(ORIGIN);
    await waitFor(() => expect(status()).toBe(coordinates(20, 3)));
    press('c');
    fireEvent.pointerMove(overlay, pointerAt(20, 3));
    expect(hover()).toBeNull();
    // The position is on the axis, level with the origin.
    await waitFor(() => expect(status()).toBe(coordinates(20, 0)));
    fireEvent.pointerMove(overlay, pointerAt(3, 3));
    expect(hover()).toBe(ORIGIN);
    await waitFor(() => expect(status()).toBe(coordinates(0, 0)));
  });
});
