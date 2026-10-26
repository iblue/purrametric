// @vitest-environment jsdom
import { cleanup, fireEvent, render, screen } from '@testing-library/react';
import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest';

import { KEY_STEP, MAX_SHARE, Splitter } from './Splitter';

/** The size of the panel and of the space both panels share, as the test DOM, which lays nothing out, reports them. */
const PANEL = 300;
const SPACE = 1000;
const MIN = 200;

/** Renders a splitter beside a panel in a shared space, and records the sizes it reports. */
function renderSplitter(orientation: 'vertical' | 'horizontal', panel: 'before' | 'after') {
  const sizes: number[] = [];
  const resized = <div data-testid="panel" />;
  render(
    <div data-testid="space">
      {panel === 'before' && resized}
      <Splitter
        orientation={orientation}
        panel={panel}
        min={MIN}
        size={null}
        label="size"
        onResize={(size) => sizes.push(size)}
      />
      {panel === 'after' && resized}
    </div>,
  );
  return { sizes, bar: screen.getByRole('separator', { name: 'size' }) };
}

describe('Splitter', () => {
  beforeEach(() => {
    vi.spyOn(Element.prototype, 'getBoundingClientRect').mockImplementation(function (this: Element) {
      const extent = this.getAttribute('data-testid') === 'space' ? SPACE : PANEL;
      return new DOMRect(0, 0, extent, extent);
    });
    // The test DOM captures no pointer, although the browser's types declare the methods.
    Object.assign(Element.prototype, { setPointerCapture: () => undefined, releasePointerCapture: () => undefined });
  });
  afterEach(() => {
    cleanup();
    vi.restoreAllMocks();
  });

  it('grows the panel before it by the distance dragged, until the drag ends', () => {
    const { sizes, bar } = renderSplitter('vertical', 'before');
    fireEvent.pointerDown(bar, { pointerId: 1, clientX: 300 });
    fireEvent.pointerMove(bar, { pointerId: 1, clientX: 350 });
    fireEvent.pointerUp(bar, { pointerId: 1, clientX: 350 });
    fireEvent.pointerMove(bar, { pointerId: 1, clientX: 400 });
    expect(sizes).toEqual([PANEL + 50]);
  });

  it('grows the panel after it when moved up, and keeps it between its least size and its share of the space', () => {
    const { sizes, bar } = renderSplitter('horizontal', 'after');
    fireEvent.pointerDown(bar, { pointerId: 1, clientY: 500 });
    fireEvent.pointerMove(bar, { pointerId: 1, clientY: 480 });
    fireEvent.pointerMove(bar, { pointerId: 1, clientY: 0 });
    fireEvent.pointerMove(bar, { pointerId: 1, clientY: 1000 });
    expect(sizes).toEqual([PANEL + 20, SPACE * MAX_SHARE, MIN]);
  });

  it('moves with the arrow keys of its orientation only', () => {
    const { sizes, bar } = renderSplitter('vertical', 'before');
    fireEvent.keyDown(bar, { key: 'ArrowRight' });
    fireEvent.keyDown(bar, { key: 'ArrowLeft' });
    fireEvent.keyDown(bar, { key: 'ArrowUp' });
    expect(sizes).toEqual([PANEL + KEY_STEP, PANEL - KEY_STEP]);
  });
});
