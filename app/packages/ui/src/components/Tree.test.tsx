// @vitest-environment jsdom
// The trees of the left column with the keyboard: one stop of Tab, the arrow keys through the rows, what the keys of a
// row do, and the rollback bar moved from feature to feature.
import { cleanup, fireEvent, render, screen, waitFor } from '@testing-library/react';
import { afterEach, describe, expect, it, vi } from 'vitest';

import { type MessageKey, translate } from '../i18n/i18n';
import { rollbackAfter } from './FeatureTree';
import { renderShell } from './shell.fixture';
import { Tree } from './Tree';
import { TreeRow } from './TreeRow';

afterEach(cleanup);

/** A text in the language these tests render in. */
function t(key: MessageKey): string {
  return translate('de', key);
}

/** The text of the row that has the focus, empty if none has. */
function focusedRow(): string {
  return document.activeElement?.querySelector('.tree-name')?.textContent ?? '';
}

/** Presses `key` on what has the focus, and returns the text of the row that then has it. */
function press(key: string, modifiers: { readonly ctrlKey?: boolean; readonly shiftKey?: boolean } = {}): string {
  fireEvent.keyDown(document.activeElement ?? document.body, { key, ...modifiers });
  return focusedRow();
}

describe('a tree', () => {
  const row = { icon: 'part' as const, depth: 0 };

  it('is one stop of Tab, whose focus the arrow keys move through the rows', () => {
    render(
      <Tree label="tree">
        <TreeRow {...row} text="root" />
        <TreeRow {...row} depth={1} text="folder" expanded />
        <TreeRow {...row} depth={2} text="first" selected />
        <TreeRow {...row} depth={2} text="second" />
      </Tree>,
    );
    const tree = screen.getByRole('tree');
    tree.focus();
    expect(focusedRow()).toBe('first');
    expect(press('ArrowDown')).toBe('second');
    expect(press('ArrowDown')).toBe('second');
    expect(press('ArrowLeft')).toBe('folder');
    expect(press('ArrowRight')).toBe('first');
    expect(press('Home')).toBe('root');
    expect(press('ArrowUp')).toBe('root');
    expect(press('End')).toBe('second');
    // Shift+Tab leaves the tree, and Tab comes back to the row it left.
    press('Tab', { shiftKey: true });
    expect(tree.tabIndex).toBe(-1);
    if (document.activeElement instanceof HTMLElement) {
      document.activeElement.blur();
    }
    expect(tree.tabIndex).toBe(0);
    tree.focus();
    expect(focusedRow()).toBe('second');
    // The pointer gives the focus to nothing.
    expect(fireEvent.mouseDown(screen.getByText('first'))).toBe(false);
    expect(document.activeElement).toBe(document.body);
  });

  it('does with the keys of a row what its clicks do', () => {
    const [click, open] = [vi.fn<(multiple: boolean) => void>(), vi.fn<(multiple: boolean) => void>()];
    const [toggle, edit] = [vi.fn<() => void>(), vi.fn<() => void>()];
    render(
      <Tree label="tree">
        <TreeRow {...row} text="feature" expanded={false} onClick={click} onToggle={toggle} onDoubleClick={edit} />
        <TreeRow {...row} text="folder" expanded onClick={open} />
      </Tree>,
    );
    screen.getByRole('tree').focus();
    press(' ');
    press(' ', { ctrlKey: true });
    expect(click.mock.calls).toEqual([[false], [true]]);
    press('Enter');
    press('ArrowRight');
    expect([edit.mock.calls.length, toggle.mock.calls.length]).toEqual([1, 1]);
    // Nothing is open to close: the arrow looks for a parent, of which the first row has none.
    expect(press('ArrowLeft')).toBe('feature');
    press('ArrowDown');
    press('ArrowLeft');
    press('Enter');
    expect(open.mock.calls).toEqual([[false], [false]]);
    expect(click).toHaveBeenCalledTimes(2);
  });
});

describe('the rollback bar', () => {
  it('goes to the next stop, the first and the last', () => {
    const stops = [0, 2, 3];
    expect(['ArrowUp', 'ArrowDown', 'Home', 'End', 'a'].map((key) => rollbackAfter(key, stops, 2))).toEqual([
      0,
      3,
      0,
      3,
      null,
    ]);
    // Between two stops, where a consumed feature lies.
    expect(['ArrowUp', 'ArrowDown'].map((key) => rollbackAfter(key, stops, 1))).toEqual([0, 2]);
    expect(['ArrowDown', 'End'].map((key) => rollbackAfter(key, stops, 3))).toEqual([null, null]);
  });

  it('moves before the feature at the top above it, with what that one consumes', async () => {
    const { transport } = renderShell();
    await screen.findByText(`${t('token.Extrude')} 1`);
    const bar = screen.getByRole('separator', { name: t('tree.rollback') });
    bar.focus();
    expect(bar.getAttribute('aria-valuenow')).toBe(bar.getAttribute('aria-valuemax'));
    fireEvent.keyDown(bar, { key: 'Home' });
    await waitFor(() =>
      expect(transport.requestsOf('edit')).toEqual([
        { type: 'edit', edit: { type: 'setRollback', position: 0 }, quality: null },
      ]),
    );
  });
});
