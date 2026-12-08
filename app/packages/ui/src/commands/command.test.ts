// The helpers of commands: the lists of command ids with separators, and the keys of shortcuts.
import { describe, expect, it } from 'vitest';

import { ariaKeyShortcuts, ctrl, key, matches, SEPARATOR, sectioned, separated, shift } from './command';

/** A key event of a key, with the modifiers named set. */
function press(name: string, modifiers: { ctrlKey?: boolean; shiftKey?: boolean } = {}) {
  return { key: name, ctrlKey: false, metaKey: false, shiftKey: false, altKey: false, ...modifiers };
}

describe('sectioned', () => {
  it('splits a list at its separators', () => {
    expect(sectioned(['a', 'b', SEPARATOR, 'c', SEPARATOR, 'd', 'e'])).toEqual([['a', 'b'], ['c'], ['d', 'e']]);
  });

  it('is the inverse of separated', () => {
    const groups = [['a', 'b'], ['c'], ['d', 'e']];
    expect(sectioned(separated(groups))).toEqual(groups);
  });

  it('leaves no empty section, whatever the separators do', () => {
    expect(sectioned([SEPARATOR, 'a', SEPARATOR, SEPARATOR, 'b', SEPARATOR])).toEqual([['a'], ['b']]);
    expect(sectioned([SEPARATOR])).toEqual([]);
  });

  it('is one section for a list without a separator, and none for an empty list', () => {
    expect(sectioned(['a', 'b'])).toEqual([['a', 'b']]);
    expect(sectioned([])).toEqual([]);
  });
});

describe('shift', () => {
  it('is a key with Shift and no Ctrl, which only a press with Shift matches', () => {
    expect(shift('s')).toEqual({ key: 's', ctrl: false, shift: true });
    expect(matches(shift('s'), press('S', { shiftKey: true }))).toBe(true);
    expect(matches(shift('s'), press('s'))).toBe(false);
    expect(matches(shift('s'), press('S', { shiftKey: true, ctrlKey: true }))).toBe(false);
  });

  it('keeps the plain key for the key alone, so that the two shortcuts of one letter tell apart', () => {
    expect(matches(key('s'), press('s'))).toBe(true);
    expect(matches(key('s'), press('S', { shiftKey: true }))).toBe(false);
    expect(ariaKeyShortcuts(shift('s'))).toBe('Shift+S');
    expect(ariaKeyShortcuts(key('s'))).toBe('S');
    expect(ariaKeyShortcuts(ctrl('s', true))).toBe('Control+Shift+S');
  });
});
