// The panels of the command toolbar: what a definition must meet, and the buttons a panel shows once a command was run
// from its menu.
import { describe, expect, it } from 'vitest';

import { MAX_PROMOTED, panel, shownCommands } from './panel';

/** A panel of the commands `a` to `f` in two sections, promoting the commands named. */
function lettered(promoted: readonly string[], look?: 'buttons' | 'segmented') {
  return panel({
    id: 'letters',
    label: 'panel.create',
    sections: [
      ['a', 'b', 'c'],
      ['d', 'e', 'f'],
    ],
    promoted,
    ...(look === undefined ? {} : { look }),
  });
}

describe('panel', () => {
  it('is a panel of buttons unless it says it is segmented', () => {
    expect(lettered(['a']).look).toBe('buttons');
    expect(lettered(['a'], 'segmented').look).toBe('segmented');
  });

  it('keeps the sections and the promoted commands as they are given', () => {
    const made = lettered(['c', 'a']);
    expect(made.sections).toEqual([
      ['a', 'b', 'c'],
      ['d', 'e', 'f'],
    ]);
    expect(made.promoted).toEqual(['c', 'a']);
  });

  it('refuses a panel that promotes none, or more than a panel may', () => {
    expect(() => lettered([])).toThrow('promotes 0 commands');
    expect(() => lettered(['a', 'b', 'c', 'd'])).toThrow(`not 1 to ${MAX_PROMOTED}`);
    expect(() => lettered(['a', 'b', 'c'])).not.toThrow();
  });

  it('refuses a command promoted twice, and one that is none of its commands', () => {
    expect(() => lettered(['a', 'a'])).toThrow('promotes a command twice');
    expect(() => lettered(['z'])).toThrow('promotes z, which is none of its commands');
  });

  it('refuses a command listed twice, and an empty section', () => {
    expect(() => panel({ id: 'twice', label: 'panel.create', sections: [['a'], ['a', 'b']], promoted: ['a'] })).toThrow(
      'lists a command twice',
    );
    expect(() => panel({ id: 'empty', label: 'panel.create', sections: [['a'], []], promoted: ['a'] })).toThrow(
      'has an empty section',
    );
  });
});

describe('shownCommands', () => {
  it('shows the promoted commands until one was run from the menu', () => {
    expect(shownCommands(lettered(['a', 'b', 'c']), undefined)).toEqual(['a', 'b', 'c']);
  });

  it('puts a command run from the menu first and drops the last of the promoted ones for it', () => {
    expect(shownCommands(lettered(['a', 'b', 'c']), 'e')).toEqual(['e', 'a', 'b']);
  });

  it('moves a promoted command that was run from the menu to the first place, keeping the others in order', () => {
    expect(shownCommands(lettered(['a', 'b', 'c']), 'c')).toEqual(['c', 'a', 'b']);
    expect(shownCommands(lettered(['a', 'b', 'c']), 'a')).toEqual(['a', 'b', 'c']);
  });

  it('shows as many buttons as the panel promotes', () => {
    expect(shownCommands(lettered(['a']), 'f')).toEqual(['f']);
    expect(shownCommands(lettered(['a', 'b']), 'f')).toEqual(['f', 'a']);
  });

  it('ignores a command that is none of the commands of the panel', () => {
    expect(shownCommands(lettered(['a', 'b']), 'removed')).toEqual(['a', 'b']);
  });

  it('keeps the segments of a segmented control as they are: they are the states of one setting', () => {
    expect(shownCommands(lettered(['a', 'b', 'c'], 'segmented'), 'e')).toEqual(['a', 'b', 'c']);
  });
});
