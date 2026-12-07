// The table of the end-to-end test that drives every command of the tab SubD: it names every command the registry lists
// for the tab, and every test it names exists, so that a new tool cannot be added without a test.
import { describe, expect, it } from 'vitest';

// The suffix `?raw` makes the import the text of the file, whose default export the plugin cannot see.
// oxlint-disable-next-line import/default
import spec from '../../../../../e2e/subd-every-tool.spec.ts?raw';
import { SEPARATOR } from '../../commands/command';
import { SUBD_COMMANDS, SUBD_TAB } from './commands';

/** The rows of the table in the module comment of the spec: the command and the key of the test that covers it. */
function tableOf(text: string): readonly { readonly command: string; readonly test: string }[] {
  const begin = text.indexOf('// COVERAGE-TABLE-BEGIN');
  const end = text.indexOf('// COVERAGE-TABLE-END');
  if (begin < 0 || end < begin) {
    throw new Error('the spec has its table of coverage between the two markers');
  }
  return [...text.slice(begin, end).matchAll(/^\/\/ \| (\S+) \| (\S+) \|$/gm)]
    .map(([, command, key]) => ({ command: command ?? '', test: key ?? '' }))
    .filter(({ command }) => command !== 'command' && !command.startsWith('---'));
}

/** The keys in brackets at the start of the titles of the tests of the spec. */
function testKeysOf(text: string): readonly string[] {
  return [...text.matchAll(/^test\('\[([a-z-]+)\]/gm)].map(([, key]) => key ?? '');
}

/** The ids of the commands of the tab SubD, with the tool commands that are used on the page of a tool. */
function commandsOfTheTab(): readonly string[] {
  const ids = new Set<string>([
    ...SUBD_TAB.filter((id) => id !== SEPARATOR),
    ...SUBD_COMMANDS.map((entry) => entry.id),
  ]);
  return [...ids];
}

describe('the table of the test that drives every tool of the SubD tab', () => {
  const rows = tableOf(spec);
  const keys = testKeysOf(spec);

  it('names every command of the tab', () => {
    const named = new Set(rows.map(({ command }) => command));
    expect(commandsOfTheTab().filter((id) => !named.has(id))).toEqual([]);
  });

  it('names only commands of the tab, each once', () => {
    const known = new Set(commandsOfTheTab());
    expect(rows.map(({ command }) => command).filter((id) => !known.has(id))).toEqual([]);
    const commands = rows.map(({ command }) => command);
    expect(commands.filter((id, at) => commands.indexOf(id) !== at)).toEqual([]);
  });

  it('names for each command a test that exists, and every key of a test is one test only', () => {
    expect(rows.map(({ test }) => test).filter((key) => !keys.includes(key))).toEqual([]);
    expect(keys.filter((key, at) => keys.indexOf(key) !== at)).toEqual([]);
  });

  it('lists the tools of the registry among the commands, so that a new tool is missing from the table until it has a test', () => {
    expect(commandsOfTheTab()).toContain('subd.box');
    expect(commandsOfTheTab()).toContain('subd.match');
    expect(rows.length).toBeGreaterThan(60);
  });
});
