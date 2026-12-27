import { ScriptedTransport } from '@purrametric/kernel-client/testing';
import { createApp, createBugReporter, memoryFonts, memoryLibrary } from '@purrametric/store';
import { describe, expect, it } from 'vitest';

import { SPEC_NAMES, SPEC_NUMBERS } from '../features/registry';
import { createUiStore } from '../ui-store';
import { command, currentCommandContext, type UiEnvironment } from './command';
import { runShortcut } from './current-context';
import { COMMANDS } from './registry';

/** An environment that is never asked. */
const ENVIRONMENT: UiEnvironment = {
  openFont: () => Promise.resolve({ kind: 'cancelled' }),
  openFile: () => Promise.resolve({ kind: 'cancelled' }),
  saveFile: () => Promise.resolve('saved'),
  openPage: () => undefined,
  confirm: () => false,
  copyText: () => Promise.resolve(false),
  nextFrame: () => () => undefined,
  motion: () => 'full',
  onMotionChange: () => () => undefined,
  systemTheme: () => 'light',
  onSystemThemeChange: () => () => undefined,
  onPixelRatioChange: () => () => undefined,
};

/** The context of the commands of an application that has not started, with bug reports. */
function context() {
  const app = createApp({
    transport: new ScriptedTransport(() => ({ kind: 'transport', failure: 'unreachable' })),
    storage: null,
    library: memoryLibrary(() => 0),
    fonts: memoryFonts(),
    now: () => 0,
    specNames: SPEC_NAMES,
    specNumbers: SPEC_NUMBERS,
    earlier: null,
  });
  const reporter = createBugReporter({ app, client: { report: () => Promise.resolve('bug-reports/r') } });
  return { reporter, context: currentCommandContext(app, createUiStore('en'), ENVIRONMENT, null, null, reporter) };
}

/** A key press without modifiers. */
const PLAIN = { ctrlKey: false, metaKey: false, shiftKey: false, altKey: false };

describe('every command', () => {
  it('takes its turn after what the user did in the open sketch, but for the few independent of it', () => {
    const { context: commands } = context();
    const waiting: (() => void)[] = [];
    commands.ui.setState({ sketchTurn: (act) => waiting.push(act) });
    const atOnce = COMMANDS.filter((entry) => {
      const before = waiting.length;
      entry.run(commands);
      return waiting.length === before;
    });
    const independent = COMMANDS.filter((entry) => entry.independent);
    expect(atOnce.map(({ id }) => id)).toEqual(independent.map(({ id }) => id));
    // What says what the next click or key means, and what the user needs where the kernel does not answer.
    expect(new Set(independent.map(({ id }) => id).filter((id) => !/^(?:tool|debug)\./u.test(id)))).toEqual(
      new Set(['bugReport', 'requestLog', 'searchCommands', 'construction', 'grid', 'angleRaster', 'origin']),
    );
  });

  it('runs in the state of its turn, if it is enabled in it, and for the menu it was chosen from', () => {
    const { context: commands } = context();
    const waiting: (() => void)[] = [];
    const seen: (string | undefined)[] = [];
    let enabled = false;
    const asked = command({
      id: 'test',
      icon: 'line',
      label: 'tool.line',
      tip: 'tool.line',
      enabled: () => enabled,
      run: ({ uiState }) => seen.push(uiState.locale, uiState.menu?.commands[0]),
    });
    const menu = { at: { x: 0, y: 0 }, commands: ['test'], target: null, occurrence: null };
    commands.ui.setState({ sketchTurn: (act) => waiting.push(act) });
    asked.run({ ...commands, uiState: { ...commands.uiState, menu } });
    commands.ui.setState({ locale: 'de', menu: null });
    waiting.shift()?.();
    expect(seen).toEqual([]);
    enabled = true;
    asked.run({ ...commands, uiState: { ...commands.uiState, menu } });
    waiting.shift()?.();
    expect(seen).toEqual(['de', 'test']);
  });
});

describe('runShortcut', () => {
  it('keeps a key whose command has to wait, and runs the one enabled in its turn', () => {
    const { context: commands } = context();
    const waiting: (() => void)[] = [];
    commands.ui.setState({ sketchTurn: (act) => waiting.push(act) });
    expect(runShortcut({ ...PLAIN, key: 'z', ctrlKey: true }, commands)).toBe(true);
    expect(waiting).toHaveLength(1);
    // Nothing to undo in its turn either: the key was the sketch's all the same.
    expect(() => waiting.shift()?.()).not.toThrow();
    // A key no command has is the browser's.
    expect(runShortcut({ ...PLAIN, key: 'q' }, commands)).toBe(false);
  });

  it('runs the enabled command whose shortcut the key is', () => {
    const { reporter, context: commands } = context();
    expect(runShortcut({ ...PLAIN, key: 'B', ctrlKey: true, shiftKey: true }, commands)).toBe(true);
    expect(reporter.store.getState().open).toBe(true);
  });

  it('runs nothing for a key without a command, or whose command is disabled', () => {
    const { context: commands } = context();
    expect(runShortcut({ ...PLAIN, key: 'q' }, commands)).toBe(false);
    // Undo needs a part with a history.
    expect(runShortcut({ ...PLAIN, key: 'z', ctrlKey: true }, commands)).toBe(false);
  });
});
