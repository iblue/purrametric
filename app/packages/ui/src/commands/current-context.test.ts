import { ScriptedTransport } from '@purrametric/kernel-client/testing';
import { createApp, createBugReporter, memoryFonts, memoryLibrary } from '@purrametric/store';
import { describe, expect, it } from 'vitest';

import { SPEC_NAMES, SPEC_NUMBERS } from '../features/registry';
import { createUiStore } from '../ui-store';
import type { UiEnvironment } from './command';
import { currentCommandContext, runShortcut } from './current-context';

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

describe('runShortcut', () => {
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
