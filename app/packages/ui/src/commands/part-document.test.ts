import { type ScriptedAnswer, ScriptedTransport } from '@purrametric/kernel-client/testing';
import { PROTOCOL_VERSION, type Request } from '@purrametric/protocol';
import { createApp, memoryLibrary, type PartLibrary } from '@purrametric/store';
import { describe, expect, it } from 'vitest';

import { SPEC_NAMES } from '../features/registry';
import { translate } from '../i18n/i18n';
import { createUiStore } from '../ui-store';
import type { OpenedFile, UiEnvironment } from './command';
import { currentCommandContext } from './current-context';
import {
  askName,
  downloadAs,
  nameAnd,
  nameOfFile,
  openFromFile,
  partFileName,
  renameTo,
  storeUnder,
  suggestedName,
} from './part-document';

/** A text in English. */
const t = translate.bind(null, 'en');

/** A kernel that opens every part and writes every part as `saved`. */
function answer(request: Request): ScriptedAnswer {
  if (request.body.type === 'hello') {
    return { kind: 'ok', body: { type: 'hello', version: PROTOCOL_VERSION, build: 'test', basePlanes: [] } };
  }
  if (request.body.type === 'savePart') {
    return { kind: 'ok', body: { type: 'partFile', content: 'saved' } };
  }
  return {
    kind: 'ok',
    body: {
      type: 'part',
      part: {
        features: [],
        rollback: 0,
        canUndo: false,
        canRedo: false,
        appearance: { part: null, features: [], faces: [] },
      },
      views: [],
    },
  };
}

/** An environment that answers every question as told, chooses `opened`, and records the questions and the files. */
class Environment implements UiEnvironment {
  readonly questions: string[] = [];
  readonly saved: { readonly content: string; readonly fileName: string }[] = [];
  constructor(
    public confirms = true,
    public opened: OpenedFile = { kind: 'cancelled' },
  ) {}
  openFile(): Promise<OpenedFile> {
    return Promise.resolve(this.opened);
  }
  saveFile(content: string, fileName: string): void {
    this.saved.push({ content, fileName });
  }
  openPage(): void {}
  confirm(question: string): boolean {
    this.questions.push(question);
    return this.confirms;
  }
  copyText(): Promise<boolean> {
    return Promise.resolve(false);
  }
}

/** A started application with its parts in `library`, and the context of its commands. */
async function started(library: PartLibrary = memoryLibrary(() => 0)) {
  const app = createApp({
    transport: new ScriptedTransport(answer),
    storage: null,
    library,
    now: () => 0,
    specNames: SPEC_NAMES,
  });
  await app.actions.start();
  const ui = createUiStore('en');
  const environment = new Environment();
  const context = () => currentCommandContext(app, ui, environment, null, null, null);
  return { app, ui, environment, library, context };
}

describe('partFileName', () => {
  it('is the name with the extension of part files', () => {
    expect(partFileName('Bracket 2 – öl')).toBe('Bracket 2 – öl.purr');
  });

  it('replaces what a file name cannot hold', () => {
    expect(partFileName('a/b\\c:d*e?f"g<h>i|j\tk')).toBe('a_b_c_d_e_f_g_h_i_j_k.purr');
  });
});

describe('nameOfFile', () => {
  it('is the name of the file without the extension of part files, in any case', () => {
    expect(nameOfFile('bracket.purr')).toBe('bracket');
    expect(nameOfFile('Bracket.PURR')).toBe('Bracket');
  });

  it('keeps any other extension, and is none when nothing is left', () => {
    expect(nameOfFile('bracket.part.json')).toBe('bracket.part.json');
    expect(nameOfFile('.purr')).toBeNull();
    expect(nameOfFile(' .purr')).toBeNull();
  });
});

describe('suggestedName', () => {
  it('takes the first number no stored part has', () => {
    expect(suggestedName([], t)).toBe('Part 1');
    const stored = [
      { name: 'Part 1', saved: 0 },
      { name: 'Part 3', saved: 0 },
      { name: 'Part 2', saved: 0 },
    ];
    expect(suggestedName(stored, t)).toBe('Part 4');
    expect(suggestedName([{ name: 'Part 2', saved: 0 }], t)).toBe('Part 1');
  });
});

describe('storeUnder', () => {
  it('stores the part, and asks before another part of the name is replaced', async () => {
    const { app, environment, library, context } = await started();
    await library.store('Gear', 'other', false);
    expect(await storeUnder(context(), 'Bracket')).toBe(true);
    expect(environment.questions).toEqual([]);
    environment.confirms = false;
    expect(await storeUnder(context(), 'Gear')).toBe(false);
    expect(environment.questions).toEqual([t('confirm.replaceStored', { name: 'Gear' })]);
    expect(await library.load('Gear')).toBe('other');
    expect(app.store.getState().document).toEqual({ name: 'Bracket', stored: true });
    environment.confirms = true;
    expect(await storeUnder(context(), 'Gear')).toBe(true);
    expect(await library.load('Gear')).toBe('saved');
  });
});

describe('renameTo', () => {
  it('renames the part, and asks before a stored part renamed so replaces another', async () => {
    const { app, environment, library, context } = await started();
    await library.store('Gear', 'other', false);
    expect(await renameTo(context(), 'Gear')).toBe(true);
    expect(environment.questions).toEqual([]);
    await storeUnder(context(), 'Bracket');
    environment.questions.length = 0;
    environment.confirms = false;
    expect(await renameTo(context(), 'Gear')).toBe(false);
    expect(environment.questions).toEqual([t('confirm.replaceStored', { name: 'Gear' })]);
    expect(app.store.getState().document).toEqual({ name: 'Bracket', stored: true });
  });
});

describe('downloadAs and nameAnd', () => {
  it('download the part as the file of its name', async () => {
    const { environment, context } = await started();
    await downloadAs(context(), 'Bracket');
    expect(environment.saved).toEqual([{ content: 'saved', fileName: 'Bracket.purr' }]);
  });

  it('name the part, then store or download it', async () => {
    const { app, environment, library, context } = await started();
    expect(await nameAnd(context(), 'Gear', 'download')).toBe(true);
    expect(app.store.getState().document).toEqual({ name: 'Gear', stored: false });
    expect(environment.saved).toEqual([{ content: 'saved', fileName: 'Gear.purr' }]);
    expect(await nameAnd(context(), 'Bracket', 'store')).toBe(true);
    expect(app.store.getState().document).toEqual({ name: 'Bracket', stored: true });
    expect(await library.load('Bracket')).toBe('saved');
  });

  it('do not download when the user keeps the stored part of the name', async () => {
    const { environment, library, context } = await started();
    await library.store('Bracket', 'other', false);
    await storeUnder(context(), 'Draft');
    environment.confirms = false;
    expect(await nameAnd(context(), 'Bracket', 'download')).toBe(false);
    expect(environment.saved).toEqual([]);
  });
});

describe('askName', () => {
  it('opens the naming dialog with a name no stored part has', async () => {
    const { ui, library, context } = await started();
    await library.store('Part 1', 'part', false);
    await askName(context(), 'download');
    expect(ui.getState().partDialog).toEqual({ kind: 'naming', purpose: 'download', suggestion: 'Part 2' });
  });
});

describe('openFromFile', () => {
  it('opens the chosen file named after it, tells the user of a file it cannot read, and ignores a cancel', async () => {
    const { app, environment, context } = await started();
    environment.opened = { kind: 'read', name: 'gear.purr', content: 'gear' };
    await openFromFile(context());
    expect(app.store.getState().document).toEqual({ name: 'gear', stored: false });
    environment.opened = { kind: 'unreadable' };
    await openFromFile(context());
    expect(app.store.getState().notices.map((notice) => notice.message)).toEqual([
      { kind: 'opened' },
      { kind: 'fileUnreadable' },
    ]);
    environment.opened = { kind: 'cancelled' };
    await openFromFile(context());
    expect(app.store.getState().notices).toHaveLength(2);
  });
});
