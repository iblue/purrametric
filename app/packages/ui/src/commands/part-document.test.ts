import { type ScriptedAnswer, ScriptedTransport } from '@purrametric/kernel-client/testing';
import { PROTOCOL_VERSION, type Request } from '@purrametric/protocol';
import { createApp, memoryFonts, memoryLibrary, type PartLibrary } from '@purrametric/store';
import type { Motion, Theme } from '@purrametric/viewer/api';
import { describe, expect, it } from 'vitest';

import { importFromFile, STEP_FILE_EXTENSIONS } from '../features/import-feature';
import { SPEC_NAMES, SPEC_NUMBERS } from '../features/registry';
import { translate } from '../i18n/i18n';
import { createUiStore } from '../ui-store';
import { currentCommandContext, type OpenedFile, type OpenedFont, type SavedFile, type UiEnvironment } from './command';
import {
  askName,
  dialogAfterNaming,
  downloadAs,
  exportStepAs,
  nameAnd,
  namedSolids,
  EARLIER_FILE_EXTENSION,
  nameOfFile,
  openFromFile,
  PART_FILE_EXTENSION,
  partFileName,
  renameTo,
  stepFileName,
  stlBodyFileName,
  stlFileName,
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
  if (request.body.type === 'exportStep') {
    const { fileName, product, bodies } = request.body;
    return { kind: 'ok', body: { type: 'stepFile', content: `${fileName} of ${product}, ${bodies.length} solids` } };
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
        variables: [],
        appearance: { part: null, features: [], faces: [] },
      },
      views: [],
      around: null,
      translated: null,
    },
  };
}

/** An environment that answers every question as told, chooses `opened`, and records the questions and the files. */
class Environment implements UiEnvironment {
  readonly questions: string[] = [];
  readonly saved: { readonly content: string | Uint8Array<ArrayBuffer>; readonly fileName: string }[] = [];
  constructor(
    public confirms = true,
    public opened: OpenedFile = { kind: 'cancelled' },
  ) {}
  /** The extensions each choice of a file offered, in order. */
  readonly accepted: string[] = [];
  openFile(accept: string): Promise<OpenedFile> {
    this.accepted.push(accept);
    return Promise.resolve(this.opened);
  }
  openFont(): Promise<OpenedFont> {
    return Promise.resolve({ kind: 'cancelled' });
  }
  /** What saving a file brings. */
  saving: SavedFile = 'saved';
  saveFile(content: string | Uint8Array<ArrayBuffer>, fileName: string): Promise<SavedFile> {
    this.saved.push({ content, fileName });
    return Promise.resolve(this.saving);
  }
  openPage(): void {}
  confirm(question: string): boolean {
    this.questions.push(question);
    return this.confirms;
  }
  copyText(): Promise<boolean> {
    return Promise.resolve(false);
  }
  nextFrame(): () => void {
    return () => undefined;
  }
  motion(): Motion {
    return 'full';
  }
  onMotionChange(): () => void {
    return () => undefined;
  }
  systemTheme(): Theme {
    return 'light';
  }
  onSystemThemeChange(): () => void {
    return () => undefined;
  }
  onPixelRatioChange(): () => void {
    return () => undefined;
  }
}

/** A started application with its parts in `library` on a kernel that answers as `kernel`, and the context of its commands. */
async function started(
  library: PartLibrary = memoryLibrary(() => 0),
  kernel: (request: Request) => ScriptedAnswer = answer,
) {
  const transport = new ScriptedTransport(kernel);
  const app = createApp({
    transport,
    storage: null,
    library,
    fonts: memoryFonts(),
    now: () => 0,
    specNames: SPEC_NAMES,
    specNumbers: SPEC_NUMBERS,
    earlier: null,
  });
  await app.actions.start();
  const ui = createUiStore('en');
  const environment = new Environment();
  const context = () => currentCommandContext(app, ui, environment, null, null, null);
  return { app, ui, environment, library, context, transport };
}

describe('partFileName', () => {
  it('is the name with the extension of part files', () => {
    expect(partFileName('Bracket 2 – öl')).toBe('Bracket 2 – öl.purr');
  });

  it('replaces what a file name cannot hold', () => {
    expect(partFileName('a/b\\c:d*e?f"g<h>i|j\tk')).toBe('a_b_c_d_e_f_g_h_i_j_k.purr');
  });
});

describe('stepFileName', () => {
  it('is the name made safe as for a part file, with the extension of STEP files', () => {
    expect(stepFileName('Bracket 2 – öl')).toBe('Bracket 2 – öl.step');
    expect(stepFileName('a/b:c')).toBe('a_b_c.step');
  });
});

describe('stlFileName and stlBodyFileName', () => {
  it('are the name of the part, or the part and the solid, made safe as for a part file, as STL files', () => {
    expect(stlFileName('Bracket 2 – öl')).toBe('Bracket 2 – öl.stl');
    expect(stlFileName('a/b:c')).toBe('a_b_c.stl');
    expect(stlBodyFileName('Bracket', 'Body of Extrude 1', t)).toBe('Bracket - Body of Extrude 1.stl');
    expect(stlBodyFileName('a/b', 'c:d', t)).toBe('a_b - c_d.stl');
  });
});

describe('namedSolids', () => {
  it('is none for a part without solids', async () => {
    const { context } = await started();
    expect(namedSolids(context())).toEqual([]);
  });
});

describe('exportStepAs', () => {
  it('saves the STEP file the kernel writes under the name of the part, stamped with the time', async () => {
    const { environment, context, transport } = await started();
    await exportStepAs(context(), 'Bracket');
    expect(environment.saved).toEqual([{ content: 'Bracket.step of Bracket, 0 solids', fileName: 'Bracket.step' }]);
    const [request] = transport.requestsOf('exportStep');
    expect(request).toMatchObject({ fileName: 'Bracket.step', product: 'Bracket', bodies: [] });
    expect(Number.isNaN(Date.parse(request?.timeStamp ?? ''))).toBe(false);
  });

  it('tells the user when the file cannot be written where they chose, and nothing when they cancel', async () => {
    const { app, environment, context } = await started();
    const errors = () =>
      app.store
        .getState()
        .notices.filter((notice) => notice.level === 'error')
        .map((notice) => notice.message);
    environment.saving = 'cancelled';
    await exportStepAs(context(), 'Bracket');
    expect(errors()).toEqual([]);
    environment.saving = 'unwritable';
    await exportStepAs(context(), 'Bracket');
    expect(errors()).toEqual([{ kind: 'fileUnwritable', file: 'Bracket.step' }]);
  });

  it('saves nothing when the kernel refuses', async () => {
    const { environment, context } = await started(
      memoryLibrary(() => 0),
      (request) =>
        request.body.type === 'exportStep'
          ? {
              kind: 'failed',
              error: { type: 'refused', error: { code: 'Export.NoSolid', objects: [], numbers: [], position: null } },
            }
          : answer(request),
    );
    await exportStepAs(context(), 'Bracket');
    expect(environment.saved).toEqual([]);
  });
});

describe('nameOfFile', () => {
  it('is the name of the file without the extension of part files, in any case', () => {
    expect(nameOfFile('bracket.purr')).toBe('bracket');
    expect(nameOfFile('Bracket.PURR')).toBe('Bracket');
  });

  it('is the name of a file of the earlier application without its extension, in any case', () => {
    expect(nameOfFile('bracket.fwpart')).toBe('bracket');
    expect(nameOfFile('Bracket.FWPART')).toBe('Bracket');
    // Only the last extension goes: the name of a file is what stands before it.
    expect(nameOfFile('bracket.purr.fwpart')).toBe('bracket.purr');
  });

  it('keeps any other extension, and is none when nothing is left', () => {
    expect(nameOfFile('bracket.part.json')).toBe('bracket.part.json');
    expect(nameOfFile('.purr')).toBeNull();
    expect(nameOfFile(' .purr')).toBeNull();
    expect(nameOfFile('.fwpart')).toBeNull();
  });
});

describe('suggestedName', () => {
  it('takes the first number no stored part has', () => {
    expect(suggestedName([], 'part', t)).toBe('Part 1');
    const stored = [
      { name: 'Part 1', saved: 0 },
      { name: 'Part 3', saved: 0 },
      { name: 'Part 2', saved: 0 },
    ];
    expect(suggestedName(stored, 'part', t)).toBe('Part 4');
    expect(suggestedName([{ name: 'Part 2', saved: 0 }], 'part', t)).toBe('Part 1');
  });

  it('offers an assembly the default name of an assembly, past the names of stored documents of either kind', () => {
    expect(suggestedName([], 'assembly', t)).toBe('Assembly 1');
    const stored = [
      { name: 'Assembly 1', saved: 0 },
      { name: 'Part 2', saved: 0 },
    ];
    expect(suggestedName(stored, 'assembly', t)).toBe('Assembly 2');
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

  it('name the part, then export it as STEP', async () => {
    const { app, environment, context } = await started();
    expect(await nameAnd(context(), 'Gear', 'exportStep')).toBe(true);
    expect(app.store.getState().document).toEqual({ name: 'Gear', stored: false });
    expect(environment.saved).toEqual([{ content: 'Gear.step of Gear, 0 solids', fileName: 'Gear.step' }]);
  });

  it('name the part before it is exported as STL, and leave the export to the dialog that follows', async () => {
    const { app, environment, context, transport } = await started();
    expect(await nameAnd(context(), 'Gear', 'exportStl')).toBe(true);
    expect(app.store.getState().document).toEqual({ name: 'Gear', stored: false });
    expect(environment.saved).toEqual([]);
    expect(transport.requestsOf('exportStl')).toEqual([]);
    expect(dialogAfterNaming('exportStl')).toEqual({ kind: 'exportStl' });
    for (const purpose of ['store', 'download', 'exportStep'] as const) {
      expect(dialogAfterNaming(purpose)).toBeNull();
    }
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
    // The chooser offers the part files and the files of the earlier application, which the kernel translates.
    const offered = `${PART_FILE_EXTENSION},${EARLIER_FILE_EXTENSION}`;
    expect(environment.accepted).toEqual([offered, offered, offered]);
    expect(offered).toBe('.purr,.fwpart');
  });

  it('opens a file of the earlier application named after it', async () => {
    const { app, environment, context } = await started();
    environment.opened = { kind: 'read', name: 'Gear.fwpart', content: 'an old gear' };
    await openFromFile(context());
    expect(app.store.getState().document).toEqual({ name: 'Gear', stored: false });
  });
});

describe('importFromFile', () => {
  it('opens the page of an import of the chosen STEP file, tells of a file it cannot read, and ignores a cancel', async () => {
    const { app, environment, context } = await started();
    environment.opened = { kind: 'read', name: 'bracket.step', content: 'ISO-10303-21;' };
    await importFromFile(context());
    const { mode } = app.store.getState();
    expect(mode.kind === 'editFeature' ? mode.draft.spec : null).toEqual({
      type: 'import',
      file: 'bracket.step',
      text: 'ISO-10303-21;',
    });
    expect(mode.kind === 'editFeature' ? mode.draft.previewable : null).toBe(true);
    await app.actions.cancelFeature();
    environment.opened = { kind: 'unreadable' };
    await importFromFile(context());
    expect(app.store.getState().notices.map((notice) => notice.message)).toContainEqual({ kind: 'fileUnreadable' });
    expect(app.store.getState().mode.kind).not.toBe('editFeature');
    environment.opened = { kind: 'cancelled' };
    await importFromFile(context());
    expect(app.store.getState().mode.kind).not.toBe('editFeature');
    expect(environment.accepted).toEqual([STEP_FILE_EXTENSIONS, STEP_FILE_EXTENSIONS, STEP_FILE_EXTENSIONS]);
  });
});
