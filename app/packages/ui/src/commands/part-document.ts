// The part as the user's document in the UI: the files a part is downloaded and exported as, the name a file gives
// the part it holds, the name an unnamed part is offered, and the flows the commands and dialogs share (storing,
// renaming, downloading, exporting, opening a file), with the questions they ask on the way.
import type { NamedBody } from '@purrametric/protocol';
import { type DocumentKind, nameLabel, openDocumentKind, partName, type StoredPart } from '@purrametric/store';

import { firstFreeName } from '../free-name';
import type { MessageKey, Translate } from '../i18n/i18n';
import { nameVocabulary } from '../i18n/vocabulary';
import type { NamingPurpose, PartDialog } from '../ui-store';
import { type CommandContext, offerFile } from './command';

/**
 * The extension of part files. The content is the kernel's own format; the extension only lets the file dialog offer
 * the user's parts.
 */
export const PART_FILE_EXTENSION = '.purr';

/**
 * The extension of the part and assembly files of the earlier application, which the kernel translates when one is
 * opened.
 */
export const EARLIER_FILE_EXTENSION = '.fwpart';

/** The extensions of the files that open as the document, as the file dialog takes them: separated by commas. */
export const OPENED_FILE_EXTENSIONS = `${PART_FILE_EXTENSION},${EARLIER_FILE_EXTENSION}`;

/** The extension of the STEP files a part is exported as, for other systems. */
export const STEP_FILE_EXTENSION = '.step';

/** The extension of the STL files the solids of a part are exported as, e.g. for 3D printing. */
export const STL_FILE_EXTENSION = '.stl';

/**
 * The characters a file name cannot hold on the common systems: control characters, and those Windows reserves, among
 * them the separators of paths. The browser makes the rest of a file name safe (e.g. a reserved name of a device).
 */
const RESERVED_IN_FILE_NAMES = /[\p{Cc}"*/:<>?\\|]/gu;

/** What stands for a reserved character in a file name. */
const RESERVED_REPLACEMENT = '_';

/**
 * The name of a file of the part named `name` with `extension`: the name with the characters a file name cannot hold
 * replaced, and the extension.
 *
 * # Preconditions
 * `name` is a part name.
 */
function fileNameOf(name: string, extension: string): string {
  return `${name.replace(RESERVED_IN_FILE_NAMES, RESERVED_REPLACEMENT)}${extension}`;
}

/**
 * The name of the file a part named `name` is downloaded as: the name with the characters a file name cannot hold
 * replaced, and the extension of part files.
 *
 * # Preconditions
 * `name` is a part name.
 */
export function partFileName(name: string): string {
  return fileNameOf(name, PART_FILE_EXTENSION);
}

/**
 * The name of the STEP file a part named `name` is exported as, made safe as `partFileName` makes it.
 *
 * # Preconditions
 * `name` is a part name.
 */
export function stepFileName(name: string): string {
  return fileNameOf(name, STEP_FILE_EXTENSION);
}

/**
 * The name of the STL file the solids of a part named `name` are exported as, made safe as `partFileName` makes it.
 *
 * # Preconditions
 * `name` is a part name.
 */
export function stlFileName(name: string): string {
  return fileNameOf(name, STL_FILE_EXTENSION);
}

/**
 * The name of the STL file of the solid named `body` of the part named `part`, when every solid gets a file of its
 * own: both as `stl.bodyFileName` words them, made safe as `partFileName` makes it.
 *
 * # Preconditions
 * `part` is a part name.
 */
export function stlBodyFileName(part: string, body: string, t: Translate): string {
  return fileNameOf(t('stl.bodyFileName', { part, body }), STL_FILE_EXTENSION);
}

/**
 * The name the file `fileName` gives the document it holds: the file's name without the extension of part files or
 * of the files of the earlier application (in any case); none if nothing is left.
 *
 * # Preconditions
 * None.
 */
export function nameOfFile(fileName: string): string | null {
  const lower = fileName.toLowerCase();
  const extension = [PART_FILE_EXTENSION, EARLIER_FILE_EXTENSION].find((known) => lower.endsWith(known));
  return partName(extension === undefined ? fileName : fileName.slice(0, -extension.length));
}

/** The texts that name a document of a kind: in the title bar, and the name an unnamed one is offered. */
export interface DocumentTexts {
  /** The title of an unnamed document. */
  readonly unnamed: MessageKey;
  /** The name an unnamed document is offered, with its `{number}`. */
  readonly defaultName: MessageKey;
  /** The label of the field the document is renamed in. */
  readonly rename: MessageKey;
  /** The tooltip of the title, which renames the document. */
  readonly renameTip: MessageKey;
}

/** The texts that name a document, by its kind. */
export const DOCUMENT_TEXTS: Readonly<Record<DocumentKind, DocumentTexts>> = {
  part: {
    unnamed: 'document.unnamed',
    defaultName: 'document.defaultName',
    rename: 'title.rename',
    renameTip: 'title.renameTip',
  },
  assembly: {
    unnamed: 'document.unnamedAssembly',
    defaultName: 'document.defaultAssemblyName',
    rename: 'title.renameAssembly',
    renameTip: 'title.renameAssemblyTip',
  },
};

/**
 * The name an unnamed document of `kind` is offered: its default name with the first number from 1 that no stored
 * document has.
 *
 * # Preconditions
 * None.
 *
 * # Cost
 * O(n) for n stored documents.
 */
export function suggestedName(stored: readonly StoredPart[], kind: DocumentKind, t: Translate): string {
  const { defaultName } = DOCUMENT_TEXTS[kind];
  return firstFreeName(new Set(stored.map((entry) => entry.name)), (number) => t(defaultName, { number }));
}

/**
 * Tries a change of the library that may replace another part named `name`; if it would, the user is asked, and it is
 * tried again replacing the other part if the user agrees.
 */
async function replacingIfConfirmed<R extends string>(
  { environment, t }: CommandContext,
  name: string,
  attempt: (replace: boolean) => Promise<R | 'taken'>,
): Promise<R | 'taken'> {
  const first = await attempt(false);
  return first === 'taken' && environment.confirm(t('confirm.replaceStored', { name })) ? attempt(true) : first;
}

/**
 * Stores the part under `name`, which becomes its name; the user is asked before another part of the name is
 * replaced. Resolves whether the part is stored now.
 *
 * # Preconditions
 * `name` is a part name.
 */
export async function storeUnder(context: CommandContext, name: string): Promise<boolean> {
  const { app } = context;
  return (await replacingIfConfirmed(context, name, (replace) => app.actions.storePart(name, replace))) === 'stored';
}

/**
 * Renames the part; the user is asked before a stored part renamed so replaces another of the name. Resolves whether
 * the part has the name now.
 *
 * # Preconditions
 * `name` is a part name.
 */
export async function renameTo(context: CommandContext, name: string): Promise<boolean> {
  const { app } = context;
  return (await replacingIfConfirmed(context, name, (replace) => app.actions.rename(name, replace))) === 'renamed';
}

/**
 * Downloads the part as the file of `name` (see `partFileName`); nothing if the kernel could not write the part.
 *
 * # Preconditions
 * `name` is a part name.
 */
export async function downloadAs(context: CommandContext, name: string): Promise<void> {
  const content = await context.app.actions.saveDocument();
  if (content !== null) {
    await offerFile(context, content, partFileName(name));
  }
}

/**
 * The solid Bodies of the applied part in the order of the main view, each with the name the user sees for it: what an
 * export writes, and what the dialog of the export as STL lists.
 *
 * # Preconditions
 * None.
 */
export function namedSolids({ state, uiState }: Pick<CommandContext, 'state' | 'uiState'>): NamedBody[] {
  const vocabulary = nameVocabulary(uiState.locale);
  return state.views.Main.bodies
    .filter((body) => body.solid)
    .map((body) => ({ body: body.name, name: nameLabel(state.names, body.name, vocabulary) }));
}

/**
 * Exports the solids of the applied part as the STEP file of `name` (see `stepFileName`), each named as the user sees
 * it and the file stamped with the time now; nothing if the kernel refused (the store tells the user why).
 *
 * # Preconditions
 * `name` is a part name.
 */
export async function exportStepAs(context: CommandContext, name: string): Promise<void> {
  const { app } = context;
  const bodies = namedSolids(context);
  const fileName = stepFileName(name);
  const content = await app.actions.exportStep({
    fileName,
    timeStamp: new Date().toISOString(),
    product: name,
    bodies,
  });
  if (content !== null) {
    await offerFile(context, content, fileName);
  }
}

/**
 * Names an unnamed part and does what it was named for: stores it under the name, or renames it and downloads it or
 * exports it as STEP; for an export as STL it only renames it, and the dialog of the export follows
 * (`dialogAfterNaming`). Resolves whether it was done; it is not if the user kept another stored part of the name, or
 * something failed.
 *
 * # Preconditions
 * `name` is a part name.
 */
export async function nameAnd(context: CommandContext, name: string, purpose: NamingPurpose): Promise<boolean> {
  if (purpose === 'store') {
    return storeUnder(context, name);
  }
  if (!(await renameTo(context, name))) {
    return false;
  }
  switch (purpose) {
    case 'download':
      await downloadAs(context, name);
      return true;
    case 'exportStep':
      await exportStepAs(context, name);
      return true;
    case 'exportStl':
      return true;
  }
}

/**
 * The dialog that follows the naming of the part for `purpose` once it is done: the dialog of the export for STL, whose
 * choices come after the name; none for the others, which are done with the naming.
 *
 * # Preconditions
 * None.
 */
export function dialogAfterNaming(purpose: NamingPurpose): PartDialog | null {
  return purpose === 'exportStl' ? { kind: 'exportStl' } : null;
}

/**
 * Opens the dialog that names the unnamed part before it is stored, downloaded or exported (`purpose`), offering a
 * name no stored part has.
 *
 * # Preconditions
 * None.
 */
export async function askName({ app, ui, t }: CommandContext, purpose: NamingPurpose): Promise<void> {
  const stored = (await app.actions.listStored()) ?? [];
  const suggestion = suggestedName(stored, openDocumentKind(app.store.getState()), t);
  ui.setState({ partDialog: { kind: 'naming', purpose, suggestion } });
}

/**
 * Lets the user choose a part file, or a file of the earlier application, and opens it, named after the file; tells
 * the user if it could not be read.
 *
 * # Preconditions
 * None.
 */
export async function openFromFile({ app, environment }: CommandContext): Promise<void> {
  const opened = await environment.openFile(OPENED_FILE_EXTENSIONS);
  switch (opened.kind) {
    case 'read':
      return app.actions.openPart(opened.content, nameOfFile(opened.name));
    case 'unreadable':
      app.actions.notify('error', { kind: 'fileUnreadable' });
      return;
    case 'cancelled':
      return;
  }
}
