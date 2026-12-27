// A command: something the user can do from the command toolbar, a context menu or a keyboard shortcut. Each command
// says whether it is enabled in the current state and what it does; the frame only lists commands by id.
import {
  type App,
  type AppState,
  type BugReporter,
  type Debugger,
  type DebuggerState,
  isReady,
  type PartTests,
  type PartTestsState,
} from '@purrametric/store';
import type { Motion, Theme, Viewer } from '@purrametric/viewer/api';
import type { StoreApi } from 'zustand/vanilla';

import { type MessageKey, type MessageParams, translate, type Translate } from '../i18n/i18n';
import type { IconName } from '../icons';
import { inTurn } from '../sketch-turn';
import type { UiState } from '../ui-store';

/** What the browser provides for files, pages and questions; replaced in tests. */
export interface UiEnvironment {
  /**
   * Lets the user choose a file of text and resolves with its name and content, or with why there is none: the user
   * cancelled, or the file could not be read. `accept` lists the extensions the chooser offers, separated by commas
   * (e.g. `.step,.stp`).
   */
  openFile(accept: string): Promise<OpenedFile>;
  /**
   * Lets the user choose a font file and resolves with its name and bytes, or with why there are none. A file larger
   * than a font the kernel takes is not read.
   */
  openFont(): Promise<OpenedFont>;
  /**
   * Offers content, text or bytes, as a file named `fileName`: as a download in a browser, in the system's dialog to
   * save a file on a desktop. Resolves with what came of it.
   */
  saveFile(content: string | Uint8Array<ArrayBuffer>, fileName: string): Promise<SavedFile>;
  /** Opens a page beside the app: in a new tab of a browser, in the system's browser on a desktop. */
  openPage(url: string): void;
  /** Asks the user to confirm something that cannot be undone. */
  confirm(question: string): boolean;
  /** Puts text on the clipboard; resolves whether the browser let it. */
  copyText(text: string): Promise<boolean>;
  /**
   * Calls `callback` once, before the page draws its next frame, with the time of that frame in milliseconds (of one
   * clock for every frame); returns what cancels the call. What moves over several frames is timed by it.
   */
  nextFrame(callback: (time: number) => void): () => void;
  /** The motion the user's system asks for now: `reduced` where the user asked to reduce motion, else `full`. */
  motion(): Motion;
  /** Calls `listener` with the motion the user's system asks for whenever it changes, until the returned function is called. */
  onMotionChange(listener: (motion: Motion) => void): () => void;
  /** The theme the user's system asks for now: `dark` where the user set the system to dark, else `light`. */
  systemTheme(): Theme;
  /**
   * Calls `listener` with the theme the user's system asks for whenever it changes, until the returned function is
   * called.
   */
  onSystemThemeChange(listener: (theme: Theme) => void): () => void;
  /**
   * Calls `listener` whenever the screen shows another number of pixels per pixel of the page, e.g. when the window
   * moves to a screen with another scale or the page is zoomed, until the returned function is called.
   */
  onPixelRatioChange(listener: () => void): () => void;
}

/** What came of letting the user choose a file. */
export type OpenedFile =
  /** The file was read; `name` is its name as the user's system gives it, e.g. `bracket.purr`. */
  | { readonly kind: 'read'; readonly name: string; readonly content: string }
  | { readonly kind: 'cancelled' }
  /** The browser could not read the chosen file, e.g. because it was removed or is not readable. */
  | { readonly kind: 'unreadable' };

/**
 * What came of offering a file: it was saved (a browser's download counts as saved once it is offered), the user
 * cancelled the dialog, or the file could not be written where the user chose.
 */
export type SavedFile = 'saved' | 'cancelled' | 'unwritable';

/** What came of letting the user choose a font file. */
export type OpenedFont =
  | { readonly kind: 'read'; readonly name: string; readonly bytes: Uint8Array }
  | Exclude<OpenedFile, { readonly kind: 'read' }>
  /** The file is larger than a font the kernel takes. */
  | { readonly kind: 'tooLarge' };

/** What a command reads and works with. */
export interface CommandContext {
  readonly app: App;
  readonly ui: StoreApi<UiState>;
  /** The state when the command is checked or run. */
  readonly state: AppState;
  readonly uiState: UiState;
  /** The 3D view, or none where no viewer is available. */
  readonly viewer: Viewer | null;
  readonly environment: UiEnvironment;
  readonly t: Translate;
  /** The debugger of the kernel with its state, or none without one. */
  readonly debug: DebugContext | null;
  /** The part tests with their state, or none where the build has none. */
  readonly partTests: PartTestsContext | null;
  /** The bug reports, or none where the build has none. */
  readonly bugReporter: BugReporter | null;
}

/**
 * The commands' context as the stores are now.
 *
 * # Preconditions
 * None.
 */
export function currentCommandContext(
  app: App,
  ui: StoreApi<UiState>,
  environment: UiEnvironment,
  debug: Debugger | null,
  partTests: PartTests | null,
  bugReporter: BugReporter | null,
): CommandContext {
  const uiState = ui.getState();
  return {
    app,
    ui,
    state: app.store.getState(),
    uiState,
    viewer: uiState.viewer,
    environment,
    t: (message: MessageKey, params?: MessageParams) => translate(uiState.locale, message, params),
    debug: debug === null ? null : { debugger: debug, state: debug.store.getState() },
    partTests: partTests === null ? null : { partTests, state: partTests.store.getState() },
    bugReporter,
  };
}

/** The part tests as the commands see them. */
export interface PartTestsContext {
  readonly partTests: PartTests;
  readonly state: PartTestsState;
}

/** The debugger as the commands see it. */
export interface DebugContext {
  readonly debugger: Debugger;
  readonly state: DebuggerState;
}

/** A key with modifiers. Letters are lower case; Ctrl stands for Cmd on a Mac as well. */
export interface Shortcut {
  readonly key: string;
  readonly ctrl: boolean;
  readonly shift: boolean;
}

/** A command. */
export interface Command {
  readonly id: string;
  readonly icon: IconName;
  readonly label: MessageKey;
  /** An expanded name to match and display in command search, including the command label. */
  readonly searchLabel?: MessageKey;
  /** The longer explanation of the tooltip. */
  readonly tip: MessageKey;
  readonly shortcut: Shortcut | null;
  /**
   * Whether the command runs at once also while clicks in the open sketch wait for the kernel: one that says what the
   * clicks and keys after it mean, and one the user needs where the kernel does not answer (the debugger, the log, the
   * bug report). The first are the choice of a tool, which begins in its turn, the search of commands, and the switches of
   * what drawing and snapping go by: every click carries these settings as they are when it is made, so that a switch
   * that waited would miss the clicks after it. Every other command takes its turn (see `run`).
   */
  readonly independent: boolean;
  /**
   * Whether the keys after it belong to what it starts: a tool of the sketcher, which takes Enter and Escape through
   * the view. The focus leaves the button or the menu it is chosen in, which Enter would press again.
   */
  readonly takesKeys: boolean;
  enabled(context: CommandContext): boolean;
  /** Whether the command is on (a chosen tool, a shown option). */
  active(context: CommandContext): boolean;
  /**
   * Runs the command in its turn after what the user did in the open sketch before it (see `inTurn`), so that it finds the
   * sketch and the selection as the user left them: at once in `context`, or, if clicks still wait for the kernel, once
   * they are taken, in the context of that moment, and then only if it is enabled in it.
   */
  run(context: CommandContext): void;
}

/** A separator between groups of commands in a list of command ids (the command toolbar, a menu). */
export const SEPARATOR = '|';

/**
 * The ids of groups of commands as one list with a `SEPARATOR` between the groups, as the command toolbar and the
 * menus list them. A group without commands leaves no separator.
 *
 * # Preconditions
 * None.
 */
export function separated(groups: readonly (readonly string[])[]): readonly string[] {
  return groups
    .filter((group) => group.length > 0)
    .flatMap((group, i) => (i === 0 ? group : [SEPARATOR].concat(group)));
}

/**
 * The sections of a list of command ids with a `SEPARATOR` between them: the inverse of `separated`, up to the groups a
 * list leaves empty.
 *
 * # Preconditions
 * None.
 */
export function sectioned(list: readonly string[]): readonly (readonly string[])[] {
  return list
    .reduce<string[][]>(
      (sections, id) => {
        if (id === SEPARATOR) {
          sections.push([]);
        } else {
          sections.at(-1)?.push(id);
        }
        return sections;
      },
      [[]],
    )
    .filter((section) => section.length > 0);
}

/**
 * A command with defaults for what it leaves out: enabled, never active, without a shortcut, and the keys after it stay
 * where it was chosen.
 */
export function command(
  definition: Pick<Command, 'id' | 'icon' | 'label' | 'searchLabel' | 'tip' | 'run'> &
    Partial<Pick<Command, 'enabled' | 'active' | 'independent' | 'takesKeys'>> & { readonly shortcut?: Shortcut },
): Command {
  const { run } = definition;
  const made = {
    shortcut: definition.shortcut ?? null,
    independent: false,
    takesKeys: false,
    enabled: () => true,
    active: () => false,
    ...definition,
  };
  return made.independent
    ? made
    : {
        ...made,
        run: (context) =>
          inTurnOf(context, (now) => {
            if (now === context || made.enabled(now)) {
              run(now);
            }
          }),
      };
}

/**
 * Has `act` done in its turn after what the user did in the open sketch: at once with `context`, or later with the context
 * as the stores are then; only the open menu stays the one of `context`, as it says what the user pointed at.
 */
export function inTurnOf(context: CommandContext, act: (now: CommandContext) => void): void {
  let waited = false;
  inTurn(context.ui, () => act(waited ? contextNow(context) : context));
  waited = true;
}

/** `context` with the states as they are now, but for its open menu. */
function contextNow(context: CommandContext): CommandContext {
  const { app, ui, environment, debug, partTests, bugReporter } = context;
  const now = currentCommandContext(
    app,
    ui,
    environment,
    debug?.debugger ?? null,
    partTests?.partTests ?? null,
    bugReporter,
  );
  return { ...now, uiState: { ...now.uiState, menu: context.uiState.menu } };
}

/**
 * Offers `content` as the file `fileName` and tells the user if it could not be written; resolves whether it was
 * saved. Every command that saves a file saves it through here.
 *
 * # Preconditions
 * None.
 */
export async function offerFile(
  { app, environment }: Pick<CommandContext, 'app' | 'environment'>,
  content: string | Uint8Array<ArrayBuffer>,
  fileName: string,
): Promise<boolean> {
  const saved = await environment.saveFile(content, fileName);
  switch (saved) {
    case 'saved':
      return true;
    case 'cancelled':
      return false;
    case 'unwritable':
      app.actions.notify('error', { kind: 'fileUnwritable', file: fileName });
      return false;
  }
}

/** Whether the model is shown with no page or sketch open, and the kernel ready. */
export function inModel({ state }: CommandContext): boolean {
  return isReady(state) && state.mode.kind === 'model';
}

/** Whether the applied part has a body. */
export function hasBody(state: AppState): boolean {
  return state.views.Main.bodies.length > 0;
}

/**
 * Whether every number field of the open page shows an entry it takes: while one does not, the page still holds the
 * number from before the entry, and what applies the page waits.
 */
export function entriesTaken(uiState: UiState): boolean {
  return uiState.untakenEntries.size === 0;
}

/** Whether the applied part has a solid body, as the kernel says of its bodies. */
export function hasSolid(state: AppState): boolean {
  return state.views.Main.bodies.some((body) => body.solid);
}

/** A key without modifiers. */
export function key(name: string): Shortcut {
  return { key: name, ctrl: false, shift: false };
}

/** A key with Shift. */
export function shift(name: string): Shortcut {
  return { key: name, ctrl: false, shift: true };
}

/** A key with Ctrl (or Cmd). */
export function ctrl(name: string, withShift = false): Shortcut {
  return { key: name, ctrl: true, shift: withShift };
}

/** A key event as far as shortcuts are concerned. */
export interface KeyPress {
  readonly key: string;
  readonly ctrlKey: boolean;
  readonly metaKey: boolean;
  readonly shiftKey: boolean;
  readonly altKey: boolean;
}

/**
 * Whether a key event is a shortcut.
 *
 * # Preconditions
 * None.
 */
export function matches(shortcut: Shortcut, press: KeyPress): boolean {
  return (
    press.key.toLowerCase() === shortcut.key.toLowerCase() &&
    (press.ctrlKey || press.metaKey) === shortcut.ctrl &&
    press.shiftKey === shortcut.shift &&
    !press.altKey
  );
}

/** The key that deletes. */
export const DELETE_KEY = 'delete';

/** The space bar, as a key event names it: the space character. */
export const SPACE_KEY = ' ';

/** The enter key, as a key event names it. */
export const ENTER_KEY = 'Enter';

/** The escape key, as a key event names it. */
export const ESCAPE_KEY = 'Escape';

/** The keys that have a name instead of a character: how `aria-keyshortcuts` names each, and the key of its text. */
const NAMED_KEYS: ReadonlyMap<string, { readonly aria: string; readonly text: MessageKey }> = new Map([
  [DELETE_KEY, { aria: 'Delete', text: 'key.delete' }],
  [SPACE_KEY, { aria: 'Space', text: 'key.space' }],
  [ENTER_KEY, { aria: 'Enter', text: 'key.enter' }],
  [ESCAPE_KEY, { aria: 'Escape', text: 'key.escape' }],
]);

/**
 * A shortcut as the `aria-keyshortcuts` attribute names it, e.g. `Control+Shift+Z`: the modifiers, then the key; the
 * key with Ctrl is given as Control, as the attribute has no name for a key that stands for Cmd on a Mac as well.
 */
export function ariaKeyShortcuts(shortcut: Shortcut): string {
  const name = NAMED_KEYS.get(shortcut.key)?.aria ?? shortcut.key.toUpperCase();
  return [...(shortcut.ctrl ? ['Control'] : []), ...(shortcut.shift ? ['Shift'] : []), name].join('+');
}

/** The text of a shortcut in the language of `t`, e.g. `Ctrl+Z`: each modifier combined with the rest. */
export function shortcutText(shortcut: Shortcut, t: Translate): string {
  const named = NAMED_KEYS.get(shortcut.key);
  const name = named === undefined ? shortcut.key.toUpperCase() : t(named.text);
  const shifted = shortcut.shift ? t('key.combination', { modifier: t('key.shift'), key: name }) : name;
  return shortcut.ctrl ? t('key.combination', { modifier: t('key.ctrl'), key: shifted }) : shifted;
}
