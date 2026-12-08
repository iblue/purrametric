// The panels of the tabs of the command toolbar. A panel is a group of commands that stands under a name: the bar shows
// the few commands it promotes as buttons, and the menu under its name lists every command of the group.
import type { MessageKey } from '../i18n/i18n';

/** The most commands a panel promotes to buttons on the bar. */
export const MAX_PROMOTED = 3;

/**
 * How a panel shows its promoted commands: as buttons, or as one segmented control, which fits the commands that are
 * the states of one setting (the display of a cage: box, both, smooth).
 */
export type PanelLook = 'buttons' | 'segmented';

/**
 * A panel of a tab of the command toolbar.
 *
 * # Invariants
 * Established by `panel`: the sections are not empty and hold no command twice; between one and `MAX_PROMOTED` commands
 * are promoted, each of them a command of the sections, none twice.
 */
export interface CommandPanel {
  /** Tells the panel from the others of its tab; the tab keeps the last used command of the panel under it. */
  readonly id: string;
  /** The name the panel stands under, which the user also opens its menu by. */
  readonly label: MessageKey;
  /** Every command of the panel, by id, in sections: the menu shows a column for each. */
  readonly sections: readonly (readonly string[])[];
  /** The commands of the bar, in order. */
  readonly promoted: readonly string[];
  readonly look: PanelLook;
}

/** What a panel is made from (see `panel`); a look left out is `buttons`. */
export interface PanelDefinition {
  readonly id: string;
  readonly label: MessageKey;
  readonly sections: readonly (readonly string[])[];
  readonly promoted: readonly string[];
  readonly look?: PanelLook;
}

/**
 * The panel a definition describes.
 *
 * # Preconditions
 * The definition meets the invariants of `CommandPanel`; a definition that does not is a bug of the registry, which
 * this throws on when the registry is built.
 */
export function panel(definition: PanelDefinition): CommandPanel {
  const commands = definition.sections.flat();
  const named = `panel ${definition.id}`;
  if (definition.sections.some((section) => section.length === 0)) {
    throw new Error(`${named} has an empty section`);
  }
  if (new Set(commands).size !== commands.length) {
    throw new Error(`${named} lists a command twice`);
  }
  if (definition.promoted.length < 1 || definition.promoted.length > MAX_PROMOTED) {
    throw new Error(`${named} promotes ${definition.promoted.length} commands, not 1 to ${MAX_PROMOTED}`);
  }
  if (new Set(definition.promoted).size !== definition.promoted.length) {
    throw new Error(`${named} promotes a command twice`);
  }
  const missing = definition.promoted.find((id) => !commands.includes(id));
  if (missing !== undefined) {
    throw new Error(`${named} promotes ${missing}, which is none of its commands`);
  }
  return { ...definition, look: definition.look ?? 'buttons' };
}

/**
 * The commands a panel shows as buttons now, given the command last run from its menu (or none): that command first,
 * then the promoted ones in their order without it, as many as the panel promotes. A panel with a segmented control
 * keeps its commands as they are: they are all the states of one setting. A last command that is none of the panel's
 * (e.g. one that was removed since it was kept) counts as none.
 *
 * # Preconditions
 * None.
 */
export function shownCommands(entry: CommandPanel, last: string | undefined): readonly string[] {
  if (entry.look === 'segmented' || last === undefined || !entry.sections.some((section) => section.includes(last))) {
    return entry.promoted;
  }
  return [last, ...entry.promoted.filter((id) => id !== last)].slice(0, entry.promoted.length);
}
