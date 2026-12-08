// The command last run from the menu of each panel, per tab: the panels of the command toolbar show it as their first
// button (see `shownCommands`). It is kept across reloads like the other settings of the UI, and read back with a check
// of its shape, so that a stored value of an older version or a hand-edited one falls back to none.

/** The command last run from the menu of each panel, by the id of the tab and the id of the panel. */
export type RecentCommands = Readonly<Record<string, Readonly<Record<string, string>>>>;

/** The key under which the recent commands are stored. */
export const RECENT_COMMANDS_KEY = 'purrametric.recentCommands';

/** No panel has a recent command. */
export const NO_RECENT_COMMANDS: RecentCommands = {};

/**
 * The command last run from the menu of a panel, or none.
 *
 * # Preconditions
 * None.
 */
export function recentCommand(recent: RecentCommands, tab: string, panelId: string): string | undefined {
  return recent[tab]?.[panelId];
}

/**
 * The recent commands with `command` as that of the panel `panelId` of the tab `tab`.
 *
 * # Preconditions
 * None.
 */
export function withRecentCommand(
  recent: RecentCommands,
  tab: string,
  panelId: string,
  command: string,
): RecentCommands {
  return { ...recent, [tab]: { ...recent[tab], [panelId]: command } };
}

/** Whether a value is an object with the values of a kind. */
function isRecordOf<V>(value: unknown, isValue: (entry: unknown) => entry is V): value is Readonly<Record<string, V>> {
  return typeof value === 'object' && value !== null && !Array.isArray(value) && Object.values(value).every(isValue);
}

/** Whether a value is a text. */
function isText(value: unknown): value is string {
  return typeof value === 'string';
}

/**
 * The recent commands a stored text holds, or none if the text is none or does not have the shape of the recent
 * commands.
 *
 * # Preconditions
 * None.
 */
export function parseRecentCommands(stored: string | null): RecentCommands {
  if (stored === null) {
    return NO_RECENT_COMMANDS;
  }
  let parsed: unknown;
  try {
    parsed = JSON.parse(stored);
  } catch {
    return NO_RECENT_COMMANDS;
  }
  const isPanels = (value: unknown): value is Readonly<Record<string, string>> => isRecordOf(value, isText);
  return isRecordOf(parsed, isPanels) ? parsed : NO_RECENT_COMMANDS;
}
