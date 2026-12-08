// Moving through a menu of commands with the keys. A menu is a list of sections (a column each, or a block between two
// separators); only the enabled items take the focus.

/** The item in focus: its section, and its place in it. */
export interface MenuPosition {
  readonly section: number;
  readonly item: number;
}

/** Whether each item is enabled, by section. */
export type MenuShape = readonly (readonly boolean[])[];

/** The keys that move in a menu. */
export type MenuKey = 'ArrowDown' | 'ArrowUp' | 'ArrowLeft' | 'ArrowRight' | 'Home' | 'End';

/** The keys that move in a menu, to tell them from the others. */
export const MENU_KEYS: readonly string[] = ['ArrowDown', 'ArrowUp', 'ArrowLeft', 'ArrowRight', 'Home', 'End'];

/**
 * Whether a key moves in a menu.
 *
 * # Preconditions
 * None.
 */
export function isMenuKey(key: string): key is MenuKey {
  return MENU_KEYS.includes(key);
}

/** The enabled items in reading order: the sections one after the other, each from the top. */
function enabledItems(shape: MenuShape): readonly MenuPosition[] {
  return shape.flatMap((section, s) => section.flatMap((enabled, i) => (enabled ? [{ section: s, item: i }] : [])));
}

/**
 * Where a key moves the focus from an item (or from none, as when the menu has just opened), or none if the menu has
 * no enabled item.
 *
 * - Down and Up go to the next and the previous enabled item in reading order, and wrap around the ends; with no item
 *   in focus they go to the first and the last.
 * - Home and End go to the first and the last enabled item.
 * - Right and Left go to the enabled item of the next or previous section that is nearest to the row of the item in
 *   focus (the upper one of two equally near); with no section beyond that has an enabled item, or no item in focus,
 *   the focus stays where it is.
 *
 * # Preconditions
 * `from` is none or a position of `shape`.
 */
export function moveInMenu(shape: MenuShape, from: MenuPosition | null, key: MenuKey): MenuPosition | null {
  const items = enabledItems(shape);
  const first = items[0];
  const last = items.at(-1);
  if (first === undefined || last === undefined) {
    return null;
  }
  const at = from === null ? -1 : items.findIndex((item) => item.section === from.section && item.item === from.item);
  switch (key) {
    case 'Home':
      return first;
    case 'End':
      return last;
    case 'ArrowDown':
      return items[at + 1] ?? first;
    case 'ArrowUp':
      return at <= 0 ? last : (items[at - 1] ?? last);
    case 'ArrowLeft':
    case 'ArrowRight': {
      if (from === null) {
        return from;
      }
      const step = key === 'ArrowRight' ? 1 : -1;
      const beyond = items.filter((item) => (item.section - from.section) * step > 0);
      const nearestSection = beyond
        .map((item) => item.section)
        .reduce<number | null>(
          (best, section) =>
            best === null || Math.abs(section - from.section) < Math.abs(best - from.section) ? section : best,
          null,
        );
      if (nearestSection === null) {
        return from;
      }
      return beyond
        .filter((item) => item.section === nearestSection)
        .reduce((best, item) => (Math.abs(item.item - from.item) < Math.abs(best.item - from.item) ? item : best));
    }
  }
}
