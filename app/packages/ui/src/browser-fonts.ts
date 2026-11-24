// The fonts of the application in a browser: those served with it, and those the user loaded, kept in IndexedDB.
import { encodeBase64 } from '@purrametric/protocol';
import type { Font, FontLibrary } from '@purrametric/store';

import { browserDatabase } from './browser-database';

/** The fonts served with the application, beside it under `/fonts/`, in the order of the list. */
export const BUNDLED_FONTS: readonly Omit<Font, 'data'>[] = [
  { name: 'OpenSans-Regular.ttf', label: 'Open Sans' },
  { name: 'OpenSans-Bold.ttf', label: 'Open Sans Bold' },
  { name: 'RobotoSlab-Regular.ttf', label: 'Roboto Slab' },
  { name: 'NotoSerif-Regular.ttf', label: 'Noto Serif' },
  { name: 'DroidSansMono.ttf', label: 'Droid Sans Mono' },
];

/** Where the fonts served with the application lie. */
const FONTS_PATH = '/fonts/';

/** The name of the database of the user's fonts. */
const FONT_DATABASE = 'purrametric.fonts';

/** The version of the database's layout. */
const FONT_DATABASE_VERSION = 1;

/** The object store of the fonts, keyed by their names. */
const FONTS = 'fonts';

/** Whether a stored value is a font; anything else (e.g. written by a later layout) is none. */
function isFont(value: unknown): value is Font {
  return (
    typeof value === 'object' &&
    value !== null &&
    ['name', 'label', 'data'].every((key) => key in value && typeof Reflect.get(value, key) === 'string')
  );
}

/**
 * The font the user loaded from a file: named as the file, so that a part names it as a directory of fonts does.
 *
 * # Cost
 * O(bytes).
 */
export function fontOfFile(fileName: string, bytes: Uint8Array): Font {
  return { name: fileName, label: fileName.replace(/\.ttf$/i, ''), data: encodeBase64(bytes) };
}

/**
 * The fonts served with the application, fetched by `fetch`, and those kept in the IndexedDB `open` gives, e.g.
 * `() => window.indexedDB`.
 *
 * # Preconditions
 * None.
 *
 * # Cost
 * `list` fetches every font served with the application (about a megabyte, which the browser caches) and reads every
 * font the user loaded; `keep` writes one.
 */
export function browserFonts(fetch: (path: string) => Promise<Response>, open: () => IDBFactory): FontLibrary {
  const transact = browserDatabase(open, FONT_DATABASE, FONT_DATABASE_VERSION, (db) => {
    db.createObjectStore(FONTS, { keyPath: 'name' });
  });

  const bundled = async ({ name, label }: Omit<Font, 'data'>): Promise<Font[]> => {
    try {
      const response = await fetch(`${FONTS_PATH}${name}`);
      return response.ok ? [{ name, label, data: encodeBase64(new Uint8Array(await response.arrayBuffer())) }] : [];
    } catch {
      return [];
    }
  };

  return {
    async list() {
      const [served, stored] = await Promise.all([
        Promise.all(BUNDLED_FONTS.map(bundled)),
        transact<readonly Font[]>([FONTS], 'readonly', (store, give) => {
          const all = store(FONTS).getAll();
          all.addEventListener('success', () => {
            const values: readonly unknown[] = all.result;
            give(values.filter(isFont));
          });
        }),
      ]);
      const loaded = (stored ?? []).toSorted((a, b) => a.label.localeCompare(b.label));
      return [...served.flat(), ...loaded];
    },

    async keep({ name, label, data }) {
      const kept = await transact<true>([FONTS], 'readwrite', (store, give) => {
        store(FONTS).put({ name, label, data });
        give(true);
      });
      return kept ?? false;
    },
  };
}
