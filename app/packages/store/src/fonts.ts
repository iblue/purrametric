// The fonts of the texts of the parts: those that come with the application and those the user loaded. The kernel reads
// them and sets the texts; the application only keeps the files and gives them to every session.
import type { FontFile } from '@purrametric/kernel-client';

/** A font the application has. */
export interface Font extends FontFile {
  /** What the font is called in a list, e.g. `Open Sans Bold`: a name of its own, the same in every language. */
  readonly label: string;
}

/** Where the fonts are kept beyond a session. */
export interface FontLibrary {
  /**
   * Every font the application has: those that come with it, then those the user loaded, by their labels.
   *
   * # Errors
   * A font that cannot be read is left out.
   */
  list(): Promise<readonly Font[]>;
  /**
   * Keeps a font the user loaded.
   *
   * # Errors
   * False if it could not be kept (e.g. the storage is full); the application has it until it is closed.
   */
  keep(font: Font): Promise<boolean>;
}

/** A library of `fonts` in memory, e.g. for tests. */
export function memoryFonts(fonts: readonly Font[] = []): FontLibrary {
  const kept = [...fonts];
  return {
    list: () => Promise.resolve([...kept]),
    keep(font) {
      kept.push(font);
      return Promise.resolve(true);
    },
  };
}
