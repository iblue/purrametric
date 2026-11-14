// Looks for tests: a material of the library with the settings a test names, every other setting at the default.
import type { Look } from '../api';
import { plainLook } from '../render/looks';

/** A look of `material` with `settings`, the others none. */
export function look(material: string, settings: Partial<Look> = {}): Look {
  return { ...plainLook(material), ...settings };
}
