// The keys of the texts of the SubD mode that are made from the ids of its tools, commands and parameters.
import { isMessageKey, type MessageKey } from '../../i18n/i18n';

/**
 * The key of a text the dictionaries must hold, made from an id of the mode.
 *
 * # Errors
 * Throws if the dictionaries have no such text: a bug of the module that made the id (a test lists every key).
 */
export function messageKey(key: string): MessageKey {
  if (!isMessageKey(key)) {
    throw new Error(`the dictionaries have no text ${key}`);
  }
  return key;
}
