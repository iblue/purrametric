// The texts of the kernel's errors and of the store's notices. The kernel sends codes with data; the text is chosen
// by the code, and the data fill its parameters: `{o0}`, `{o1}`, … are the names of the objects in order,
// `{objects}` all of them, `{rest}` all of them after the first (e.g. the curves of a guide after the sketch it misses),
// `{n0}`, `{n1}`, … the numbers.
import { PROTOCOL_VERSION, type NameId, type Revived, type ErrorView, type RequestError } from '@purrametric/protocol';
import type { NoticeMessage } from '@purrametric/store';

import { isMessageKey, listText, type Locale, type MessageParams, translate } from './i18n';

/** The text of a name, from the session's name table. */
export type NameTextOf = (name: NameId) => string;

/** The parameters an error's data fill. */
function errorParams(locale: Locale, error: Revived<ErrorView>, nameOf: NameTextOf): MessageParams {
  const params: Record<string, string | number> = {
    code: error.code,
    objects: listText(locale, error.objects.map(nameOf)),
    rest: listText(locale, error.objects.slice(1).map(nameOf)),
  };
  error.objects.forEach((name, i) => {
    params[`o${i}`] = nameOf(name);
  });
  error.numbers.forEach((value, i) => {
    params[`n${i}`] = value;
  });
  return params;
}

/**
 * The text of an error of the kernel, by its code; a code without a text shows a general text with the code.
 *
 * # Preconditions
 * None.
 */
export function errorText(locale: Locale, error: Revived<ErrorView>, nameOf: NameTextOf): string {
  const key = `error.${error.code}`;
  const params = errorParams(locale, error, nameOf);
  return isMessageKey(key) ? translate(locale, key, params) : translate(locale, 'error.unknownCode', params);
}

/**
 * The text of a warning of the kernel about a feature that built, by its code; a code without a text shows a general
 * text with the code.
 *
 * # Preconditions
 * None.
 */
export function warningText(locale: Locale, warning: Revived<ErrorView>, nameOf: NameTextOf): string {
  const key = `warning.${warning.code}`;
  const params = errorParams(locale, warning, nameOf);
  return isMessageKey(key) ? translate(locale, key, params) : translate(locale, 'warning.unknownCode', params);
}

/**
 * The text of a request the kernel refused as a whole.
 *
 * # Preconditions
 * None.
 */
export function requestErrorText(locale: Locale, error: Revived<RequestError>, nameOf: NameTextOf): string {
  switch (error.type) {
    case 'badRequest':
      return translate(locale, 'requestError.badRequest');
    case 'unsupported': {
      const key = `unsupported.${error.code}`;
      return isMessageKey(key)
        ? translate(locale, key)
        : translate(locale, 'requestError.unsupported', { code: error.code });
    }
    case 'wrongState': {
      // A state the request needs may have its own text, e.g. `SketchPlaced`, which tells how to get there.
      const own = `wrongState.${error.code}`;
      return isMessageKey(own)
        ? translate(locale, own)
        : translate(locale, 'requestError.wrongState', { code: error.code });
    }
    case 'protocolVersion':
      return translate(locale, 'connection.incompatible', {
        kernel: String(error.kernel),
        ui: String(PROTOCOL_VERSION),
      });
    case 'refused':
    case 'sketch':
      return errorText(locale, error.error, nameOf);
    case 'sessionLost':
      return translate(locale, 'requestError.sessionLost');
    case 'internal':
      return translate(locale, 'requestError.internal', { error: errorText(locale, error.error, nameOf) });
  }
}

/**
 * The text of a notice of the store.
 *
 * # Preconditions
 * None.
 */
export function noticeText(locale: Locale, message: NoticeMessage, nameOf: NameTextOf): string {
  switch (message.kind) {
    case 'requestFailed':
      return requestErrorText(locale, message.error, nameOf);
    case 'featureFailed':
      return errorText(locale, message.error, nameOf);
    case 'sessionLost':
      return translate(locale, `notice.${message.cause}`);
    case 'autosaveUnopened':
      return translate(locale, 'notice.autosaveUnopened');
    case 'unreachable':
      return translate(locale, 'notice.unreachable');
    case 'unavailable':
      return translate(locale, 'notice.unavailable');
    case 'opened':
      return translate(locale, 'notice.opened');
    case 'stored':
      return translate(locale, 'notice.stored', { name: message.name });
    case 'libraryFailed':
      return translate(locale, `notice.libraryFailed.${message.operation}`);
    case 'fileUnreadable':
      return translate(locale, 'notice.fileUnreadable');
  }
}
