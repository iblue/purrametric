// The messages of the kernel's errors and of the store's notices. The kernel sends codes with data; the text is chosen
// by the code, and the data fill its parameters: `{o0}`, `{o1}`, … are the objects in order, `{objects}` all of them,
// `{rest}` all of them after the first (e.g. the curves of a guide after the sketch it misses), `{n0}`, `{n1}`, … the
// numbers. An object stands in the message as a piece of its own, by the label the caller gives it, so that the page
// can show it as a reference to the object.
import { PROTOCOL_VERSION, type NameId, type Revived, type ErrorView, type RequestError } from '@purrametric/protocol';
import type { NoticeMessage } from '@purrametric/store';

import {
  isMessageKey,
  type MessageKey,
  listMessage,
  type Locale,
  type Message,
  type MessagePart,
  type MessageValues,
  translateMessage,
} from './i18n';

/** What a message calls an object: its short label, from the session's name table. */
export type NameTextOf = (name: NameId) => string;

/** The parameters an error's data fill. */
function errorValues(locale: Locale, error: Revived<ErrorView>, nameOf: NameTextOf): MessageValues {
  const objects = error.objects.map((name): MessagePart => ({ kind: 'object', name, text: nameOf(name) }));
  const values: Record<string, string | number | Message> = {
    code: error.code,
    objects: listMessage(locale, objects),
    rest: listMessage(locale, objects.slice(1)),
  };
  objects.forEach((object, i) => {
    values[`o${i}`] = [object];
  });
  error.numbers.forEach((value, i) => {
    values[`n${i}`] = value;
  });
  return values;
}

/**
 * The first segments of codes that wrap the error of another feature: where it arose (the instance of a pattern or the
 * image of a mirror, and the seed feature), with the objects and numbers of the wrapper first, then those of the error.
 */
const WRAPPERS: Readonly<
  Record<string, { readonly key: MessageKey; readonly objects: number; readonly numbers: number }>
> = {
  Instance: { key: 'error.Instance', objects: 1, numbers: 2 },
  Image: { key: 'error.Image', objects: 1, numbers: 0 },
};

/**
 * The message of an error of the kernel, by its code; a code without a text shows a general text with the code. A code
 * that wraps the error of a seed feature in a copy (`WRAPPERS`) says where it arose and then words the error itself.
 *
 * # Preconditions
 * None.
 */
export function errorMessage(locale: Locale, error: Revived<ErrorView>, nameOf: NameTextOf): Message {
  const [first, ...rest] = error.code.split('.');
  const wrapper = first === undefined ? undefined : WRAPPERS[first];
  if (wrapper !== undefined && rest.length > 0) {
    const own = {
      ...error,
      objects: error.objects.slice(0, wrapper.objects),
      numbers: error.numbers.slice(0, wrapper.numbers),
    };
    const inner = {
      ...error,
      code: rest.join('.'),
      objects: error.objects.slice(wrapper.objects),
      numbers: error.numbers.slice(wrapper.numbers),
    };
    return translateMessage(locale, wrapper.key, {
      ...errorValues(locale, own, nameOf),
      error: errorMessage(locale, inner, nameOf),
    });
  }
  const key = `error.${error.code}`;
  return translateMessage(locale, isMessageKey(key) ? key : 'error.unknownCode', errorValues(locale, error, nameOf));
}

/**
 * The message of a warning of the kernel about a feature that built, by its code; a code without a text shows a
 * general text with the code.
 *
 * # Preconditions
 * None.
 */
export function warningMessage(locale: Locale, warning: Revived<ErrorView>, nameOf: NameTextOf): Message {
  const key = `warning.${warning.code}`;
  return translateMessage(
    locale,
    isMessageKey(key) ? key : 'warning.unknownCode',
    errorValues(locale, warning, nameOf),
  );
}

/**
 * The message of a request the kernel refused as a whole.
 *
 * # Preconditions
 * None.
 */
export function requestErrorMessage(locale: Locale, error: Revived<RequestError>, nameOf: NameTextOf): Message {
  switch (error.type) {
    case 'badRequest':
      return translateMessage(locale, 'requestError.badRequest');
    case 'unsupported': {
      const key = `unsupported.${error.code}`;
      return isMessageKey(key)
        ? translateMessage(locale, key)
        : translateMessage(locale, 'requestError.unsupported', { code: error.code });
    }
    case 'wrongState': {
      // A state the request needs may have its own text, e.g. `SketchPlaced`, which tells how to get there.
      const own = `wrongState.${error.code}`;
      return isMessageKey(own)
        ? translateMessage(locale, own)
        : translateMessage(locale, 'requestError.wrongState', { code: error.code });
    }
    case 'protocolVersion':
      return translateMessage(locale, 'connection.incompatible', {
        kernel: String(error.kernel),
        ui: String(PROTOCOL_VERSION),
      });
    case 'refused':
    case 'sketch':
      return errorMessage(locale, error.error, nameOf);
    case 'sessionLost':
      return translateMessage(locale, 'requestError.sessionLost');
    case 'internal':
      return translateMessage(locale, 'requestError.internal', { error: errorMessage(locale, error.error, nameOf) });
  }
}

/**
 * The message of a notice of the store.
 *
 * # Preconditions
 * None.
 */
export function noticeMessage(locale: Locale, message: NoticeMessage, nameOf: NameTextOf): Message {
  switch (message.kind) {
    case 'requestFailed':
      return requestErrorMessage(locale, message.error, nameOf);
    case 'featureFailed':
      return errorMessage(locale, message.error, nameOf);
    case 'sessionLost':
      return translateMessage(locale, `notice.${message.cause}`);
    case 'autosaveUnopened':
      return translateMessage(locale, 'notice.autosaveUnopened');
    case 'unreachable':
      return translateMessage(locale, 'notice.unreachable');
    case 'unavailable':
      return translateMessage(locale, 'notice.unavailable');
    case 'opened':
      return translateMessage(locale, 'notice.opened');
    case 'stored':
      return translateMessage(locale, 'notice.stored', { name: message.name });
    case 'libraryFailed':
      return translateMessage(locale, `notice.libraryFailed.${message.operation}`);
    case 'fileUnreadable':
      return translateMessage(locale, 'notice.fileUnreadable');
    case 'fontTooLarge':
      return translateMessage(locale, 'error.Font.TooLarge');
    case 'fontNotKept':
      return translateMessage(locale, 'notice.fontNotKept');
  }
}
