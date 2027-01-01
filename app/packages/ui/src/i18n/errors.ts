// The messages of the kernel's errors and of the store's notices. The kernel sends codes with data; the text is chosen
// by the code, and the data fill its parameters: `{o0}`, `{o1}`, … are the objects in order, `{objects}` all of them,
// `{rest}` all of them after the first (e.g. the curves of a guide after the sketch it misses), `{n0}`, `{n1}`, … the
// numbers, `{a0}`, `{a1}`, … the same as angles in degrees. An object stands in the message as a piece of its own, by
// the label the caller gives it, so that the page can show it as a reference to the object.
import {
  PROTOCOL_VERSION,
  type NameId,
  type Revived,
  type ErrorView,
  type RequestError,
  type SubdElement,
  type SubdErrorView,
  type TranslationStopView,
} from '@purrametric/protocol';
import type { NoticeMessage } from '@purrametric/store';

import { displayValue } from '../features/expression';
import {
  formatNumber,
  isMessageKey,
  type MessageKey,
  listMessage,
  type Locale,
  type Message,
  type MessagePart,
  type MessageValues,
  messageText,
  pluralKey,
  translate,
  translateMessage,
} from './i18n';

/** A piece of a message that names an object of the model. */
type ObjectPart = Extract<MessagePart, { readonly kind: 'object' }>;

/** What a message calls an object: its short label, from the session's name table. */
export type NameTextOf = (name: NameId) => string;

/**
 * The objects of a list, told apart where several have the same text: those come together, the first with its number
 * behind the text and the others by their numbers alone, e.g. `Blend face of Fillet 1 (1), (2) and (3)`.
 */
function toldApart(objects: readonly ObjectPart[]): readonly ObjectPart[] {
  const alike = new Map<string, ObjectPart[]>();
  for (const object of objects) {
    alike.set(object.text, [...(alike.get(object.text) ?? []), object]);
  }
  return [...alike.values()].flatMap((same) =>
    same.length === 1
      ? same
      : same.map((object, i) => ({ ...object, text: i === 0 ? `${object.text} (1)` : `(${i + 1})` })),
  );
}

/**
 * The most objects a message lists one by one, so that it stays a sentence or two: a longer list gives its last place
 * to the number of the others.
 */
const MOST_LISTED = 6;

/** Objects as a list of the language; of many the first ones and how many more there are. */
function objectList(locale: Locale, objects: Message): Message {
  if (objects.length <= MOST_LISTED) {
    return listMessage(locale, objects);
  }
  const named = objects.slice(0, MOST_LISTED - 1);
  const more = translate(locale, 'error.moreObjects', { count: objects.length - named.length });
  return listMessage(locale, [...named, { kind: 'text', text: more }]);
}

/** The parameters the objects of an error fill: `{o0}`, `{o1}`, … and `{objects}`, and `{rest}` all but the first. */
function objectValues(
  locale: Locale,
  names: readonly NameId[],
  nameOf: NameTextOf,
): Record<string, string | number | Message> {
  const objects = names.map((name): ObjectPart => ({ kind: 'object', name, text: nameOf(name) }));
  const values: Record<string, string | number | Message> = {
    objects: objectList(locale, toldApart(objects)),
    rest: objectList(locale, toldApart(objects.slice(1))),
  };
  objects.forEach((object, i) => {
    values[`o${i}`] = [object];
  });
  return values;
}

/**
 * The parameters an error's data fill: its objects ({@link objectValues}), `{n0}`, `{n1}`, … its numbers, and `{a0}`, `{a1}`, … the same numbers as angles, in degrees where the kernel gives radians.
 */
function errorValues(locale: Locale, error: Revived<ErrorView>, nameOf: NameTextOf): MessageValues {
  const values = objectValues(locale, error.objects, nameOf);
  values['code'] = error.code;
  error.numbers.forEach((value, i) => {
    values[`n${i}`] = value;
    values[`a${i}`] = displayValue('angle', value);
  });
  return values;
}

/**
 * A code that wraps another error: the segment of its own (`own`) is followed by the code of the wrapped error, which
 * begins with `wraps` if the wrapper wraps errors of one family only. The objects and numbers of the wrapper come
 * first, then those of the wrapped error.
 */
interface Wrapper {
  readonly own: string;
  readonly wraps: string | null;
  readonly key: MessageKey;
  readonly objects: number;
  readonly numbers: number;
}

/**
 * The codes that wrap another error: where the error of a seed feature arose (the instance of a pattern or the image of
 * a mirror, and the seed feature), the row of a table of variables whose expression has the wrapped error, in an
 * assembly the component pattern whose direction failed, the component mirror whose plane is lost, the component around
 * a part edited in context from which something cannot be taken, the feature of the part or the derivation of its sketch
 * that lost what it took from the assembly, the mate whose reference failed, the pair of solids whose classification by
 * the Boolean failed in an interference detection, and the gap of a boundary that a fill closed itself before it failed.
 */
const WRAPPERS: readonly Wrapper[] = [
  { own: 'Instance', wraps: null, key: 'error.Instance', objects: 1, numbers: 2 },
  { own: 'Image', wraps: null, key: 'error.Image', objects: 1, numbers: 0 },
  { own: 'Variable', wraps: 'Expression', key: 'error.Variable.Expression', objects: 0, numbers: 1 },
  { own: 'Pattern', wraps: null, key: 'error.Pattern', objects: 1, numbers: 0 },
  { own: 'Mirror.PlaneLost', wraps: null, key: 'error.Mirror.PlaneLost', objects: 1, numbers: 0 },
  { own: 'InContext.Taken', wraps: null, key: 'error.InContext.Taken', objects: 1, numbers: 0 },
  { own: 'InContext.Lost', wraps: null, key: 'error.InContext.Lost', objects: 1, numbers: 0 },
  { own: 'Mate.Reference', wraps: null, key: 'error.Mate.Reference', objects: 1, numbers: 0 },
  {
    own: 'Interference.Undecided',
    wraps: 'Operation.Boolean',
    key: 'error.Interference.Undecided',
    objects: 0,
    numbers: 0,
  },
  {
    own: 'Operation.Meow.OverGap',
    wraps: 'Operation.Meow',
    key: 'error.Operation.Meow.OverGap',
    objects: 2,
    numbers: 1,
  },
];

/** The wrapper of a code and the code it wraps, or none for a code that wraps nothing. */
function wrapperOf(code: string): { readonly wrapper: Wrapper; readonly inner: string } | null {
  for (const wrapper of WRAPPERS) {
    const inner = code.startsWith(`${wrapper.own}.`) ? code.slice(wrapper.own.length + 1) : null;
    if (inner !== null && (wrapper.wraps === null || inner.startsWith(`${wrapper.wraps}.`))) {
      return { wrapper, inner };
    }
  }
  return null;
}

/** The start of the code of a stored match that failed on the cage: the rest is the code of the error of the cage. */
const STORED_MATCH_FAILURE = 'Subd.Match.';

/**
 * The message of an error of the kernel, by its code; a code without a text shows a general text with the code. A code
 * that wraps another error (`WRAPPERS`: of a seed feature in a copy, of an expression in a row of a table of variables)
 * says where it arose and then words the error itself. With the text of an expression as it was `entered`, the message
 * of a name that is no variable names it.
 *
 * # Preconditions
 * None.
 */
export function errorMessage(
  locale: Locale,
  error: Revived<ErrorView>,
  nameOf: NameTextOf,
  entered: string | null = null,
): Message {
  if (error.code.startsWith(STORED_MATCH_FAILURE)) {
    // The tool of a stored match failed on the cage: the number of the match first, then those of the error of the cage.
    const reason = subdErrorMessage(
      locale,
      {
        code: `Cage.${error.code.slice(STORED_MATCH_FAILURE.length)}`,
        elements: [],
        names: [],
        numbers: error.numbers.slice(1),
      },
      nameOf,
    );
    return translateMessage(locale, 'error.Subd.Match', { ...errorValues(locale, error, nameOf), reason });
  }
  const wrapped = wrapperOf(error.code);
  if (wrapped !== null) {
    const { wrapper } = wrapped;
    const own = {
      ...error,
      objects: error.objects.slice(0, wrapper.objects),
      numbers: error.numbers.slice(0, wrapper.numbers),
    };
    const inner = {
      ...error,
      code: wrapped.inner,
      objects: error.objects.slice(wrapper.objects),
      numbers: error.numbers.slice(wrapper.numbers),
    };
    return translateMessage(locale, wrapper.key, {
      ...errorValues(locale, own, nameOf),
      error: errorMessage(locale, inner, nameOf, entered),
    });
  }
  const [at, length] = error.numbers;
  if (entered !== null && error.code === 'Expression.UnknownName' && at !== undefined && length !== undefined) {
    // The kernel counts characters, as the user typed them, not the units of the string.
    const name = Array.from(entered)
      .slice(at, at + length)
      .join('');
    return translateMessage(locale, 'expression.unknownName', { name });
  }
  if (error.code === 'Operation.Blend.Unclosed' && error.objects.length === 0) {
    return translateMessage(locale, 'error.Operation.Blend.Unclosed.noFace');
  }
  const key =
    error.code === 'Sketch.Overconstrained'
      ? pluralKey(locale, 'error.Sketch.Overconstrained', error.objects.length)
      : `error.${error.code}`;
  return translateMessage(locale, isMessageKey(key) ? key : 'error.unknownCode', errorValues(locale, error, nameOf));
}

/** What a message calls an element of the open cage: its kind and number, and its image if it is not the first. */
function subdElementText(locale: Locale, element: Revived<SubdElement>): string {
  return messageText(
    translateMessage(locale, `subd.element.${element.kind}`, { number: subdElementNumber(locale, element) }),
  );
}

/** The number of an element of the open cage, and its image if it is not the first. */
function subdElementNumber(locale: Locale, { number, image }: Revived<SubdElement>): string {
  return image === 0
    ? String(number)
    : messageText(translateMessage(locale, 'subd.element.image', { element: String(number), image }));
}

/**
 * The message of an error of the open cage (an operation that failed, a request that names what the cage does not
 * have, a cage that cannot be converted, an OBJ file that makes no cage), by its code `<family>.<variant>[.<parameter>]`.
 * The elements are `{e0}`, `{e1}`, … and `{elements}`, each with its kind, and `{i0}`, `{i1}`, … only by their numbers,
 * for a text that says the kind itself; the objects of the model `{o0}`, `{o1}`, … and `{objects}`; the numbers `{n0}`, … and `{lines}`, the parameter an operation
 * is about `{parameter}` (its own text for an operation, the name of the field for a request). An OBJ file whose faces
 * make no valid cage wraps the error of the cage: `Obj.Invalid.<variant of the cage>`.
 *
 * # Preconditions
 * None.
 */
export function subdErrorMessage(locale: Locale, error: Revived<SubdErrorView>, nameOf: NameTextOf): Message {
  const [family = '', variant = '', ...rest] = error.code.split('.');
  const elements = error.elements.map((element) => subdElementText(locale, element));
  const values: Record<string, string | number | Message> = {
    ...objectValues(locale, error.names, nameOf),
    code: error.code,
    elements: elements.join(', '),
    lines: error.numbers.join(', '),
  };
  elements.forEach((text, i) => {
    values[`e${i}`] = text;
  });
  error.elements.forEach((element, i) => {
    values[`i${i}`] = subdElementNumber(locale, element);
  });
  error.numbers.forEach((value, i) => {
    values[`n${i}`] = value;
  });
  const parameter = rest.join('.');
  if (family === 'Obj' && variant === 'Invalid') {
    values['reason'] = subdErrorMessage(locale, { ...error, code: `Cage.${parameter}`, elements: [] }, nameOf);
  } else if (family === 'Cage') {
    const own = `subd.parameter.${parameter}`;
    values['parameter'] = isMessageKey(own) ? translateMessage(locale, own) : parameter;
  } else if (family === 'Request' && variant === 'WrongKind') {
    const own = `subd.kind.${parameter}`;
    values['kind'] = isMessageKey(own) ? translateMessage(locale, own) : parameter;
  } else {
    values['parameter'] = parameter;
  }
  const key = `subd.error.${family}.${variant}`;
  return translateMessage(locale, isMessageKey(key) ? key : 'subd.error.unknownCode', values);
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
    case 'unsupported':
      return translateMessage(locale, 'requestError.unsupported', { code: error.code });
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
    case 'expression':
      return errorMessage(locale, error.error, nameOf);
    case 'subd':
      return subdErrorMessage(locale, error.error, nameOf);
    case 'sessionLost':
      return translateMessage(locale, 'requestError.sessionLost');
    case 'stopped':
      return translateMessage(locale, 'requestError.stopped');
    case 'internal':
      // The text of the error says by itself that the kernel failed.
      return errorMessage(locale, error.error, nameOf);
  }
}

/** The start of the code of the cause of a stopped translation: the rest names the cause. */
const TRANSLATION_CAUSE = 'Translation.';

/**
 * The message of the old feature the translation of a file of the earlier application stopped at: where (the feature
 * by its position in its file and by the name the user gave it there, of a part inside an assembly under the label of
 * the part), why (by the code of the cause; a code without a text shows a general text with the code), and how many
 * features behind it are not translated.
 *
 * # Preconditions
 * The numbers of the cause are the position of the feature in its file, from 1, and the number of features behind
 * it, as the kernel sends them.
 */
export function translationStopMessage(locale: Locale, stop: Revived<TranslationStopView>): Message {
  const [position = 0, left = 0] = stop.cause.numbers;
  const named = stop.label !== null;
  const whereKey: MessageKey =
    stop.part === null
      ? named
        ? 'notice.translationStopped.whereNamed'
        : 'notice.translationStopped.where'
      : named
        ? 'notice.translationStopped.wherePartNamed'
        : 'notice.translationStopped.wherePart';
  const where = translateMessage(locale, whereKey, { position, label: stop.label ?? '', part: stop.part ?? '' });
  const own = stop.cause.code.startsWith(TRANSLATION_CAUSE)
    ? `notice.translationStopped.cause.${stop.cause.code.slice(TRANSLATION_CAUSE.length)}`
    : '';
  const cause = translateMessage(locale, isMessageKey(own) ? own : 'notice.translationStopped.cause.unknown', {
    code: stop.cause.code,
  });
  if (left === 0) {
    return translateMessage(locale, 'notice.translationStopped', { where, cause });
  }
  const rest = translateMessage(locale, pluralKey(locale, 'notice.translationStopped.rest', left), { count: left });
  return translateMessage(locale, 'notice.translationStopped.withRest', { where, cause, rest });
}

/**
 * The message of a notice of the store.
 *
 * # Preconditions
 * None.
 */
export function noticeMessage(locale: Locale, message: NoticeMessage, nameOf: NameTextOf): Message {
  switch (message.kind) {
    case 'requestFailed': {
      const { error, unmade } = message;
      const called = (name: NameId) =>
        unmade.includes(name) ? translate(locale, 'sketch.newConstraint') : nameOf(name);
      return requestErrorMessage(locale, error, called);
    }
    case 'featureFailed':
      return errorMessage(locale, message.error, nameOf);
    case 'moveTakenBack':
      return translateMessage(locale, 'notice.moveTakenBack', { cause: errorMessage(locale, message.error, nameOf) });
    case 'sessionLost':
      return translateMessage(locale, `notice.${message.cause}`);
    case 'stopped':
      return translateMessage(locale, 'notice.stopped');
    case 'autosaveUnopened':
      return translateMessage(locale, 'notice.autosaveUnopened');
    case 'unreachable':
      return translateMessage(locale, 'notice.unreachable');
    case 'unavailable':
      return translateMessage(locale, 'notice.unavailable');
    case 'opened':
      return translateMessage(locale, 'notice.opened');
    case 'translationStopped':
      return translationStopMessage(locale, message.stop);
    case 'stored':
      return translateMessage(locale, 'notice.stored', { name: message.name });
    case 'stlWritten':
      return translateMessage(locale, 'notice.stlWritten', {
        file: message.file,
        triangles: message.triangles,
        deviation: `${formatNumber(locale, message.deviation)} ${translate(locale, 'unit.mm')}`,
      });
    case 'libraryFailed':
      return translateMessage(locale, `notice.libraryFailed.${message.operation}`);
    case 'notOpened':
      return translateMessage(locale, 'notice.notOpened');
    case 'fileUnreadable':
      return translateMessage(locale, 'notice.fileUnreadable');
    case 'fileUnwritable':
      return translateMessage(locale, 'notice.fileUnwritable', { file: message.file });
    case 'notLocated':
      return translateMessage(locale, `notice.notLocated.${message.cause}`);
    case 'fontTooLarge':
      return translateMessage(locale, 'error.Font.TooLarge');
    case 'fontNotKept':
      return translateMessage(locale, 'notice.fontNotKept');
  }
}
