// Translation: the dictionaries, lookup with parameters, and the formatting of numbers. Every text the user sees comes
// from here. A parameter is written `{name}` in a text and replaced by its value. A text that names objects of the
// model is a message: its pieces in reading order, the objects apart from the words, so that the page can show an
// object as a reference to it.
import type { NameId } from '@purrametric/protocol';

import { de } from './de';
import { en } from './en';

/** The languages of the UI. */
export type Locale = 'en' | 'de';

/** The languages, in the order the language menu lists them. */
export const LOCALES: readonly Locale[] = ['en', 'de'];

/** The language when the user has not chosen one and the browser prefers none of ours. */
export const DEFAULT_LOCALE: Locale = 'en';

/** The key of a text. The English dictionary defines the keys; the others must have exactly the same. */
export type MessageKey = keyof typeof en;

/** A dictionary: a text for every key. */
export type Dictionary = Readonly<Record<MessageKey, string>>;

/** The dictionaries by language. */
export const DICTIONARIES: Readonly<Record<Locale, Dictionary>> = { de, en };

/** Values for the parameters of a text. */
export type MessageParams = Readonly<Record<string, string | number>>;

/** A piece of a message: words, or an object of the model by the label the message calls it. */
export type MessagePart =
  | { readonly kind: 'text'; readonly text: string }
  | { readonly kind: 'object'; readonly name: NameId; readonly text: string };

/**
 * A text in pieces, in reading order. No two pieces of words follow each other and none is empty: the words between two
 * objects are one piece. `translateMessage` and `listMessage` build it that way.
 */
export type Message = readonly MessagePart[];

/** Values for the parameters of a message: those of a text, and messages (the objects it names, a text within it). */
export type MessageValues = Readonly<Record<string, string | number | Message>>;

/** Translates a key with parameters; numbers among the parameters are formatted for the language. */
export type Translate = (key: MessageKey, params?: MessageParams) => string;

/**
 * Most digits after the decimal point when a number is shown: a hundredth of a millimetre (or degree) is finer than
 * the user types, coarser than the kernel's resolution, so that solved values like 9.999999 show as 10.
 */
export const DISPLAY_FRACTION_DIGITS = 2;

/**
 * Least significant digits when a number is shown: a value too small for `DISPLAY_FRACTION_DIGITS`, like a depth of
 * 0.0056 mm, still shows its size.
 */
const DISPLAY_SIGNIFICANT_DIGITS = 2;

/**
 * Below this a number is shown as 0: a tenth of the length at which the kernel takes two points for one, so that a
 * length it tells apart from zero shows, and the rounding noise of a computed value does not.
 */
const DISPLAY_ZERO = 1e-6;

/**
 * Most digits after the decimal point of a number in a field: a tenth of a micrometre is finer than any length is
 * entered, so that the field holds what was typed (3.175 mm, not 3.18), and coarser than the kernel's resolution, so
 * that a solved value like 9.999999 still reads 10.
 */
const ENTRY_FRACTION_DIGITS = 4;

/** The pattern of a parameter in a text. */
const PARAMETER = /\{(\w+)\}/g;

/**
 * Whether a string is a key of the dictionaries, e.g. a key built from an error code of the kernel.
 *
 * # Cost
 * O(1).
 */
export function isMessageKey(key: string): key is MessageKey {
  return Object.hasOwn(en, key);
}

/** The formatters of a language whose options do not depend on what they format. */
interface Formats {
  /** Numbers as `formatNumber` shows them. */
  readonly number: Intl.NumberFormat;
  /** Numbers as `formatEntry` writes them. */
  readonly entry: Intl.NumberFormat;
  /** Numbers as `formatRoundedEntry` writes them. */
  readonly roundedEntry: Intl.NumberFormat;
  /** The plural form of a count. */
  readonly plural: Intl.PluralRules;
  /** Numbers of turns, with their sign unless zero. */
  readonly turn: Intl.NumberFormat;
  /** Lists joined by the language's words for "and". */
  readonly list: Intl.ListFormat;
}

/**
 * The options of a format with at most `fraction` digits after the point, or `DISPLAY_SIGNIFICANT_DIGITS` significant
 * ones where that is fewer; a negative value that rounds to 0 has no sign.
 */
function digitsUpTo(fraction: number): Intl.NumberFormatOptions {
  return {
    maximumFractionDigits: fraction,
    maximumSignificantDigits: DISPLAY_SIGNIFICANT_DIGITS,
    // Of the two limits the one that keeps more digits holds.
    roundingPriority: 'morePrecision',
    signDisplay: 'negative',
  };
}

/** `value`, or 0 where it is closer to 0 than `DISPLAY_ZERO`. */
function withoutNoise(value: number): number {
  return Math.abs(value) < DISPLAY_ZERO ? 0 : value;
}

/** The formatters of each language asked for so far. */
const FORMATS = new Map<Locale, Formats>();

/**
 * The formatters of a language, made on the first call for it and kept: making one reads the locale's data, which
 * costs far more than formatting a value, and the texts of a page format numbers on every render.
 *
 * # Cost
 * O(1) after the first call for the language.
 */
function formatsOf(locale: Locale): Formats {
  const kept = FORMATS.get(locale);
  if (kept !== undefined) {
    return kept;
  }
  const made: Formats = {
    number: new Intl.NumberFormat(locale, digitsUpTo(DISPLAY_FRACTION_DIGITS)),
    // A field reads digits and one decimal point or comma, no separators between thousands.
    entry: new Intl.NumberFormat(locale, { ...digitsUpTo(ENTRY_FRACTION_DIGITS), useGrouping: false }),
    roundedEntry: new Intl.NumberFormat(locale, { ...digitsUpTo(DISPLAY_FRACTION_DIGITS), useGrouping: false }),
    plural: new Intl.PluralRules(locale),
    turn: new Intl.NumberFormat(locale, { signDisplay: 'exceptZero' }),
    list: new Intl.ListFormat(locale, { type: 'conjunction' }),
  };
  FORMATS.set(locale, made);
  return made;
}

/**
 * Formats a number for a language with at most `DISPLAY_FRACTION_DIGITS` digits after the point, or, where that is
 * fewer, with `DISPLAY_SIGNIFICANT_DIGITS` significant ones; a value closer to 0 than `DISPLAY_ZERO` as 0.
 *
 * # Preconditions
 * None.
 */
export function formatNumber(locale: Locale, value: number): string {
  return formatsOf(locale).number.format(withoutNoise(value));
}

/**
 * Formats a number as the text of a field it is typed in: a plain number the field reads, with at most
 * `ENTRY_FRACTION_DIGITS` digits after the point, or `DISPLAY_SIGNIFICANT_DIGITS` significant ones where that is
 * fewer; a value closer to 0 than `DISPLAY_ZERO` as 0.
 *
 * # Preconditions
 * None.
 */
export function formatEntry(locale: Locale, value: number): string {
  return formatsOf(locale).entry.format(withoutNoise(value));
}

/**
 * Formats a number no one typed as the text of a field that proposes it, e.g. the length of a line drawn by hand:
 * with the digits `formatNumber` shows, as a plain number the field reads.
 *
 * # Preconditions
 * None.
 */
export function formatRoundedEntry(locale: Locale, value: number): string {
  return formatsOf(locale).roundedEntry.format(withoutNoise(value));
}

/** The stem of the keys of a text that has a form for one and a form for every other count (`.one`, `.other`). */
export type PluralKey = {
  [K in MessageKey]: K extends `${infer Stem}.one` ? (`${Stem}.other` extends MessageKey ? Stem : never) : never;
}[MessageKey];

/**
 * The key of the form of a text for a count in a language: the form for one where the language says one, the form for
 * every other count otherwise. The languages of the UI tell no other forms apart.
 *
 * # Preconditions
 * None.
 */
export function pluralKey(locale: Locale, stem: PluralKey, count: number): MessageKey {
  return formatsOf(locale).plural.select(count) === 'one' ? `${stem}.one` : `${stem}.other`;
}

/**
 * Formats a number of turns of the flat of a Surface Sketch for a language, with its sign as the label of a turn shows
 * it (e.g. +1, −1).
 *
 * # Preconditions
 * `turn` is a whole number.
 */
export function formatTurn(locale: Locale, turn: number): string {
  return formatsOf(locale).turn.format(turn);
}

/**
 * Formats a moment for a language: its date, and its time to the minute, in the time zone of the browser.
 *
 * # Preconditions
 * `time` is in milliseconds since 1970 (UTC).
 */
export function formatTime(locale: Locale, time: number): string {
  return new Intl.DateTimeFormat(locale, { dateStyle: 'medium', timeStyle: 'short' }).format(time);
}

/**
 * The significant digits a measured value is shown with: six, what a mass or a moment of inertia is read to, where
 * the kernel computes about nine. Numbers of very different sizes (a mass in grams beside moments in g·mm²) keep
 * their leading digits that way, which a fixed number of digits after the point does not give.
 */
export const MEASURE_SIGNIFICANT_DIGITS = 6;

/**
 * The most digits after the point of a measured value: nine, the accuracy of a measurement relative to a body a
 * millimetre across, below which the digits are those of the quadrature.
 */
export const MEASURE_MAX_FRACTION_DIGITS = 9;

/**
 * Formats measured values that belong together (the coordinates of a point, the entries of a tensor, or one value
 * alone) with one number of digits after the point: as many as show the largest of them with
 * `MEASURE_SIGNIFICANT_DIGITS` significant digits, at most `MEASURE_MAX_FRACTION_DIGITS`. So the values of a group
 * line up, and one that is zero up to the rounding of the others shows as 0 instead of its noise, without a sign.
 *
 * # Preconditions
 * The values are finite.
 */
export function formatMeasures(locale: Locale, values: readonly number[]): string[] {
  const largest = values.reduce((scale, value) => Math.max(scale, Math.abs(value)), 0);
  const leading = largest > 0 ? Math.floor(Math.log10(largest)) : 0;
  const digits = Math.min(Math.max(MEASURE_SIGNIFICANT_DIGITS - 1 - leading, 0), MEASURE_MAX_FRACTION_DIGITS);
  const format = new Intl.NumberFormat(locale, { maximumFractionDigits: digits, signDisplay: 'negative' });
  return values.map((value) => format.format(value));
}

/**
 * A list of texts as the language writes it, e.g. `A, B and C`.
 *
 * # Preconditions
 * None.
 */
export function listText(locale: Locale, items: readonly string[]): string {
  return messageText(listMessage(locale, items.map(words)));
}

/**
 * A list as the language writes it, e.g. `A, B and C`, as a message: the items as they are, with the words of the
 * language between them.
 *
 * # Preconditions
 * None.
 */
export function listMessage(locale: Locale, items: Message): Message {
  const message: MessagePart[] = [];
  let next = 0;
  for (const part of formatsOf(locale).list.formatToParts(items.map((item) => item.text))) {
    // The elements come in the order of the items; the language only puts words between them.
    append(message, part.type === 'element' ? (items[next++] ?? words(part.value)) : words(part.value));
  }
  return message;
}

/** Words as a piece of a message. */
function words(text: string): MessagePart {
  return { kind: 'text', text };
}

/** Adds a piece to a message under construction, keeping the words between two objects one piece. */
function append(message: MessagePart[], part: MessagePart): void {
  const last = message.at(-1);
  if (part.kind === 'text' && last?.kind === 'text') {
    message[message.length - 1] = words(last.text + part.text);
  } else if (part.kind === 'object' || part.text !== '') {
    message.push(part);
  }
}

/**
 * The text of a key in a language as a message, with its parameters replaced: a text or a number becomes words (a
 * number formatted for the language), a message keeps its pieces. A parameter without a value stays as written, so
 * that a missing value shows instead of vanishing.
 *
 * # Preconditions
 * None.
 *
 * # Cost
 * O(length of the text + pieces of the values).
 */
export function translateMessage(locale: Locale, key: MessageKey, values: MessageValues = {}): Message {
  const message: MessagePart[] = [];
  // Split at the parameters, the pieces alternate: words, the name of a parameter, words, …
  DICTIONARIES[locale][key].split(PARAMETER).forEach((piece, index) => {
    const value = index % 2 === 0 ? piece : (values[piece] ?? `{${piece}}`);
    if (typeof value === 'string') {
      append(message, words(value));
    } else if (typeof value === 'number') {
      append(message, words(formatNumber(locale, value)));
    } else {
      value.forEach((part) => append(message, part));
    }
  });
  return message;
}

/**
 * A message as one text, for where a text cannot hold references (a tooltip, a label for screen readers): its pieces
 * joined, every object as its label.
 *
 * # Preconditions
 * None.
 */
export function messageText(message: Message): string {
  return message.map((part) => part.text).join('');
}

/**
 * The text of a key in a language, with its parameters replaced. A parameter without a value stays as written, so
 * that a missing value shows instead of vanishing.
 *
 * # Preconditions
 * None.
 */
export function translate(locale: Locale, key: MessageKey, params: MessageParams = {}): string {
  return messageText(translateMessage(locale, key, params));
}

/** The parameters a text uses, sorted; for checking that all languages use the same. */
export function parametersOf(text: string): readonly string[] {
  return [...text.matchAll(PARAMETER)].map((match) => match[1] ?? '').toSorted();
}

/**
 * The language the browser prefers among ours, or the default.
 *
 * # Preconditions
 * None.
 */
export function preferredLocale(languages: readonly string[]): Locale {
  for (const language of languages) {
    const base = language.slice(0, 2).toLowerCase();
    const match = LOCALES.find((locale) => locale === base);
    if (match) {
      return match;
    }
  }
  return DEFAULT_LOCALE;
}
