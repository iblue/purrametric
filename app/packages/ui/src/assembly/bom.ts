// The bill of materials as the frame shows and exports it: the rows the kernel sends (a definition with its level, its
// quantity and its volume), numbered by their levels, and written as CSV. The kernel counts; the UI only numbers the
// rows and writes them.
import type { AssemblyView, BomRowView, Revived } from '@purrametric/protocol';
import { definitionOf } from '@purrametric/store';

import { formatNumber, type Locale, type Translate } from '../i18n/i18n';
import { definitionText } from './labels';

/** The separator of the fields of the CSV: a semicolon, which no locale writes in a number. */
export const CSV_SEPARATOR = ';';

/** The end of a line of the CSV, as spreadsheets expect it. */
export const CSV_LINE_END = '\r\n';

/** The quote around a field of the CSV that holds the separator, a quote or a line break. */
const CSV_QUOTE = '"';

/**
 * The item numbers of rows by their levels: `1`, `2` … at the top, `1.1`, `1.2` … under the row above them at the level
 * above, as an indented bill of materials numbers its rows; at one level all rows are numbered `1`, `2` ….
 *
 * # Preconditions
 * The first row has level 0 and each row is at most one level below the row before it, as the kernel sends them.
 *
 * # Cost
 * O(rows · depth).
 */
export function itemNumbers(rows: readonly Pick<BomRowView, 'level'>[]): readonly string[] {
  const counters: number[] = [];
  return rows.map(({ level }) => {
    if (level > counters.length) {
      throw new Error('a row of a bill of materials is at most one level below the row before it');
    }
    counters.length = level + 1;
    counters[level] = (counters[level] ?? 0) + 1;
    return counters.join('.');
  });
}

/**
 * The text of a row's definition: its label, a mirror image as the opposite hand; empty if the assembly has no such
 * definition.
 *
 * # Preconditions
 * None.
 */
export function rowPart(view: Revived<AssemblyView>, row: Revived<BomRowView>, t: Translate): string {
  const definition = definitionOf(view, row.definition);
  return definition === null ? '' : definitionText(definition, t);
}

/** A field of the CSV, quoted if it holds the separator, a quote or a line break. */
function csvField(text: string): string {
  return /[;"\r\n]/.test(text) ? CSV_QUOTE + text.replaceAll(CSV_QUOTE, CSV_QUOTE + CSV_QUOTE) + CSV_QUOTE : text;
}

/**
 * The bill of materials as CSV: a line of the column titles, then a line per row with its item number, its part, its
 * quantity and its volume in mm³ in the numbers of `locale` (empty for a part whose volume the kernel could not give).
 *
 * # Preconditions
 * As `itemNumbers` for `rows`.
 *
 * # Cost
 * O(rows · (depth + definitions)).
 */
export function bomCsv(
  view: Revived<AssemblyView>,
  rows: readonly Revived<BomRowView>[],
  t: Translate,
  locale: Locale,
): string {
  const numbers = itemNumbers(rows);
  const head = [t('bom.column.item'), t('bom.column.part'), t('bom.column.quantity'), t('bom.column.volume')];
  const lines = rows.map((row, i) => [
    numbers[i] ?? '',
    rowPart(view, row, t),
    String(row.quantity),
    row.volume === null ? '' : formatNumber(locale, row.volume),
  ]);
  return [head, ...lines].map((fields) => fields.map(csvField).join(CSV_SEPARATOR) + CSV_LINE_END).join('');
}
