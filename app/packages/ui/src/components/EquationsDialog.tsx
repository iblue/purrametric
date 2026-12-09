// The equations dialog: the variables of the part in the order of its table, each with its name, its expression and
// its value or its error, to add, remove, move, rename and change. While the user edits, the kernel evaluates the
// table as it stands (`evaluateVariables`), and every row shows what the kernel answered for it; OK replaces the table
// of the part (`setVariables`), one step of the history, and is refused while a row has an error. Renaming a variable
// of the part is a rename, which the kernel applies to every expression that names it, in the table and in the
// features; the expressions of the dialog are written in the names the variables had when it opened, and in the names
// of the variables added in it. Cancel changes nothing.
import type { EvaluationView, QuantityView, RequestError, Revived, VariableView } from '@purrametric/protocol';
import type { EvaluatedVariables } from '@purrametric/store';
import { useEffect, useMemo, useState } from 'react';

import { useAppState, useNameLabel, useTranslate, useUi, useUiContext } from '../context';
import { EVALUATE_DELAY_MS } from '../features/evaluation';
import { errorMessage, type NameTextOf, requestErrorMessage } from '../i18n/errors';
import {
  formatNumber,
  listMessage,
  type Locale,
  type Message,
  type MessageKey,
  type MessagePart,
  messageText,
  translateMessage,
} from '../i18n/i18n';
import { Icon } from '../icons';
import { MessageText } from './MessageText';

/** A row of the dialog: a variable as the user edits it. */
export interface EquationRow {
  /** Tells the row from the others while rows are added, removed and moved. */
  readonly key: number;
  readonly name: string;
  readonly expression: string;
  /** The name the variable has in the part, none for a variable added in the dialog. */
  readonly original: string | null;
}

/** The start of the names the dialog gives the variables it adds, followed by a number: D1, D2, … */
const NEW_NAME_PREFIX = 'D';

/** The expression of a variable the dialog adds: a plain zero, for the user to overwrite. */
const NEW_EXPRESSION = '0';

/** The unit a value of each quantity is shown with, none for a plain number. */
const QUANTITY_UNITS: Readonly<Record<QuantityView, MessageKey | null>> = {
  length: 'unit.mm',
  angle: 'unit.deg',
  plain: null,
};

/**
 * The rows of the table of the part, in its order.
 *
 * # Preconditions
 * None.
 */
export function rowsOf(variables: readonly Revived<VariableView>[]): readonly EquationRow[] {
  return variables.map((variable, key) => ({
    key,
    name: variable.name,
    expression: variable.expression,
    original: variable.name,
  }));
}

/**
 * The name of a variable added to `rows`: the first of D1, D2, … that no row has.
 *
 * # Preconditions
 * None.
 */
export function freeName(rows: readonly EquationRow[]): string {
  const taken = new Set(rows.map((row) => row.name));
  let number = 1;
  while (taken.has(`${NEW_NAME_PREFIX}${number}`)) {
    number += 1;
  }
  return `${NEW_NAME_PREFIX}${number}`;
}

/**
 * The renames of `rows`: per variable of the part whose row has another name now, its name in the part and its name
 * in the dialog.
 *
 * # Preconditions
 * None.
 */
export function renamesOf(rows: readonly EquationRow[]): readonly (readonly [string, string])[] {
  return rows.flatMap((row) => (row.original !== null && row.original !== row.name ? [[row.original, row.name]] : []));
}

/** `rows` with the row at `at` moved by `by` places, or as they are if it would leave the table. */
function moved(rows: readonly EquationRow[], at: number, by: number): readonly EquationRow[] {
  const to = at + by;
  const row = rows[at];
  if (row === undefined || to < 0 || to >= rows.length) {
    return rows;
  }
  const without = rows.filter((_, index) => index !== at);
  return [...without.slice(0, to), row, ...without.slice(to)];
}

/** The text of a value with its unit, in the language of the UI. */
function valueText(locale: Locale, t: (key: MessageKey) => string, value: Revived<EvaluationView>): string {
  if (value.type !== 'value') {
    return '';
  }
  const unit = QUANTITY_UNITS[value.quantity];
  const number = formatNumber(locale, value.value);
  return unit === null ? number : `${number} ${t(unit)}`;
}

/**
 * The message of the kernel's refusal of a new table: the objects it names (the features that use a removed variable,
 * the feature and the dimension that cannot take their new values) first, then why.
 */
function refusalMessage(locale: Locale, error: Revived<RequestError>, nameOf: NameTextOf): Message {
  const message = requestErrorMessage(locale, error, nameOf);
  if (error.type !== 'refused' || error.error.objects.length === 0) {
    return message;
  }
  const objects = error.error.objects.map((name): MessagePart => ({ kind: 'object', name, text: nameOf(name) }));
  return translateMessage(locale, 'equations.refused', { objects: listMessage(locale, objects), error: message });
}

/** The dialog while the part is open; it starts with the table of the part. */
export function EquationsDialog() {
  const variables = useAppState((state) => state.part?.variables ?? []);
  // The dialog edits a copy of the table as it was when it opened.
  const [rows, setRows] = useState(() => rowsOf(variables));
  return <EquationsTable rows={rows} setRows={setRows} />;
}

/** The kernel's answer for the rows it was asked about; none if it did not answer. */
interface Answered {
  readonly rows: readonly EquationRow[];
  readonly result: EvaluatedVariables | null;
}

/** Properties of the table of the dialog. */
interface EquationsTableProps {
  readonly rows: readonly EquationRow[];
  readonly setRows: (rows: readonly EquationRow[]) => void;
}

/** The rows, the live values and errors, and the buttons of the dialog. */
function EquationsTable({ rows, setRows }: EquationsTableProps) {
  const t = useTranslate();
  const { app, ui } = useUiContext();
  const locale = useUi((state) => state.locale);
  const nameLabel = useNameLabel();
  const [answer, setAnswer] = useState<Answered | null>(null);
  const [refused, setRefused] = useState<Revived<RequestError> | null>(null);
  const [working, setWorking] = useState(false);
  const table = useMemo(() => rows.map(({ name, expression }) => ({ name, expression })), [rows]);
  const renames = useMemo(() => renamesOf(rows), [rows]);
  useEffect(() => {
    let current = true;
    const timer = setTimeout(() => {
      void app.actions.evaluateVariables(table, renames).then((result) => {
        if (current) {
          setAnswer({ rows, result });
        }
      });
    }, EVALUATE_DELAY_MS);
    return () => {
      current = false;
      clearTimeout(timer);
    };
  }, [app, rows, table, renames]);
  const evaluated = answer !== null && answer.rows === rows ? answer.result : null;
  const valid = evaluated !== null && evaluated.rows.every((row) => row.type === 'value');
  const close = () => ui.setState({ partDialog: null });
  const change = (at: number, next: Partial<Pick<EquationRow, 'name' | 'expression'>>) => {
    setRefused(null);
    setRows(rows.map((row, index) => (index === at ? { ...row, ...next } : row)));
  };
  const ok = () => {
    if (!valid || working) {
      return;
    }
    setWorking(true);
    // The table in the new names: the expressions as the kernel renamed them.
    const renamed = rows.map((row, index) => ({
      name: row.name,
      expression: evaluated.expressions[index] ?? row.expression,
    }));
    void app.actions.setVariables(renamed, renames).then((outcome) => {
      setWorking(false);
      if (outcome.kind === 'applied') {
        close();
      } else if (outcome.kind === 'refused') {
        setRefused(outcome.error);
      }
    });
  };
  return (
    <div className="dialog-backdrop">
      <form
        className="dialog equations-dialog"
        role="dialog"
        aria-modal="true"
        aria-labelledby="equations-title"
        onSubmit={(event) => {
          event.preventDefault();
          ok();
        }}
      >
        <h2 id="equations-title" className="dialog-title">
          <Icon name="equations" />
          {t('equations.title')}
        </h2>
        <p className="dialog-hint">{t('equations.note')}</p>
        {rows.length === 0 ? (
          <p className="dialog-hint">{t('equations.empty')}</p>
        ) : (
          <table className="equations-table">
            <thead>
              <tr>
                <th>{t('equations.name')}</th>
                <th>{t('equations.expression')}</th>
                <th>{t('equations.value')}</th>
                <th />
              </tr>
            </thead>
            <tbody>
              {rows.map((row, index) => {
                const result = evaluated?.rows[index] ?? null;
                const error =
                  result?.type === 'error'
                    ? messageText(errorMessage(locale, result.error, nameLabel, evaluated?.expressions[index] ?? null))
                    : null;
                const name = row.name === '' ? String(index + 1) : row.name;
                return (
                  <tr key={row.key} className={error === null ? undefined : 'invalid'}>
                    <td>
                      <input
                        className="dialog-input"
                        aria-label={t('equations.name')}
                        value={row.name}
                        onChange={(event) => change(index, { name: event.target.value })}
                      />
                    </td>
                    <td>
                      <input
                        className="dialog-input"
                        aria-label={t('equations.expression')}
                        value={row.expression}
                        onChange={(event) => change(index, { expression: event.target.value })}
                      />
                    </td>
                    <td className={error === null ? 'equations-value' : 'equations-error'}>
                      {error ?? (result === null ? '' : valueText(locale, t, result))}
                    </td>
                    <td className="equations-actions">
                      <button
                        type="button"
                        title={t('equations.moveUp', { name })}
                        aria-label={t('equations.moveUp', { name })}
                        disabled={index === 0}
                        onClick={() => setRows(moved(rows, index, -1))}
                      >
                        {t('equations.upSymbol')}
                      </button>
                      <button
                        type="button"
                        title={t('equations.moveDown', { name })}
                        aria-label={t('equations.moveDown', { name })}
                        disabled={index === rows.length - 1}
                        onClick={() => setRows(moved(rows, index, 1))}
                      >
                        {t('equations.downSymbol')}
                      </button>
                      <button
                        type="button"
                        title={t('equations.remove', { name })}
                        aria-label={t('equations.remove', { name })}
                        onClick={() => {
                          setRefused(null);
                          setRows(rows.filter((_, at) => at !== index));
                        }}
                      >
                        {t('pm.removeSymbol')}
                      </button>
                    </td>
                  </tr>
                );
              })}
            </tbody>
          </table>
        )}
        <div className="dialog-buttons equations-add">
          <button
            type="button"
            className="dialog-button"
            onClick={() => {
              const key = rows.reduce((largest, row) => Math.max(largest, row.key + 1), 0);
              setRows([...rows, { key, name: freeName(rows), expression: NEW_EXPRESSION, original: null }]);
            }}
          >
            {t('equations.add')}
          </button>
        </div>
        {refused !== null && (
          <p className="dialog-error" role="alert">
            <MessageText message={refusalMessage(locale, refused, nameLabel)} />
          </p>
        )}
        <div className="dialog-buttons">
          <button type="submit" className="dialog-button primary" disabled={!valid || working}>
            {t('common.ok')}
          </button>
          <button type="button" className="dialog-button" onClick={close}>
            {t('common.cancel')}
          </button>
        </div>
      </form>
    </div>
  );
}
