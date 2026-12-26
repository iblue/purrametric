// @vitest-environment jsdom
// The variables of the part in the UI: number fields that take expressions the kernel evaluates, the mark of a driven
// number, and the equations dialog, against the test part of the frame with a kernel that evaluates as scripted.
import type { ScriptedAnswer } from '@purrametric/kernel-client/testing';
import type { EvaluationView, FeatureEdit, FeatureView, Request, ReplyBody } from '@purrametric/protocol';
import { act, cleanup, fireEvent, screen, waitFor } from '@testing-library/react';
import { afterEach, describe, expect, it } from 'vitest';

import { type MessageKey, type MessageParams, translate } from '../i18n/i18n';
import { freeName, renamesOf, rowsOf } from './EquationsDialog';
import { answer, barCommand, renderShell } from './shell.fixture';

afterEach(cleanup);

/** A text in the language the tests render in (the browser prefers German). */
function t(key: MessageKey, params?: MessageParams): string {
  return translate('de', key, params);
}

/** The name of the extrusion of the test part. */
const EXTRUDE = 11;

/** An answer of the kernel to an evaluation: the value, and whether the text names a variable. */
interface Scripted {
  readonly result: EvaluationView;
  readonly namesVariable: boolean;
}

/** The value of a length the kernel answers, naming a variable or not. */
function length(value: number, namesVariable: boolean): Scripted {
  return { result: { type: 'value', value, quantity: 'length' }, namesVariable };
}

/** The features of `part` with the drivers `drivers` of the extrusion. */
function withDrivers(features: readonly FeatureView[], drivers: FeatureView['drivers']): FeatureView[] {
  return features.map((feature) => (feature.name === EXTRUDE ? { ...feature, drivers } : feature));
}

/**
 * Answers as the test part does, evaluates the texts of `results` as scripted, answers an evaluation of the table with
 * `variables`, and gives the extrusion the drivers `drivers` in the part it opens.
 */
function scripted(
  results: Readonly<Record<string, Scripted>>,
  drivers: FeatureView['drivers'] = [],
  variables: ReplyBody & { type: 'variablesEvaluated' } = { type: 'variablesEvaluated', rows: [], expressions: [] },
): (request: Request) => ScriptedAnswer {
  return (request) => {
    const { body } = request;
    if (body.type === 'evaluate') {
      const found = results[body.text];
      return found === undefined
        ? { kind: 'failed', error: { type: 'unsupported', code: 'Evaluate' } }
        : { kind: 'ok', body: { type: 'evaluated', ...found } };
    }
    if (body.type === 'evaluateVariables') {
      return { kind: 'ok', body: variables };
    }
    const answered = answer(request);
    if (answered.kind !== 'ok' || answered.body.type !== 'part') {
      return answered;
    }
    const { part } = answered.body;
    return {
      ...answered,
      body: { ...answered.body, part: { ...part, features: withDrivers(part.features, drivers) } },
    };
  };
}

/** The field of the length of the end of the extrusion on its open page. */
async function lengthField(): Promise<HTMLInputElement> {
  fireEvent.doubleClick(await screen.findByText(`${t('token.Extrude')} 1`));
  const field = await screen.findByRole('textbox', { name: (name) => name.startsWith(t('extrude.length')) });
  if (!(field instanceof HTMLInputElement)) {
    throw new Error('the length is an input');
  }
  return field;
}

/** The edits of features the frame sent, without the previews. */
function edits(requests: readonly Request[]): FeatureEdit[] {
  return requests.flatMap(({ body }) => (body.type === 'edit' ? [body.edit] : []));
}

describe('a number field', () => {
  it('sends an expression of a variable as its text with the edit, and a plain number as the value', async () => {
    const { app, transport } = renderShell({ answer: scripted({ '=w*2': length(20, true) }) });
    const field = await lengthField();
    fireEvent.change(field, { target: { value: '=w*2' } });
    await waitFor(() => expect(field.classList).not.toContain('pending'));
    expect(await act(() => app.actions.commitFeature())).toBe(true);
    expect(edits(transport.requests).at(-1)).toMatchObject({
      type: 'replace',
      feature: EXTRUDE,
      expressions: [{ number: { type: 'extent' }, expression: '=w*2' }],
    });
    // A plain number goes as the value, without an expression.
    fireEvent.change(await lengthField(), { target: { value: '30' } });
    expect(await act(() => app.actions.commitFeature())).toBe(true);
    expect(edits(transport.requests).at(-1)).toMatchObject({
      type: 'replace',
      spec: { extent: { type: 'oneSide', end: { type: 'blind', length: 30 } } },
      expressions: [],
    });
  });

  it('is pending until the kernel answers, and a commit before the answer sends the text', async () => {
    const { app, transport } = renderShell({ answer: scripted({ '=w+1': length(11, true) }) });
    const field = await lengthField();
    fireEvent.change(field, { target: { value: '=w+1' } });
    expect(field.classList).toContain('pending');
    expect(field.getAttribute('aria-busy')).toBe('true');
    expect(await act(() => app.actions.commitFeature())).toBe(true);
    expect(edits(transport.requests).at(-1)).toMatchObject({
      expressions: [{ number: { type: 'extent' }, expression: '=w+1' }],
    });
    expect(transport.requestsOf('evaluate')).toEqual([]);
  });

  it('marks an expression the kernel finds no value for, with the message as its title', async () => {
    const error = { code: 'Expression.UnknownName', objects: [], numbers: [1, 3], position: null };
    const { app } = renderShell({
      answer: scripted({ '=abc': { result: { type: 'error', error }, namesVariable: false } }),
    });
    const field = await lengthField();
    fireEvent.change(field, { target: { value: '=abc' } });
    await waitFor(() => expect(field.classList).toContain('invalid'));
    expect(field.getAttribute('title')).toBe(t('expression.unknownName', { name: 'abc' }));
    const { mode } = app.store.getState();
    // The spec keeps the last value; the text goes with the draft for the kernel to refuse.
    expect(mode.kind === 'editFeature' && mode.draft.spec).toMatchObject({
      extent: { end: { type: 'blind', length: 5 } },
    });
  });

  it('keeps an expression the kernel refuses as it was typed when the field is left', async () => {
    const error = { code: 'Expression.UnknownName', objects: [], numbers: [0, 3], position: null };
    renderShell({ answer: scripted({ abc: { result: { type: 'error', error }, namesVariable: false } }) });
    const field = await lengthField();
    fireEvent.focus(field);
    fireEvent.change(field, { target: { value: 'abc' } });
    await waitFor(() => expect(field.classList).toContain('invalid'));
    fireEvent.blur(field);
    expect(field.value).toBe('abc');
    expect(field.classList).toContain('invalid');
    // No mark of a number that follows an expression: this one has none to follow.
    expect(screen.queryByText(t('field.drivenMark'))).toBeNull();
  });

  it('shows a number as the field reads it, without separators between thousands', async () => {
    renderShell({ answer: scripted({ '=w*2': length(1234.5, true) }) });
    const field = await lengthField();
    fireEvent.focus(field);
    fireEvent.change(field, { target: { value: '=w*2' } });
    await waitFor(() => expect(field.classList).not.toContain('pending'));
    fireEvent.blur(field);
    expect(field.value).toBe('1234,5');
  });

  it('marks the place of an error under the text and leaves the caret where the user types', async () => {
    // The kernel reads the text without its trailing space, so an operand missing at the end lies on that space.
    const error = { code: 'Expression.Syntax', objects: [], numbers: [4], position: null };
    renderShell({ answer: scripted({ '10 + ': { result: { type: 'error', error }, namesVariable: false } }) });
    const field = await lengthField();
    field.focus();
    fireEvent.change(field, { target: { value: '10 + ' } });
    field.setSelectionRange(5, 5);
    await waitFor(() => expect(field.classList).toContain('invalid'));
    // The answer took neither the caret nor a selection, so that the next keystroke adds to the text.
    expect([field.selectionStart, field.selectionEnd]).toEqual([5, 5]);
    const marked = field.parentElement?.querySelector('.pm-error-chars');
    expect(marked?.textContent).toBe(' ');
  });

  it('shows a driven value with Σ and its expression as the tooltip, and = with it when edited', async () => {
    renderShell({ answer: scripted({}, [{ number: { type: 'extent' }, expression: 'w/2' }]) });
    const field = await lengthField();
    const mark = await screen.findByTitle(t('field.driven', { expression: 'w/2' }));
    expect(mark.textContent).toBe(t('field.drivenMark'));
    expect(field.value).toBe('5');
    fireEvent.focus(field);
    expect(field.value).toBe('=w/2');
  });

  it('takes a plain number typed into a driven field as the value, and the driver goes', async () => {
    const { app } = renderShell({ answer: scripted({}, [{ number: { type: 'extent' }, expression: 'w/2' }]) });
    const field = await lengthField();
    fireEvent.focus(field);
    fireEvent.change(field, { target: { value: '8' } });
    const { mode } = app.store.getState();
    expect(mode.kind === 'editFeature' && mode.draft.expressions).toEqual([]);
    expect(mode.kind === 'editFeature' && mode.draft.spec).toMatchObject({ extent: { end: { length: 8 } } });
  });

  it('holds an absent number from the first text on: an expression starts it at the value the field showed', async () => {
    const { app } = renderShell({ answer: scripted({ '=w*2': length(20, true) }) });
    await screen.findByText(`${t('token.Extrude')} 1`);
    // A conic fillet whose control at a vertex gives only its rho: its size field is empty and shows the set's 2.
    act(() =>
      app.actions.beginFeature(
        {
          type: 'fillet',
          sets: [
            {
              targets: [16],
              size: 2,
              controls: [{ place: { type: 'vertex', vertex: 17 }, size: null, rho: 0.3 }],
            },
          ],
          sizeKind: 'radius',
          propagate: true,
          propagatesOver: 'bodyAsRounded',
          overflow: 'byConvexity',
          crossSection: { type: 'conic', rho: 0.5 },
          transition: 'straight',
        },
        null,
        true,
      ),
    );
    const [, field] = await screen.findAllByRole('textbox', { name: (name) => name.startsWith(t('fillet.radius')) });
    if (!(field instanceof HTMLInputElement)) {
      throw new Error('the size of the control is an input');
    }
    expect(field.value).toBe('');
    expect(field.placeholder).toBe('2');
    const draft = () => {
      const { mode } = app.store.getState();
      if (mode.kind !== 'editFeature' || mode.draft.spec.type !== 'fillet') {
        throw new Error('the fillet page is open');
      }
      return { controls: mode.draft.spec.sets[0]?.controls, expressions: mode.draft.expressions };
    };
    fireEvent.change(field, { target: { value: '=w*2' } });
    // At once the number is present at the value shown, and its expression goes with the draft.
    const number = { type: 'controlSize', set: 0, control: 0 } as const;
    expect(draft().controls?.[0]?.size).toBe(2);
    expect(draft().expressions).toEqual([{ number, expression: '=w*2' }]);
    // The kernel's value then replaces it.
    await waitFor(() => expect(draft().controls?.[0]?.size).toBe(20));
    expect(draft().expressions).toEqual([{ number, expression: '=w*2' }]);
    // Emptying the field makes the number absent again, and its expression goes with it.
    fireEvent.change(field, { target: { value: '' } });
    expect(draft().controls?.[0]?.size).toBeNull();
    expect(draft().expressions).toEqual([]);
  });
});

describe('the equations dialog', () => {
  const syntax = { code: 'Variable.Expression.Syntax', objects: [], numbers: [1, 2], position: null };

  it('shows the error of a row at the row and refuses OK while a row has one', async () => {
    const { app } = renderShell({
      answer: scripted({}, [], {
        type: 'variablesEvaluated',
        rows: [
          { type: 'value', value: 40, quantity: 'length' },
          { type: 'error', error: syntax },
        ],
        expressions: ['40 mm', 'w*'],
      }),
    });
    await screen.findByText(`${t('token.Extrude')} 1`);
    fireEvent.click(barCommand(t('command.equations')));
    fireEvent.click(await screen.findByRole('button', { name: t('equations.add') }));
    fireEvent.click(screen.getByRole('button', { name: t('equations.add') }));
    const names = screen.getAllByRole('textbox', { name: t('equations.name') });
    expect(names.map((name) => (name instanceof HTMLInputElement ? name.value : null))).toEqual(['D1', 'D2']);
    expect(await screen.findByText('40 mm')).toBeDefined();
    expect(await screen.findByText(t('error.Expression.Syntax'))).toBeDefined();
    const ok = screen.getByRole('button', { name: t('common.ok') });
    expect(ok instanceof HTMLButtonElement && ok.disabled).toBe(true);
    expect(app.store.getState().part?.variables).toEqual([]);
  });
});

describe('the rows of the dialog', () => {
  const part = [
    { name: 'w', expression: '40', value: 40, quantity: 'plain' as const },
    { name: 'h', expression: 'w/2', value: 20, quantity: 'plain' as const },
  ];

  it('start as the table of the part, each with its name in the part', () => {
    expect(rowsOf(part)).toEqual([
      { key: 0, name: 'w', expression: '40', original: 'w' },
      { key: 1, name: 'h', expression: 'w/2', original: 'h' },
    ]);
  });

  it('give a new row the first name of D1, D2, … that no row has', () => {
    expect(freeName([])).toBe('D1');
    expect(freeName([{ key: 0, name: 'D1', expression: '0', original: null }])).toBe('D2');
    expect(freeName([{ key: 0, name: 'D2', expression: '0', original: null }])).toBe('D1');
  });

  it('are renames where a variable of the part has another name, and nothing for added rows', () => {
    const [w, h] = rowsOf(part);
    if (w === undefined || h === undefined) {
      throw new Error('two rows');
    }
    expect(renamesOf([{ ...w, name: 'width' }, h, { key: 2, name: 'x', expression: '1', original: null }])).toEqual([
      ['w', 'width'],
    ]);
    expect(renamesOf(rowsOf(part))).toEqual([]);
  });
});
