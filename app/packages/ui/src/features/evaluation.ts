// The kernel's evaluation of an expression the user types into a field of a number: asked once the typing rests, so
// that a field shows the value or marks the error while the user types. The kernel's evaluator is the only one; the UI
// converts only plain numbers itself (see `plainNumber`).
import type { ErrorView, NumberKindView, Revived } from '@purrametric/protocol';
import type { Evaluated } from '@purrametric/store';
import { useEffect, useEffectEvent, useState } from 'react';

import { useUiContext } from '../context';

/**
 * How long a field waits after the last keystroke before it asks the kernel for the value of an expression, in
 * milliseconds: short enough to follow the typing, long enough not to ask for every character.
 */
export const EVALUATE_DELAY_MS = 150;

/** Where the evaluation of the text of a field stands. */
export type Evaluation =
  /** The field holds no expression to evaluate: nothing, or a plain number. */
  | { readonly status: 'none' }
  /** The kernel's answer for the text is awaited. */
  | { readonly status: 'pending' }
  /** The value as the number stores it, and whether the text names a variable. */
  | { readonly status: 'value'; readonly value: number; readonly namesVariable: boolean }
  /** Why the text has no value, at its place in the text. */
  | { readonly status: 'error'; readonly error: Revived<ErrorView> }
  /** The kernel did not answer, e.g. without a connection. */
  | { readonly status: 'unanswered' };

const NONE: Evaluation = { status: 'none' };

const PENDING: Evaluation = { status: 'pending' };

/** The evaluation an answer of the kernel is. */
function evaluationOf(answer: Evaluated | null): Evaluation {
  if (answer === null) {
    return { status: 'unanswered' };
  }
  const { result, namesVariable } = answer;
  return result.type === 'value'
    ? { status: 'value', value: result.value, namesVariable }
    : { status: 'error', error: result.error };
}

/** An answer of the kernel, with the question it answers. */
interface Answered {
  readonly text: string;
  readonly kind: NumberKindView;
  readonly evaluation: Evaluation;
}

/** Does nothing with an answer of the kernel. */
function ignoreAnswer(): void {}

/**
 * The kernel's evaluation of `text` as a number of `kind` (`evaluateNumber`), asked `EVALUATE_DELAY_MS` after the
 * text last changed; pending until the answer for this text arrives.
 *
 * # Parameters
 * - `text`: the expression typed, or none while the field holds none (nothing is asked then).
 * - `kind`: the kind of number the field enters.
 * - `onAnswer`: called once with the evaluation when the answer for the current text arrives, in its latest version;
 *   an answer for a text replaced meanwhile is dropped without it.
 *
 * # Preconditions
 * Called in a component below `UiProvider`.
 *
 * # Cost
 * One request per pause in the typing; the request waits in the queue behind a regeneration that runs.
 */
export function useEvaluation(
  text: string | null,
  kind: NumberKindView,
  onAnswer: (evaluation: Evaluation) => void = ignoreAnswer,
): Evaluation {
  const { app } = useUiContext();
  const [answered, setAnswered] = useState<Answered | null>(null);
  const answer = useEffectEvent(onAnswer);
  useEffect(() => {
    if (text === null) {
      return;
    }
    let current = true;
    const timer = setTimeout(() => {
      void app.actions.evaluateNumber(text, kind).then((evaluated) => {
        if (current) {
          const evaluation = evaluationOf(evaluated);
          setAnswered({ text, kind, evaluation });
          answer(evaluation);
        }
      });
    }, EVALUATE_DELAY_MS);
    return () => {
      current = false;
      clearTimeout(timer);
    };
  }, [app, text, kind]);
  if (text === null) {
    return NONE;
  }
  return answered !== null && answered.text === text && answered.kind === kind ? answered.evaluation : PENDING;
}
