// The fields of the net a surface lies on: the degree and the spans along U and V. Shared by the pages of the features
// whose surfaces lie on a net the user chooses, the Freeform and the meowNURBS fill.
import { MAX_SPLINE_DEGREE } from '../modes/sketch/tools';
import { WholeNumberField } from './fields';
import {
  FREEFORM_DEFAULT_DEGREE,
  FREEFORM_MAX_SPANS,
  FREEFORM_MIN_DEGREE,
  FREEFORM_ONE_SPAN_DEGREE,
  ONE_SPAN,
} from './freeform';

/** The degree and the spans of a net along U and V. */
export interface NetSize {
  readonly degree: readonly [number, number];
  readonly spans: readonly [number, number];
}

/** The net a page starts from: a single patch of `FREEFORM_DEFAULT_DEGREE`. */
export const DEFAULT_NET_SIZE: NetSize = {
  degree: [FREEFORM_DEFAULT_DEGREE, FREEFORM_DEFAULT_DEGREE],
  spans: ONE_SPAN,
};

/** The code of the error of a degree out of range. */
const DEGREE_FAILURE = 'Parameter.DegreeOutOfRange';

/** The codes of the errors of the spans. */
const SPANS_FAILURES: ReadonlySet<string> = new Set(['Parameter.SpansOutOfRange', 'Parameter.SpansBelowCubic']);

/**
 * `size` with the degree `degree` along U (`axis` 0) or V (1). A degree that allows a single span takes the spans with it.
 *
 * # Preconditions
 * None.
 */
export function withDegree(size: NetSize, axis: 0 | 1, degree: number): NetSize {
  const spans = degree <= FREEFORM_ONE_SPAN_DEGREE ? 1 : size.spans[axis];
  return axis === 0
    ? { degree: [degree, size.degree[1]], spans: [spans, size.spans[1]] }
    : { degree: [size.degree[0], degree], spans: [size.spans[0], spans] };
}

/**
 * `size` with `spans` spans along U (`axis` 0) or V (1).
 *
 * # Preconditions
 * None.
 */
export function withSpans(size: NetSize, axis: 0 | 1, spans: number): NetSize {
  return { degree: size.degree, spans: axis === 0 ? [spans, size.spans[1]] : [size.spans[0], spans] };
}

/** Properties of the fields of the degree. */
export interface DegreeFieldsProps {
  readonly degree: NetSize['degree'];
  /** The code of the error of the preview, which marks the fields it concerns. */
  readonly failure: string | null;
  /** Sets the degree along U (`axis` 0) or V (1). */
  readonly change: (axis: 0 | 1, degree: number) => void;
}

/** The degree along U and V. */
export function DegreeFields({ degree, failure, change }: DegreeFieldsProps) {
  return ([0, 1] as const).map((axis) => (
    <WholeNumberField
      key={axis}
      label={axis === 0 ? 'freeform.degreeU' : 'freeform.degreeV'}
      value={degree[axis]}
      min={FREEFORM_MIN_DEGREE}
      max={MAX_SPLINE_DEGREE}
      change={(next) => change(axis, next)}
      invalid={failure === DEGREE_FAILURE}
    />
  ));
}

/** Properties of the fields of a net. */
export interface NetSizeFieldsProps {
  readonly size: NetSize;
  /** The code of the error of the preview, which marks the fields it concerns. */
  readonly failure: string | null;
  readonly change: (size: NetSize) => void;
}

/** The spans along U and V. */
export function SpansFields({ size, failure, change }: NetSizeFieldsProps) {
  return ([0, 1] as const).map((axis) => (
    <WholeNumberField
      key={axis}
      label={axis === 0 ? 'freeform.spansU' : 'freeform.spansV'}
      value={size.spans[axis]}
      min={1}
      max={size.degree[axis] <= FREEFORM_ONE_SPAN_DEGREE ? 1 : FREEFORM_MAX_SPANS}
      change={(spans) => change(withSpans(size, axis, spans))}
      invalid={failure !== null && SPANS_FAILURES.has(failure)}
    />
  ));
}

/** The degree along U and V, then the spans along U and V. */
export function NetSizeFields({ size, failure, change }: NetSizeFieldsProps) {
  return (
    <>
      <DegreeFields
        degree={size.degree}
        failure={failure}
        change={(axis, degree) => change(withDegree(size, axis, degree))}
      />
      <SpansFields size={size} failure={failure} change={change} />
    </>
  );
}
