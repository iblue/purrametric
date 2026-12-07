// The parts the tools are made of: constructors of the specs of parameters, the choice of a plane with its offset and what
// a plane parameter makes of them, and the lists of elements the operations take. Each is shared by several tools.
import type { BasePlane, NameId } from '@purrametric/protocol';
import type { ModelPickKind } from '@purrametric/viewer/api';

import type { ValueRange } from '../../features/expression';
import type { MessageKey } from '../../i18n/i18n';
import { messageKey } from './keys';
import { type Frame, planeFrame } from './frames';
import {
  type BuildContext,
  type ChoiceOptionSpec,
  numberOf,
  type ObjectsTaken,
  type Point,
  type ParameterSpec,
  textOf,
  type Values,
} from './tool';

/** The settings every constructor of a parameter takes after its own. */
interface Options {
  readonly visible?: (values: Values) => boolean;
}

/** A length in millimetres. */
export function lengthParameter(
  id: string,
  label: MessageKey,
  value: number,
  range: ValueRange = 'positive',
  options: Options = {},
): ParameterSpec {
  return { kind: 'length', id, label, default: value, range, ...options };
}

/** An angle in radians. */
export function angleParameter(
  id: string,
  label: MessageKey,
  value: number,
  range: ValueRange = 'positive',
  options: Options = {},
): ParameterSpec {
  return { kind: 'angle', id, label, default: value, range, ...options };
}

/** A share of a whole, 0 to 1 on the wire. */
export function ratioParameter(
  id: string,
  label: MessageKey,
  value: number,
  range: ValueRange = 'share',
  options: Options = {},
): ParameterSpec {
  return { kind: 'ratio', id, label, default: value, range, ...options };
}

/** A factor without a unit. */
export function factorParameter(
  id: string,
  label: MessageKey,
  value: number,
  range: ValueRange = 'positive',
  options: Options = {},
): ParameterSpec {
  return { kind: 'factor', id, label, default: value, range, ...options };
}

/** A whole number from `min` to `max`. */
export function countParameter(
  id: string,
  label: MessageKey,
  value: number,
  min: number,
  max: number,
  options: Options = {},
): ParameterSpec {
  return { kind: 'count', id, label, default: value, min, max, ...options };
}

/** One of several options; the first is the default unless one is given. */
export function choiceParameter(
  id: string,
  label: MessageKey,
  options: readonly ChoiceOptionSpec[],
  initial?: string,
  settings: Options = {},
): ParameterSpec {
  const [first] = options;
  if (first === undefined) {
    throw new Error(`the choice ${id} has no option`);
  }
  return { kind: 'choice', id, label, options, default: initial ?? first.value, ...settings };
}

/** A switch. */
export function flagParameter(id: string, label: MessageKey, value = false, options: Options = {}): ParameterSpec {
  return { kind: 'flag', id, label, default: value, ...options };
}

/** The frame of a base plane, or none before the kernel has told the base planes. */
export function planeFrameOf(context: BuildContext, plane: BasePlane): Frame | null {
  return planeFrame(context.basePlanes, plane, 0);
}

/** The three components of a vector held in the values `<prefix>X`, `<prefix>Y` and `<prefix>Z`. */
export function vectorOf(values: Values, prefix: string): Point {
  return [numberOf(values, `${prefix}X`), numberOf(values, `${prefix}Y`), numberOf(values, `${prefix}Z`)];
}

/** The three parameters of a vector of lengths, under the ids `<prefix>X`, `<prefix>Y` and `<prefix>Z`. */
export function vectorParameters(
  prefix: string,
  labels: readonly [MessageKey, MessageKey, MessageKey],
  initial: Point,
  options: Options = {},
): readonly ParameterSpec[] {
  return [
    lengthParameter(`${prefix}X`, labels[0], initial[0], 'any', options),
    lengthParameter(`${prefix}Y`, labels[1], initial[1], 'any', options),
    lengthParameter(`${prefix}Z`, labels[2], initial[2], 'any', options),
  ];
}

/** The three numbers of a vector the tool keeps for itself, under the ids `<prefix>X`, `<prefix>Y` and `<prefix>Z`. */
export function hiddenVector(prefix: string, initial: Point): readonly ParameterSpec[] {
  return [
    { kind: 'hidden', id: `${prefix}X`, default: initial[0] },
    { kind: 'hidden', id: `${prefix}Y`, default: initial[1] },
    { kind: 'hidden', id: `${prefix}Z`, default: initial[2] },
  ];
}

/** The options of a choice whose labels are `subd.option.<group>.<value>`. */
export function optionsOf(group: string, values: readonly string[]): readonly ChoiceOptionSpec[] {
  return values.map((value) => ({ value, label: optionLabel(group, value) }));
}

/** The label of an option: its key is built from the group and the value. */
function optionLabel(group: string, value: string): MessageKey {
  return messageKey(`subd.option.${group}.${value}`);
}

/** The base planes in the order the pages list them, with their labels. */
export const PLANE_OPTIONS: readonly ChoiceOptionSpec[] = [
  { value: 'Top', label: 'plane.Top' },
  { value: 'Front', label: 'plane.Front' },
  { value: 'Right', label: 'plane.Right' },
];

/** Whether a text names a base plane. */
function isBasePlane(value: string): value is BasePlane {
  return value === 'Top' || value === 'Front' || value === 'Right';
}

/**
 * The parameters that choose a plane: one of the base planes and the distance of the plane from it along its normal,
 * under the ids `plane` and `offset`.
 */
export function planeParameters(options: Options = {}): readonly ParameterSpec[] {
  return [
    choiceParameter('plane', 'subd.param.plane', PLANE_OPTIONS, 'Top', options),
    lengthParameter('offset', 'subd.param.offset', 0, 'any', options),
  ];
}

/**
 * The frame of the plane the parameters `plane` and `offset` choose, or none before the kernel has told the base planes.
 *
 * # Preconditions
 * The values hold the parameters of `planeParameters` (else this throws: a bug of the tool).
 */
export function chosenPlane(values: Values, context: BuildContext, plane = 'plane', offset = 'offset'): Frame | null {
  const name = textOf(values, plane);
  if (!isBasePlane(name)) {
    throw new Error(`${name} is no base plane`);
  }
  return planeFrame(context.basePlanes, name, numberOf(values, offset));
}

/**
 * What a pick of a curve can be: a curve of a sketch, a piece of one, an Edge, a piece of one. A piece is the part of a
 * curve between two neighbouring points of the sketches on it; where a curve has no such point inside its range it is its
 * own only piece and is picked as the curve.
 */
export const CURVE_PICKS: readonly ModelPickKind[] = ['sketchCurve', 'sketchPiece', 'edge', 'edgePiece'];

/** What a pick of a Face can be. */
export const FACE_PICKS: readonly ModelPickKind[] = ['face'];

/** The field of objects of the model picked in the 3D view, in the order picked. */
export function objectsParameter(
  id: string,
  label: MessageKey,
  hint: MessageKey,
  picks: readonly ModelPickKind[],
  takes: ObjectsTaken = 'object',
  options: Options = {},
): ParameterSpec {
  return { kind: 'objects', id, label, hint, picks, takes, ...options };
}

/** The field of an ordered list of sections of objects, which starts with `min` empty sections. */
export function sectionsParameter(
  id: string,
  label: MessageKey,
  hint: MessageKey,
  picks: readonly ModelPickKind[],
  min: number,
  options: Options = {},
): ParameterSpec {
  return { kind: 'sections', id, label, hint, picks, min, ...options };
}

/** The ids of the numbers a point of the model is kept in: its three coordinates and whether it was picked. */
export function pointIds(id: string): {
  readonly x: string;
  readonly y: string;
  readonly z: string;
  readonly set: string;
} {
  return { x: `${id}X`, y: `${id}Y`, z: `${id}Z`, set: `${id}Set` };
}

/** The field of a point picked on an object of the model, with the hidden numbers it is kept in. */
export function pointParameters(
  id: string,
  label: MessageKey,
  hint: MessageKey,
  picks: readonly ModelPickKind[],
  options: Options = {},
): readonly ParameterSpec[] {
  const ids = pointIds(id);
  return [
    { kind: 'point', id, label, hint, picks, ...options },
    { kind: 'hidden', id: ids.x, default: 0 },
    { kind: 'hidden', id: ids.y, default: 0 },
    { kind: 'hidden', id: ids.z, default: 0 },
    { kind: 'hidden', id: ids.set, default: 0 },
  ];
}

/** The point a field of a point holds, or none before one was picked. */
export function pickedPoint(values: Values, id: string): Point | null {
  const ids = pointIds(id);
  return numberOf(values, ids.set) === 0
    ? null
    : [numberOf(values, ids.x), numberOf(values, ids.y), numberOf(values, ids.z)];
}

/** The names of the objects of the lists, each once, in the order they appear. */
export function distinctNames(lists: readonly (readonly NameId[])[]): readonly NameId[] {
  return [...new Set(lists.flat())];
}
