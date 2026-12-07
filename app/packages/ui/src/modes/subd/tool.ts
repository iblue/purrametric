// What a tool of the SubD mode is: a module with an id, what it needs selected, its parameters, and the operations it
// builds from the selection and the values of its parameters. The generic page renders any tool from these; the frame
// of the mode knows no single tool, only the registry of tools.
import type { BasePlaneView, Revived, SubdElement, SubdKind, SubdOp } from '@purrametric/protocol';
import type { SubdValue } from '@purrametric/store';

import type { ValueRange } from '../../features/expression';
import type { MessageKey } from '../../i18n/i18n';
import type { IconName } from '../../icons';

/** A point in world coordinates, in millimetres. */
export type Point = readonly [number, number, number];

/** The selected elements of each kind, each in the order they were selected. */
export interface SelectedElements {
  readonly vertex: readonly Revived<SubdElement>[];
  readonly edge: readonly Revived<SubdElement>[];
  readonly face: readonly Revived<SubdElement>[];
}

/**
 * The selected elements by kind.
 *
 * # Cost
 * O(selected elements).
 */
export function selectedElements(selection: Iterable<Revived<SubdElement>>): SelectedElements {
  const lists: Record<SubdKind, Revived<SubdElement>[]> = { vertex: [], edge: [], face: [] };
  for (const element of selection) {
    lists[element.kind].push(element);
  }
  return lists;
}

/** The kinds of elements of a cage. */
export const ELEMENT_KINDS: readonly SubdKind[] = ['vertex', 'edge', 'face'];

/** How many elements of a kind a tool takes: at least `min`, and at most `max` if given. */
export interface Count {
  readonly min: number;
  readonly max?: number;
}

/**
 * What a tool needs selected: one of its alternatives. An alternative names the kinds it needs, each with a count;
 * a kind it does not name does not matter. An alternative without kinds (a tool that creates something) is always
 * met.
 */
export type SelectionNeed = readonly Partial<Record<SubdKind, Count>>[];

/** Whether the selection meets one alternative of a need; whether it meets the need if it meets any. */
export function meetsNeed(need: SelectionNeed, selected: SelectedElements): boolean {
  return need.some((alternative) =>
    ELEMENT_KINDS.every((kind) => {
      const count = alternative[kind];
      if (count === undefined) {
        return true;
      }
      const n = selected[kind].length;
      return n >= count.min && (count.max === undefined || n <= count.max);
    }),
  );
}

/** Whether a tool works on the selection: a change of the selection shows it again. */
export function isSelective(tool: SubdTool): boolean {
  return tool.needs.some((alternative) => ELEMENT_KINDS.some((kind) => alternative[kind] !== undefined));
}

/** What a build of operations may need besides the selection and the values. */
export interface BuildContext {
  /** The frames of the base planes, as the kernel reported them. */
  readonly basePlanes: readonly Revived<BasePlaneView>[];
  /** The centre of the selected elements, or none without a selection: the pivot of a motion. */
  readonly pivot: Point | null;
}

/** The parameters every field kind has. */
interface ParameterBase {
  /** The key of the value among the values of the tool. */
  readonly id: string;
  readonly label: MessageKey;
  /** Whether the parameter shows for the given values; absent if always. */
  readonly visible?: (values: Values) => boolean;
}

/** A choice among options whose value is a text. */
export interface ChoiceOptionSpec {
  readonly value: string;
  readonly label: MessageKey;
}

/** The parameter of a tool: what the generic page shows for it, and the value it starts with. */
export type ParameterSpec =
  /** A length in mm, as the user types it with units. */
  | (ParameterBase & { readonly kind: 'length'; readonly default: number; readonly range: ValueRange })
  /** An angle in radians, shown in degrees. */
  | (ParameterBase & { readonly kind: 'angle'; readonly default: number; readonly range: ValueRange })
  /** A share of a whole on the wire, shown in percent. */
  | (ParameterBase & { readonly kind: 'ratio'; readonly default: number; readonly range: ValueRange })
  /** A factor without a unit. */
  | (ParameterBase & { readonly kind: 'factor'; readonly default: number; readonly range: ValueRange })
  /** A whole number from `min` to `max`. */
  | (ParameterBase & {
      readonly kind: 'count';
      readonly default: number;
      readonly min: number;
      readonly max: number;
    })
  /** One of several options. */
  | (ParameterBase & {
      readonly kind: 'choice';
      readonly default: string;
      readonly options: readonly ChoiceOptionSpec[];
    })
  /** A switch. */
  | (ParameterBase & { readonly kind: 'flag'; readonly default: boolean })
  /** Elements of the cage taken from the selection by a button, for what the selection alone cannot tell apart. */
  | (ParameterBase & { readonly kind: 'elements'; readonly elements: SubdKind; readonly hint: MessageKey })
  /** The text of a file the user chooses. */
  | (ParameterBase & { readonly kind: 'file'; readonly hint: MessageKey })
  /** A number the tool keeps for itself, such as an axis a drag of the manipulator chose; no field shows it. */
  | (Omit<ParameterBase, 'label'> & { readonly kind: 'hidden'; readonly default: number });

/** The values of the parameters of a tool by their ids. */
export type Values = Readonly<Record<string, SubdValue>>;

/** A tool of the mode. */
export interface SubdTool {
  /** The id of the tool: its command is `subd.<id>` and its texts `subd.tool.<id>`. */
  readonly id: string;
  readonly icon: IconName;
  /**
   * Whether it adds a component to the cage whatever the cage holds (a primitive, an imported mesh): then it also starts
   * outside the mode, by inserting a feature with an empty cage and opening it.
   */
  readonly creates: boolean;
  /** What it needs selected. */
  readonly needs: SelectionNeed;
  /** What the page asks for. */
  readonly parameters: readonly ParameterSpec[];
  /**
   * Whether the operations are previewed as the values change; a tool without parameters has none to change and runs at
   * once when it is chosen.
   */
  readonly preview: boolean;
  /**
   * The operations of the tool for the selection and the values (with the defaults of the parameters filled in), applied
   * in order as one step; none while the selection or the values are incomplete or cannot be built.
   */
  build(selected: SelectedElements, values: Values, context: BuildContext): readonly Revived<SubdOp>[] | null;
}

/**
 * The values of a tool at the start: the default of every parameter that has one.
 *
 * # Cost
 * O(parameters).
 */
export function defaultValues(tool: SubdTool): Values {
  const values: Record<string, SubdValue> = {};
  for (const parameter of tool.parameters) {
    switch (parameter.kind) {
      case 'elements':
        values[parameter.id] = [];
        break;
      case 'file':
        values[parameter.id] = '';
        break;
      case 'length':
      case 'angle':
      case 'ratio':
      case 'factor':
      case 'count':
      case 'choice':
      case 'flag':
      case 'hidden':
        values[parameter.id] = parameter.default;
        break;
    }
  }
  return values;
}

/** Whether a tool has no parameter the user would set: it runs at once when chosen. */
export function runsAtOnce(tool: SubdTool): boolean {
  return tool.parameters.length === 0;
}

/**
 * The number a value holds.
 *
 * # Preconditions
 * The value `id` is a number (a bug of the tool otherwise: this throws).
 */
export function numberOf(values: Values, id: string): number {
  const value = values[id];
  if (typeof value !== 'number') {
    throw new Error(`the value ${id} of the tool is not a number`);
  }
  return value;
}

/**
 * The text a value holds.
 *
 * # Preconditions
 * The value `id` is a text.
 */
export function textOf(values: Values, id: string): string {
  const value = values[id];
  if (typeof value !== 'string') {
    throw new Error(`the value ${id} of the tool is not a text`);
  }
  return value;
}

/**
 * The switch a value holds.
 *
 * # Preconditions
 * The value `id` is a switch.
 */
export function flagOf(values: Values, id: string): boolean {
  const value = values[id];
  if (typeof value !== 'boolean') {
    throw new Error(`the value ${id} of the tool is not a switch`);
  }
  return value;
}

/**
 * The elements a value holds.
 *
 * # Preconditions
 * The value `id` is a list of elements.
 */
export function elementsOf(values: Values, id: string): readonly Revived<SubdElement>[] {
  const value = values[id];
  if (typeof value === 'number' || typeof value === 'string' || typeof value === 'boolean' || value === undefined) {
    throw new Error(`the value ${id} of the tool is not a list of elements`);
  }
  return value;
}
