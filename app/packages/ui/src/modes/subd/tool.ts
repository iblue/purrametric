// What a tool of the SubD mode is: a module with an id, what it needs selected, its parameters, and the operations it
// builds from the selection and the values of its parameters. The generic page renders any tool from these; the frame
// of the mode knows no single tool, only the registry of tools.
import type { BasePlaneView, NameId, Revived, SubdElement, SubdKind, SubdOp } from '@purrametric/protocol';
import type { SubdValue } from '@purrametric/store';

import type { ValueRange } from '../../features/expression';
import type { ModelPickKind } from '@purrametric/viewer/api';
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
  /** The text of a file the user chooses, of one of the extensions `accept` lists (separated by commas). */
  | (ParameterBase & { readonly kind: 'file'; readonly hint: MessageKey; readonly accept: string })
  /**
   * Objects of the model picked in the 3D view while the field is active, in the order picked; a pick toggles one. The
   * value is the list of their names.
   */
  | (ParameterBase & {
      readonly kind: 'objects';
      readonly hint: MessageKey;
      /** What the 3D view lets the user pick while the field is active. */
      readonly picks: readonly ModelPickKind[];
      /** What a hit stands for: the object itself, or the body of a picked face. */
      readonly takes: ObjectsTaken;
    })
  /**
   * An ordered list of sections, each a list of objects of the model picked in the 3D view while its box is active. The
   * value is the list of the lists of names; the page adds and removes sections.
   */
  | (ParameterBase & {
      readonly kind: 'sections';
      readonly hint: MessageKey;
      readonly picks: readonly ModelPickKind[];
      /** The fewest sections the tool needs, which the page starts with. */
      readonly min: number;
    })
  /**
   * A point of the model picked in the 3D view on one of the objects of `picks` while the field is active. The value
   * lives in the hidden numbers `<id>X`, `<id>Y`, `<id>Z` and `<id>Set` (1 once picked), which `pointParameters` makes.
   */
  | (ParameterBase & {
      readonly kind: 'point';
      readonly hint: MessageKey;
      readonly picks: readonly ModelPickKind[];
    })
  /** A number the tool keeps for itself, such as an axis a drag of the manipulator chose; no field shows it. */
  | (Omit<ParameterBase, 'label'> & { readonly kind: 'hidden'; readonly default: number });

/** What a hit of the 3D view stands for in a field of objects. */
export type ObjectsTaken = 'object' | 'body';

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
      case 'objects':
        values[parameter.id] = [];
        break;
      case 'sections':
        values[parameter.id] = Array.from({ length: parameter.min }, () => []);
        break;
      case 'point':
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

/** Whether an entry of a list value is a name of an object of the model. */
function isName(entry: unknown): entry is NameId {
  return typeof entry === 'number';
}

/** Whether an entry of a list value is an element of the cage. */
function isElement(entry: unknown): entry is Revived<SubdElement> {
  return typeof entry === 'object' && entry !== null && 'kind' in entry && 'number' in entry && 'image' in entry;
}

/** Whether an entry of a list value is a list of names. */
function isNames(entry: unknown): entry is readonly NameId[] {
  return Array.isArray(entry) && entry.every(isName);
}

/**
 * The names a value holds.
 *
 * # Preconditions
 * The value `id` is a list of names (a bug of the tool otherwise: this throws).
 */
export function namesOf(values: Values, id: string): readonly NameId[] {
  const value = values[id];
  if (!Array.isArray(value) || !value.every(isName)) {
    throw new Error(`the value ${id} of the tool is not a list of names`);
  }
  return value;
}

/**
 * The lists of names a value holds.
 *
 * # Preconditions
 * The value `id` is a list of lists of names.
 */
export function sectionsOf(values: Values, id: string): readonly (readonly NameId[])[] {
  const value = values[id];
  if (!Array.isArray(value) || !value.every(isNames)) {
    throw new Error(`the value ${id} of the tool is not a list of lists of names`);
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
  if (!Array.isArray(value) || !value.every(isElement)) {
    throw new Error(`the value ${id} of the tool is not a list of elements`);
  }
  return value;
}
