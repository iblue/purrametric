// What the pointer touched while drawing: the points new positions align with and the lines new lines run parallel or
// perpendicular to. Only what it touched, or every point of a large sketch would pull at the pointer, and the user would
// never know why.
import type { SketchPosition } from '@purrametric/store';

import type { Planar } from './planar';
import type { Seen } from './sketch-model';

/** How many points are remembered: more alignment lines than this at once cannot be told apart on the screen. */
export const REMEMBERED_POINTS = 3;

/** How many lines are remembered: each adds two directions, so fewer than points. */
export const REMEMBERED_LINES = 2;

/**
 * A remembered point as found on its turn (see `Seen`), with its position there when it was remembered for what the
 * sketch does not hold.
 */
export interface RememberedPoint extends Seen {
  readonly position: SketchPosition;
}

/**
 * A remembered line as found on its turn (see `Seen`), with its unit direction there when it was remembered for what
 * the sketch does not hold.
 */
export interface RememberedLine extends Seen {
  readonly direction: Planar;
}

/** What the pointer touches. */
export type Touched = ({ readonly kind: 'point' } & RememberedPoint) | ({ readonly kind: 'line' } & RememberedLine);

/** The memory: the newest first. */
export interface SnapMemory {
  readonly points: readonly RememberedPoint[];
  readonly lines: readonly RememberedLine[];
}

/** Nothing remembered. */
export const EMPTY_MEMORY: SnapMemory = { points: [], lines: [] };

/** `item` in front of the others without its older entry on the same turn, at most `limit` long. */
function moved<T extends Seen>(items: readonly T[], item: T, limit: number): readonly T[] {
  return [item, ...items.filter((other) => other.name !== item.name || other.turn !== item.turn)].slice(0, limit);
}

/**
 * The memory after the pointer moved over `over`, or over nothing.
 *
 * # Preconditions
 * None.
 *
 * # Cost
 * O(1): the lists are short.
 */
export function remember(memory: SnapMemory, over: Touched | null): SnapMemory {
  if (!over) {
    return memory;
  }
  const { name, turn } = over;
  return over.kind === 'point'
    ? { ...memory, points: moved(memory.points, { name, turn, position: over.position }, REMEMBERED_POINTS) }
    : { ...memory, lines: moved(memory.lines, { name, turn, direction: over.direction }, REMEMBERED_LINES) };
}
