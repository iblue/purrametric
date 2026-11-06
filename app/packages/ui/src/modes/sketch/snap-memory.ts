// What the pointer rested on while drawing: the points new positions align with and the lines new lines run parallel or
// perpendicular to. Only what the pointer rested on, or every point of a large sketch would pull at the pointer, and
// the user would never know why.
import type { NameId } from '@purrametric/protocol';
import type { SketchPosition } from '@purrametric/store';

import type { Planar } from './planar';

/**
 * How long the pointer must rest on an object for it to be remembered, in milliseconds: longer than crossing it on the
 * way somewhere, shorter than a pause a user notices.
 */
export const REST_MS = 250;

/** How many points are remembered: more alignment lines than this at once cannot be told apart on the screen. */
export const REMEMBERED_POINTS = 3;

/** How many lines are remembered: each adds two directions, so fewer than points. */
export const REMEMBERED_LINES = 2;

/** A remembered point, with its position when it was remembered for what the sketch does not hold. */
export interface RememberedPoint {
  readonly name: NameId;
  readonly position: SketchPosition;
}

/** A remembered line, with its unit direction when it was remembered for what the sketch does not hold. */
export interface RememberedLine {
  readonly name: NameId;
  readonly direction: Planar;
}

/** What the pointer is over. */
export type Rested = ({ readonly kind: 'point' } & RememberedPoint) | ({ readonly kind: 'line' } & RememberedLine);

/** The memory: the newest first, and what the pointer is resting on since when. */
export interface SnapMemory {
  readonly points: readonly RememberedPoint[];
  readonly lines: readonly RememberedLine[];
  readonly resting: { readonly name: NameId; readonly since: number } | null;
}

/** Nothing remembered. */
export const EMPTY_MEMORY: SnapMemory = { points: [], lines: [], resting: null };

/** `item` in front of the others without its older entry, at most `limit` long. */
function moved<T extends { readonly name: NameId }>(items: readonly T[], item: T, limit: number): readonly T[] {
  return [item, ...items.filter((other) => other.name !== item.name)].slice(0, limit);
}

/**
 * The memory after the pointer moved at the time `now`, over `over` or nothing: what it rested on long enough is
 * remembered.
 *
 * # Preconditions
 * `now` does not run backwards.
 *
 * # Cost
 * O(1): the lists are short.
 */
export function remember(memory: SnapMemory, over: Rested | null, now: number): SnapMemory {
  if (!over) {
    return memory.resting ? { ...memory, resting: null } : memory;
  }
  if (memory.resting?.name !== over.name) {
    return { ...memory, resting: { name: over.name, since: now } };
  }
  if (now - memory.resting.since < REST_MS) {
    return memory;
  }
  return over.kind === 'point'
    ? {
        ...memory,
        points: moved(memory.points, { name: over.name, position: over.position }, REMEMBERED_POINTS),
      }
    : {
        ...memory,
        lines: moved(memory.lines, { name: over.name, direction: over.direction }, REMEMBERED_LINES),
      };
}
