import { describe, expect, it } from 'vitest';

import {
  EMPTY_MEMORY,
  remember,
  REMEMBERED_LINES,
  REMEMBERED_POINTS,
  type SnapMemory,
  type Touched,
} from './snap-memory';

const point = (name: number, turn = 0): Touched => ({ kind: 'point', name, turn, position: [name, 0, 0] });
const line = (name: number, turn = 0): Touched => ({ kind: 'line', name, turn, direction: [1, 0] });

/** The memory after the pointer touched each object in turn. */
function touched(objects: readonly Touched[]): SnapMemory {
  return objects.reduce(remember, EMPTY_MEMORY);
}

describe('remember', () => {
  it('remembers a point as soon as the pointer touches it', () => {
    expect(touched([point(1)]).points).toEqual([{ name: 1, turn: 0, position: [1, 0, 0] }]);
  });

  it('keeps what it remembers when the pointer moves on over nothing', () => {
    const memory = touched([point(1)]);
    expect(remember(memory, null)).toBe(memory);
  });

  it('keeps the newest points, each once', () => {
    const names = Array.from({ length: REMEMBERED_POINTS + 1 }, (_, i) => i + 1);
    const memory = touched([...names.map((name) => point(name)), point(names.at(-1) ?? 0)]);
    expect(memory.points).toHaveLength(REMEMBERED_POINTS);
    expect(memory.points[0]?.name).toBe(REMEMBERED_POINTS + 1);
    expect(new Set(memory.points.map((p) => p.name)).size).toBe(REMEMBERED_POINTS);
  });

  it('remembers a point and a line on each turn they were touched on, the newest first', () => {
    const memory = touched([point(1, 0), point(1, 1), point(1, 0), line(2, -1), line(2, -1)]);
    expect(memory.points).toEqual([
      { name: 1, turn: 0, position: [1, 0, 0] },
      { name: 1, turn: 1, position: [1, 0, 0] },
    ]);
    expect(memory.lines).toEqual([{ name: 2, turn: -1, direction: [1, 0] }]);
  });

  it('keeps lines apart from points', () => {
    const names = Array.from({ length: REMEMBERED_LINES + 1 }, (_, i) => i + 1);
    const memory = touched(names.map((name) => line(name)));
    expect(memory.lines).toHaveLength(REMEMBERED_LINES);
    expect(memory.points).toEqual([]);
  });
});
