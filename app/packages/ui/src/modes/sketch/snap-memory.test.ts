import { describe, expect, it } from 'vitest';

import { EMPTY_MEMORY, remember, REMEMBERED_LINES, REMEMBERED_POINTS, REST_MS, type Rested } from './snap-memory';

const point = (name: number): Rested => ({ kind: 'point', name, position: [name, 0, 0] });
const line = (name: number): Rested => ({ kind: 'line', name, direction: [1, 0] });

/** The memory after the pointer rested on each object in turn. */
function rested(objects: readonly Rested[]) {
  let memory = EMPTY_MEMORY;
  let now = 0;
  for (const object of objects) {
    memory = remember(memory, object, now);
    now += REST_MS;
    memory = remember(memory, object, now);
    now += 1;
  }
  return memory;
}

describe('remember', () => {
  it('remembers nothing the pointer only crosses', () => {
    let memory = remember(EMPTY_MEMORY, point(1), 0);
    memory = remember(memory, point(1), REST_MS - 1);
    expect(memory.points).toEqual([]);
    expect(remember(memory, point(2), REST_MS).points).toEqual([]);
  });

  it('remembers a point the pointer rests on', () => {
    expect(rested([point(1)]).points).toEqual([{ name: 1, position: [1, 0, 0] }]);
  });

  it('starts over when the pointer left in between', () => {
    let memory = remember(EMPTY_MEMORY, point(1), 0);
    memory = remember(memory, null, 1);
    expect(memory.resting).toBeNull();
    expect(remember(memory, point(1), REST_MS).points).toEqual([]);
  });

  it('keeps the newest points, each once', () => {
    const names = Array.from({ length: REMEMBERED_POINTS + 1 }, (_, i) => i + 1);
    const memory = rested([...names.map(point), point(names[names.length - 1] ?? 0)]);
    expect(memory.points).toHaveLength(REMEMBERED_POINTS);
    expect(memory.points[0]?.name).toBe(REMEMBERED_POINTS + 1);
    expect(new Set(memory.points.map((p) => p.name)).size).toBe(REMEMBERED_POINTS);
  });

  it('keeps lines apart from points', () => {
    const names = Array.from({ length: REMEMBERED_LINES + 1 }, (_, i) => i + 1);
    const memory = rested(names.map(line));
    expect(memory.lines).toHaveLength(REMEMBERED_LINES);
    expect(memory.points).toEqual([]);
  });
});
