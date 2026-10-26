import { describe, expect, it } from 'vitest';

import { nameOf, objectId } from './DebugHoverCard';

const VALUE = {
  description: 'a world: 1 faces, 4 edges, 4 vertices',
  shapes: [],
  names: [
    { object: { kind: 'Face', index: 0 }, name: 'Sketch 1 · Region()' },
    { object: { kind: 'Edge', index: 16 }, name: 'Sketch 1 / Line 1' },
  ],
} as const;

describe('objectId', () => {
  it('writes an object as the kernel writes its ID', () => {
    expect(objectId({ kind: 'Edge', index: 16 })).toBe('EdgeId(16)');
    expect(objectId({ kind: 'Vertex', index: 0 })).toBe('VertexId(0)');
  });
});

describe('nameOf', () => {
  it('finds the name of an object by kind and index, and none for an object without one', () => {
    expect(nameOf(VALUE, { kind: 'Edge', index: 16 })).toBe('Sketch 1 / Line 1');
    expect(nameOf(VALUE, { kind: 'Face', index: 16 })).toBeNull();
    expect(nameOf(VALUE, { kind: 'Vertex', index: 2 })).toBeNull();
  });
});
