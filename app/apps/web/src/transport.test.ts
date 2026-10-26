import { describe, expect, it } from 'vitest';

import { transportKind } from './transport';

describe('transportKind', () => {
  it('runs the kernel in a worker by default', () => {
    expect(transportKind('')).toBe('worker');
    expect(transportKind('?kernel=wasm')).toBe('worker');
  });

  it('talks to the native kernel with ?kernel=http', () => {
    expect(transportKind('?debug=1&kernel=http')).toBe('http');
  });
});
