import { describe, expect, it } from 'vitest';

import { defaultKind, transportKind } from './transport';

describe('transportKind', () => {
  it('takes the kernel the query string names', () => {
    expect(transportKind('?debug=1&kernel=http', 'worker')).toBe('http');
    expect(transportKind('?kernel=worker', 'http')).toBe('worker');
  });

  it('takes the fallback where the query string names no kernel it knows', () => {
    expect(transportKind('', 'worker')).toBe('worker');
    expect(transportKind('', 'http')).toBe('http');
    expect(transportKind('?kernel=wasm', 'http')).toBe('http');
  });
});

describe('defaultKind', () => {
  it('is the native kernel where the development server was started for it, else WebAssembly', () => {
    expect(defaultKind('http')).toBe('http');
    expect(defaultKind(undefined)).toBe('worker');
    expect(defaultKind('')).toBe('worker');
  });
});
