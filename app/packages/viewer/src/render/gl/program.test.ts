import { describe, expect, it } from 'vitest';

import { ViewerBug } from '../../bug';
import { fakeGl } from '../../testing/fake-gl';
import { ProgramCache, ProgramVariants } from './program';

const SOURCE = { vertex: 'vertex', fragment: 'fragment', uniforms: ['uA', 'uB'] as const };

/** The status queries among the calls of a fake context. */
function statusQueries(calls: readonly string[]): string[] {
  return calls.filter((name) => name === 'getProgramParameter' || name === 'getShaderParameter');
}

describe('ProgramCache', () => {
  it('asks for no status where a program is requested, nor in the frame that follows at once', () => {
    const fake = fakeGl({ parallel: true, complete: () => true });
    const cache = new ProgramCache(fake.gl);
    const request = cache.request(SOURCE);
    expect(statusQueries(fake.calls)).toEqual([]);
    cache.poll();
    expect(statusQueries(fake.calls)).toEqual([]);
    expect(request.program).toBeNull();
    expect(cache.pending).toBe(true);
  });

  it('links a program once its completion status says it is done, and looks up its uniforms', () => {
    let done = false;
    const fake = fakeGl({ parallel: true, complete: () => done });
    const cache = new ProgramCache(fake.gl);
    const request = cache.request(SOURCE);
    cache.poll();
    cache.poll();
    expect(request.program).toBeNull();
    expect(cache.pending).toBe(true);
    // Still being compiled: the link status, which would wait, is not asked for.
    expect(fake.calls.filter((name) => name === 'getProgramParameter')).toHaveLength(1);
    done = true;
    cache.poll();
    expect(request.program).not.toBeNull();
    expect(Object.keys(request.program?.uniforms ?? {})).toEqual(['uA', 'uB']);
    expect(cache.pending).toBe(false);
  });

  it('without the extension asks for the link status a frame after the request', () => {
    const fake = fakeGl({ parallel: false, complete: () => false });
    const cache = new ProgramCache(fake.gl);
    const request = cache.request(SOURCE);
    cache.poll();
    expect(statusQueries(fake.calls)).toEqual([]);
    cache.poll();
    expect(statusQueries(fake.calls)).toEqual(['getProgramParameter']);
    expect(request.program).not.toBeNull();
  });

  it('defers a program requested during a frame to the frame after the next', () => {
    const fake = fakeGl({ parallel: true, complete: () => true });
    const cache = new ProgramCache(fake.gl);
    cache.poll();
    const request = cache.request(SOURCE);
    cache.poll();
    expect(request.program).toBeNull();
    cache.poll();
    expect(request.program).not.toBeNull();
  });

  it('reports a delivery only of a program a frame asked for while it was being compiled', () => {
    const fake = fakeGl({ parallel: true, complete: () => true });
    const cache = new ProgramCache(fake.gl);
    const asked = cache.request(SOURCE);
    const unasked = cache.request({ ...SOURCE, fragment: 'other' });
    expect(asked.program).toBeNull();
    expect(cache.poll()).toBe(false);
    // Both are linked now, but only the first was asked for.
    expect(cache.poll()).toBe(true);
    expect(asked.program).not.toBeNull();
    expect(unasked.program).not.toBeNull();
    // Nothing is delivered twice.
    expect(cache.poll()).toBe(false);
  });

  it('reports nothing for a program nobody asked for, whenever it is linked', () => {
    const fake = fakeGl({ parallel: true, complete: () => true });
    const cache = new ProgramCache(fake.gl);
    cache.request(SOURCE);
    expect(cache.poll()).toBe(false);
    expect(cache.poll()).toBe(false);
    expect(cache.pending).toBe(false);
  });

  it('reports a program that does not link as a bug, with the logs', () => {
    const fake = fakeGl({ parallel: true, complete: () => true, links: () => false });
    const cache = new ProgramCache(fake.gl);
    cache.request(SOURCE);
    cache.poll();
    expect(() => {
      cache.poll();
    }).toThrow(ViewerBug);
  });

  it('forgets a released request and releases every program when disposed', () => {
    const fake = fakeGl({ parallel: true, complete: () => false });
    const cache = new ProgramCache(fake.gl);
    const first = cache.request(SOURCE);
    cache.request(SOURCE);
    cache.release(first);
    expect(fake.calls.filter((name) => name === 'deleteProgram')).toHaveLength(1);
    cache.dispose();
    expect(fake.calls.filter((name) => name === 'deleteProgram')).toHaveLength(2);
    expect(cache.pending).toBe(false);
  });
});

describe('ProgramVariants', () => {
  it('requests the variant of a key once, on its first use, and gives it once linked', () => {
    const fake = fakeGl({ parallel: true, complete: () => true });
    const cache = new ProgramCache(fake.gl);
    const keys: string[] = [];
    const variants = new ProgramVariants(cache, (key) => {
      keys.push(key);
      return { ...SOURCE, fragment: `fragment ${key}` };
    });
    expect(variants.variant('a')).toBeNull();
    expect(variants.variant('a')).toBeNull();
    expect(keys).toEqual(['a']);
    cache.poll();
    cache.poll();
    expect(variants.variant('a')).not.toBeNull();
    expect(variants.variant('b')).toBeNull();
    expect(keys).toEqual(['a', 'b']);
  });
});
