import { describe, expect, it } from 'vitest';

import { memoryLibrary, newestFirst } from './part-library';

describe('newestFirst', () => {
  it('orders by the time stored, the newest first, and the same time by name', () => {
    const entries = [
      { name: 'b', saved: 1 },
      { name: 'c', saved: 3 },
      { name: 'a', saved: 1 },
    ];
    expect(newestFirst(entries)).toEqual([
      { name: 'c', saved: 3 },
      { name: 'a', saved: 1 },
      { name: 'b', saved: 1 },
    ]);
    expect(entries[0]).toEqual({ name: 'b', saved: 1 });
  });
});

describe('memoryLibrary', () => {
  it('stores parts by name with the time, and loads them again', async () => {
    let time = 7;
    const library = memoryLibrary(() => time);
    expect(await library.list()).toEqual([]);
    expect(await library.store('Bracket', 'bracket', false)).toBe('stored');
    time = 9;
    expect(await library.store('Gear', 'gear', false)).toBe('stored');
    expect(await library.list()).toEqual([
      { name: 'Gear', saved: 9 },
      { name: 'Bracket', saved: 7 },
    ]);
    expect(await library.load('Bracket')).toBe('bracket');
    expect(await library.load('Missing')).toBeNull();
  });

  it('replaces a part of the name only when asked to', async () => {
    const library = memoryLibrary(() => 0);
    await library.store('Bracket', 'old', false);
    expect(await library.store('Bracket', 'new', false)).toBe('taken');
    expect(await library.load('Bracket')).toBe('old');
    expect(await library.store('Bracket', 'new', true)).toBe('stored');
    expect(await library.load('Bracket')).toBe('new');
  });

  it('renames an entry with its content and time, and replaces another only when asked to', async () => {
    let time = 1;
    const library = memoryLibrary(() => time);
    await library.store('Bracket', 'bracket', false);
    time = 2;
    await library.store('Gear', 'gear', false);
    expect(await library.rename('Bracket', 'Gear', false)).toBe('taken');
    expect(await library.load('Bracket')).toBe('bracket');
    expect(await library.rename('Bracket', 'Gear', true)).toBe('renamed');
    expect(await library.list()).toEqual([{ name: 'Gear', saved: 1 }]);
    expect(await library.load('Gear')).toBe('bracket');
    expect(await library.rename('Bracket', 'Other', false)).toBe('missing');
  });

  it('removes an entry, and removing none succeeds', async () => {
    const library = memoryLibrary(() => 0);
    await library.store('Bracket', 'bracket', false);
    expect(await library.remove('Bracket')).toBe(true);
    expect(await library.remove('Bracket')).toBe(true);
    expect(await library.list()).toEqual([]);
  });
});
