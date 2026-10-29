import { mkdir, mkdtemp, symlink, writeFile } from 'node:fs/promises';
import { tmpdir } from 'node:os';
import { join } from 'node:path';

import { describe, expect, it } from 'vitest';

import { approveRequest, saveRequest, servedPart } from './part-tests.ts';

describe('servedPart', () => {
  it('serves the parts of the tests and nothing outside of them', async () => {
    const parts = await mkdtemp(join(tmpdir(), 'pm-parts-'));
    const outside = await mkdtemp(join(tmpdir(), 'pm-outside-'));
    await mkdir(join(parts, 'extrude'));
    await writeFile(join(parts, 'extrude', 'box.part.json'), '{}');
    await writeFile(join(outside, 'secret.part.json'), '{}');
    await symlink(join(outside, 'secret.part.json'), join(parts, 'link.part.json'));
    expect(await servedPart(parts, 'extrude/box')).toBe(join(parts, 'extrude', 'box.part.json'));
    expect(await servedPart(parts, '../' + outside.split('/').pop() + '/secret')).toBeNull();
    expect(await servedPart(parts, 'link')).toBeNull();
    await expect(servedPart(parts, 'missing')).rejects.toThrow(/ENOENT/);
  });
});

describe('the bodies the pages post', () => {
  it('reads an approval and a part to keep, and nothing else', () => {
    expect(approveRequest({ tests: ['a/b'] })).toEqual({ tests: ['a/b'] });
    expect(approveRequest({ tests: ['a/b', 1] })).toBeNull();
    expect(approveRequest(null)).toBeNull();
    expect(saveRequest({ test: 'a/b', description: 'd', content: '{}' })).toEqual({
      test: 'a/b',
      description: 'd',
      content: '{}',
    });
    expect(saveRequest({ test: 'a/b', description: 'd' })).toBeNull();
  });
});
