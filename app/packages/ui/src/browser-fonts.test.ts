import { describe, expect, it } from 'vitest';

import { browserFonts, BUNDLED_FONTS, fontOfFile } from './browser-fonts';

/** A browser that has no IndexedDB. */
function noDatabase(): IDBFactory {
  throw new Error('no IndexedDB');
}

describe('browserFonts', () => {
  it('fetches the fonts served with the application, in their order', async () => {
    const asked: string[] = [];
    const library = browserFonts((path) => {
      asked.push(path);
      return Promise.resolve(new Response(new Uint8Array([102, 111])));
    }, noDatabase);
    const fonts = await library.list();
    expect(asked).toEqual(BUNDLED_FONTS.map(({ name }) => `/fonts/${name}`));
    expect(fonts).toEqual(BUNDLED_FONTS.map(({ name, label }) => ({ name, label, data: 'Zm8=' })));
  });

  it('leaves out a font that is not served or does not arrive', async () => {
    const library = browserFonts((path) => {
      if (path.endsWith('OpenSans-Bold.ttf')) {
        return Promise.resolve(new Response('', { status: 404 }));
      }
      return path.endsWith('OpenSans-Regular.ttf')
        ? Promise.resolve(new Response(new Uint8Array([102])))
        : Promise.reject(new Error('offline'));
    }, noDatabase);
    expect((await library.list()).map(({ name }) => name)).toEqual(['OpenSans-Regular.ttf']);
  });

  it('says that a font cannot be kept without a database', async () => {
    const library = browserFonts(() => Promise.reject(new Error('offline')), noDatabase);
    expect(await library.keep({ name: 'A.ttf', label: 'A', data: '' })).toBe(false);
  });
});

describe('fontOfFile', () => {
  it('names a font as its file, and shows it without the extension', () => {
    const bytes = new TextEncoder().encode('foo');
    expect(fontOfFile('My Font.TTF', bytes)).toEqual({ name: 'My Font.TTF', label: 'My Font', data: 'Zm9v' });
  });
});
