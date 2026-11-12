// @vitest-environment jsdom
import { afterEach, describe, expect, it, vi } from 'vitest';

import { browserEnvironment } from './browser-environment';

afterEach(() => {
  vi.restoreAllMocks();
});

/** Lets the next file input the page clicks choose `chosen` (a file, or anything with `text`), or be cancelled. */
function choose(chosen: { readonly name: string; text(): Promise<string> } | 'cancel'): void {
  vi.spyOn(HTMLInputElement.prototype, 'click').mockImplementation(function (this: HTMLInputElement) {
    if (chosen === 'cancel') {
      this.dispatchEvent(new Event('cancel'));
      return;
    }
    Object.defineProperty(this, 'files', { value: [chosen] });
    this.dispatchEvent(new Event('change'));
  });
}

describe('browserEnvironment', () => {
  it('opens a page in a new tab that cannot reach the app', () => {
    const open = vi.spyOn(window, 'open').mockImplementation(() => null);
    browserEnvironment('.purr').openPage('/debug/docs/');
    expect(open).toHaveBeenCalledWith('/debug/docs/', '_blank', 'noopener');
  });

  it('reads the file the user chooses, with its name', async () => {
    choose(new File(['the part'], 'a.purr'));
    await expect(browserEnvironment('.purr').openFile()).resolves.toEqual({
      kind: 'read',
      name: 'a.purr',
      content: 'the part',
    });
  });

  it('tells a cancelled choice from a file that cannot be read', async () => {
    choose('cancel');
    await expect(browserEnvironment('.purr').openFile()).resolves.toEqual({ kind: 'cancelled' });
    vi.restoreAllMocks();
    choose({ name: 'a.purr', text: () => Promise.reject(new Error('the file was removed')) });
    await expect(browserEnvironment('.purr').openFile()).resolves.toEqual({ kind: 'unreadable' });
  });

  it('offers content as a download under its name', () => {
    const urls = { created: '', revoked: '' };
    Object.assign(URL, {
      createObjectURL: () => (urls.created = 'blob:part'),
      revokeObjectURL: (url: string) => (urls.revoked = url),
    });
    const downloads: string[] = [];
    vi.spyOn(HTMLAnchorElement.prototype, 'click').mockImplementation(function (this: HTMLAnchorElement) {
      downloads.push(`${this.download} ${this.href}`);
    });
    browserEnvironment('.purr').saveFile('the part', 'Part.purr');
    expect(downloads).toEqual(['Part.purr blob:part']);
    expect(urls.revoked).toBe('blob:part');
  });

  it('asks the browser to confirm', () => {
    vi.spyOn(window, 'confirm').mockReturnValue(true);
    expect(browserEnvironment('.purr').confirm('Sure?')).toBe(true);
    expect(window.confirm).toHaveBeenCalledWith('Sure?');
  });
});
