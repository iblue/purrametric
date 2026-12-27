// @vitest-environment jsdom
import { afterEach, describe, expect, it, vi } from 'vitest';

import { browserEnvironment } from './browser-environment';

afterEach(() => {
  vi.restoreAllMocks();
});

/** Lets the next file input the page clicks choose `chosen` (a file, or what of one is read), or be cancelled. */
function choose(chosen: Partial<File> | 'cancel'): void {
  vi.spyOn(HTMLInputElement.prototype, 'click').mockImplementation(function (this: HTMLInputElement) {
    if (chosen === 'cancel') {
      this.dispatchEvent(new Event('cancel'));
      return;
    }
    Object.defineProperty(this, 'files', { value: [chosen] });
    this.dispatchEvent(new Event('change'));
  });
}

/**
 * Gives the page the media query `media`, which holds as `holds` says, and returns what changes it as the user does in
 * the settings of the system.
 */
function systemQuery(media: string, holds: boolean): (holds: boolean) => void {
  const listeners = new Set<(event: MediaQueryListEvent) => void>();
  const query = {
    matches: holds,
    addEventListener: (_type: 'change', listener: (event: MediaQueryListEvent) => void) => listeners.add(listener),
    removeEventListener: (_type: 'change', listener: (event: MediaQueryListEvent) => void) =>
      listeners.delete(listener),
  };
  vi.stubGlobal('matchMedia', (asked: string) => {
    expect(asked).toBe(media);
    return query;
  });
  return (now) => {
    query.matches = now;
    for (const listener of listeners) {
      // The listeners read only `matches` of the event.
      // oxlint-disable-next-line typescript/no-unsafe-type-assertion
      listener({ matches: now } as MediaQueryListEvent);
    }
  };
}

describe('browserEnvironment', () => {
  it('asks for the motion the user set in the system, and tells its changes until told to stop', () => {
    const change = systemQuery('(prefers-reduced-motion: reduce)', true);
    const environment = browserEnvironment();
    expect(environment.motion()).toBe('reduced');
    const told: string[] = [];
    const stop = environment.onMotionChange((motion) => told.push(motion));
    change(false);
    expect(environment.motion()).toBe('full');
    change(true);
    stop();
    change(false);
    expect(told).toEqual(['full', 'reduced']);
    vi.unstubAllGlobals();
  });

  it('asks for the theme the user set in the system, and tells its changes until told to stop', () => {
    const change = systemQuery('(prefers-color-scheme: dark)', true);
    const environment = browserEnvironment();
    expect(environment.systemTheme()).toBe('dark');
    const told: string[] = [];
    const stop = environment.onSystemThemeChange((theme) => told.push(theme));
    change(false);
    expect(environment.systemTheme()).toBe('light');
    change(true);
    stop();
    change(false);
    expect(told).toEqual(['light', 'dark']);
    vi.unstubAllGlobals();
  });

  it('tells every change of the pixels of the screen, until told to stop', () => {
    const listeners = new Map<string, Set<() => void>>();
    vi.stubGlobal('matchMedia', (asked: string) => ({
      addEventListener: (_type: 'change', listener: () => void) =>
        listeners.set(asked, (listeners.get(asked) ?? new Set()).add(listener)),
      removeEventListener: (_type: 'change', listener: () => void) => listeners.get(asked)?.delete(listener),
    }));
    const moveTo = (ratio: number) => {
      const before = window.devicePixelRatio;
      vi.stubGlobal('devicePixelRatio', ratio);
      // The query for the ratio before no longer holds, which its listeners are told.
      for (const listener of listeners.get(`(resolution: ${before}dppx)`) ?? []) {
        listener();
      }
    };
    vi.stubGlobal('devicePixelRatio', 1);
    const told = vi.fn<() => void>();
    const stop = browserEnvironment().onPixelRatioChange(told);
    moveTo(2);
    moveTo(1.5);
    expect(told).toHaveBeenCalledTimes(2);
    stop();
    moveTo(1);
    expect(told).toHaveBeenCalledTimes(2);
    expect([...listeners.values()].every((waiting) => waiting.size === 0)).toBe(true);
    vi.unstubAllGlobals();
  });

  it('opens a page in a new tab that cannot reach the app', () => {
    const open = vi.spyOn(window, 'open').mockImplementation(() => null);
    browserEnvironment().openPage('/debug/docs/');
    expect(open).toHaveBeenCalledWith('/debug/docs/', '_blank', 'noopener');
  });

  it('reads the file the user chooses, with its name, offering the extensions asked for', async () => {
    const offered: string[] = [];
    vi.spyOn(HTMLInputElement.prototype, 'click').mockImplementation(function (this: HTMLInputElement) {
      offered.push(this.accept);
      Object.defineProperty(this, 'files', { value: [new File(['the part'], 'a.step')] });
      this.dispatchEvent(new Event('change'));
    });
    await expect(browserEnvironment().openFile('.step,.stp')).resolves.toEqual({
      kind: 'read',
      name: 'a.step',
      content: 'the part',
    });
    expect(offered).toEqual(['.step,.stp']);
    vi.restoreAllMocks();
    choose(new File(['the part'], 'a.purr'));
    await expect(browserEnvironment().openFile('.purr')).resolves.toEqual({
      kind: 'read',
      name: 'a.purr',
      content: 'the part',
    });
  });

  it('tells a cancelled choice from a file that cannot be read', async () => {
    choose('cancel');
    await expect(browserEnvironment().openFile('.purr')).resolves.toEqual({ kind: 'cancelled' });
    vi.restoreAllMocks();
    choose({ name: 'a.purr', text: () => Promise.reject(new Error('the file was removed')) });
    await expect(browserEnvironment().openFile('.purr')).resolves.toEqual({ kind: 'unreadable' });
  });

  it('reads the font the user chooses, with its name, and none that is too large for the kernel', async () => {
    const font = { name: 'A.ttf', size: 3, arrayBuffer: () => Promise.resolve(new Uint8Array([1, 2, 3]).buffer) };
    choose(font);
    const read = { kind: 'read', name: 'A.ttf', bytes: new Uint8Array([1, 2, 3]) };
    await expect(browserEnvironment().openFont()).resolves.toEqual(read);
    vi.restoreAllMocks();
    choose({ ...font, size: 32 * 1024 * 1024 + 1 });
    await expect(browserEnvironment().openFont()).resolves.toEqual({ kind: 'tooLarge' });
    vi.restoreAllMocks();
    choose({ ...font, arrayBuffer: () => Promise.reject(new Error('the file was removed')) });
    await expect(browserEnvironment().openFont()).resolves.toEqual({ kind: 'unreadable' });
    vi.restoreAllMocks();
    choose('cancel');
    await expect(browserEnvironment().openFont()).resolves.toEqual({ kind: 'cancelled' });
  });

  it('offers content as a download under its name, which counts as saved', async () => {
    const urls = { created: '', revoked: '' };
    Object.assign(URL, {
      createObjectURL: () => (urls.created = 'blob:part'),
      revokeObjectURL: (url: string) => (urls.revoked = url),
    });
    const downloads: string[] = [];
    vi.spyOn(HTMLAnchorElement.prototype, 'click').mockImplementation(function (this: HTMLAnchorElement) {
      downloads.push(`${this.download} ${this.href}`);
    });
    expect(await browserEnvironment().saveFile('the part', 'Part.purr')).toBe('saved');
    expect(downloads).toEqual(['Part.purr blob:part']);
    expect(urls.revoked).toBe('blob:part');
  });

  it('offers bytes as a download as they are', async () => {
    const blobs: Blob[] = [];
    Object.assign(URL, {
      createObjectURL: (blob: Blob) => {
        blobs.push(blob);
        return 'blob:file';
      },
      revokeObjectURL: () => undefined,
    });
    vi.spyOn(HTMLAnchorElement.prototype, 'click').mockImplementation(() => undefined);
    await browserEnvironment().saveFile(new Uint8Array([0, 1, 254, 255]), 'Part.stl');
    const contents = await Promise.all(blobs.map(async (blob) => Array.from(new Uint8Array(await blob.arrayBuffer()))));
    expect(contents).toEqual([[0, 1, 254, 255]]);
  });

  it('asks the browser to confirm', () => {
    vi.spyOn(window, 'confirm').mockReturnValue(true);
    expect(browserEnvironment().confirm('Sure?')).toBe(true);
    expect(window.confirm).toHaveBeenCalledWith('Sure?');
  });
});
