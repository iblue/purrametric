// Files, pages and questions in a browser: a file input to open, a download to save, a new tab for a page, the
// browser's confirmation dialog, the clipboard, its frames, whether the user asked the system to reduce motion or to be
// dark, and the pixels of the screen the page is on.
import type { Motion, Theme } from '@purrametric/viewer/api';

import type { UiEnvironment } from './commands/command';

/** The extension of the font files the kernel reads: TrueType. */
const FONT_FILE_EXTENSION = '.ttf';

/** The largest font file the kernel takes, in bytes. */
const MAX_FONT_BYTES = 32 * 1024 * 1024;

/** The media query that holds while the user asked the system to reduce motion. */
const REDUCED_MOTION_QUERY = '(prefers-reduced-motion: reduce)';

/** The motion a state of the reduced-motion query asks for. */
function motionOf(reduced: boolean): Motion {
  return reduced ? 'reduced' : 'full';
}

/** The media query that holds while the user set the system to dark. */
const DARK_QUERY = '(prefers-color-scheme: dark)';

/** The theme a state of the dark query asks for. */
function themeOf(dark: boolean): Theme {
  return dark ? 'dark' : 'light';
}

/**
 * Calls `listener` with what the media query `query` asks for (`valueOf` its state) whenever that changes, until the
 * returned function is called.
 */
function onQueryChange<T>(query: string, valueOf: (holds: boolean) => T, listener: (value: T) => void): () => void {
  const list = window.matchMedia(query);
  const changed = (event: MediaQueryListEvent) => listener(valueOf(event.matches));
  list.addEventListener('change', changed);
  return () => list.removeEventListener('change', changed);
}

/**
 * The query that holds while the screen shows as many pixels per pixel of the page as now. It ends to hold when that
 * changes; the change after needs a query of its own.
 */
function pixelRatioQuery(): MediaQueryList {
  return window.matchMedia(`(resolution: ${window.devicePixelRatio}dppx)`);
}

/** Lets the user choose a file with an extension; none if they cancelled. */
function chosenFile(accept: string): Promise<File | null> {
  return new Promise((resolve) => {
    const input = document.createElement('input');
    input.type = 'file';
    input.accept = accept;
    input.addEventListener('change', () => resolve(input.files?.[0] ?? null));
    input.addEventListener('cancel', () => resolve(null));
    input.click();
  });
}

/**
 * The environment of a browser page.
 *
 * # Preconditions
 * Runs in a browser with a document.
 */
export function browserEnvironment(): UiEnvironment {
  return {
    async openFile(accept) {
      const file = await chosenFile(accept);
      if (file === null) {
        return { kind: 'cancelled' };
      }
      return file.text().then(
        (content) => ({ kind: 'read', name: file.name, content }),
        () => ({ kind: 'unreadable' }),
      );
    },
    async openFont() {
      const file = await chosenFile(FONT_FILE_EXTENSION);
      if (file === null) {
        return { kind: 'cancelled' };
      }
      if (file.size > MAX_FONT_BYTES) {
        return { kind: 'tooLarge' };
      }
      return file.arrayBuffer().then(
        (buffer) => ({ kind: 'read', name: file.name, bytes: new Uint8Array(buffer) }),
        () => ({ kind: 'unreadable' }),
      );
    },
    saveFile(content, fileName) {
      const url = URL.createObjectURL(new Blob([content], { type: 'application/octet-stream' }));
      const link = document.createElement('a');
      link.href = url;
      link.download = fileName;
      link.click();
      URL.revokeObjectURL(url);
      // The browser takes the download from here; whether the user keeps it, the page does not learn.
      return Promise.resolve('saved');
    },
    openPage(url) {
      window.open(url, '_blank', 'noopener');
    },
    confirm: (question) => window.confirm(question),
    copyText: (text) =>
      // Called inside the promise, so that a page outside a secure context, where the browser offers no
      // `navigator.clipboard`, ends in the rejection as well instead of throwing.
      Promise.resolve()
        .then(() => navigator.clipboard.writeText(text))
        .then(
          () => true,
          // Refused, e.g. without the user's permission or outside a secure page.
          () => false,
        ),
    nextFrame(callback) {
      const request = requestAnimationFrame(callback);
      return () => cancelAnimationFrame(request);
    },
    motion: () => motionOf(window.matchMedia(REDUCED_MOTION_QUERY).matches),
    onMotionChange: (listener) => onQueryChange(REDUCED_MOTION_QUERY, motionOf, listener),
    systemTheme: () => themeOf(window.matchMedia(DARK_QUERY).matches),
    onSystemThemeChange: (listener) => onQueryChange(DARK_QUERY, themeOf, listener),
    onPixelRatioChange(listener) {
      let query = pixelRatioQuery();
      const changed = () => {
        query.removeEventListener('change', changed);
        query = pixelRatioQuery();
        query.addEventListener('change', changed);
        listener();
      };
      query.addEventListener('change', changed);
      return () => query.removeEventListener('change', changed);
    },
  };
}
