// @vitest-environment jsdom
import { describe, expect, it } from 'vitest';

import {
  type DesktopInvoke,
  desktopEnvironment,
  FILE_NAME_HEADER,
  OPEN_PAGE_COMMAND,
  SAVE_COMMAND,
} from './desktop-environment';

/** A call of a command as the double recorded it. */
interface Call {
  readonly command: string;
  readonly args: Uint8Array<ArrayBuffer> | Record<string, unknown>;
  readonly headers: Record<string, string> | undefined;
}

/** An `invoke` that records its calls and answers each by `answer`. */
function recording(answer: () => Promise<unknown>): { invoke: DesktopInvoke; calls: Call[] } {
  const calls: Call[] = [];
  const invoke: DesktopInvoke = (command, args, options) => {
    calls.push({ command, args, headers: options?.headers });
    return answer();
  };
  return { invoke, calls };
}

describe('desktopEnvironment', () => {
  it('saves text as its UTF-8 bytes under the name, percent-encoded', async () => {
    const { invoke, calls } = recording(() => Promise.resolve(true));
    expect(await desktopEnvironment(invoke).saveFile('Maß', 'Größe 1.step')).toBe('saved');
    expect(calls).toEqual([
      {
        command: SAVE_COMMAND,
        args: new TextEncoder().encode('Maß'),
        headers: { [FILE_NAME_HEADER]: 'Gr%C3%B6%C3%9Fe%201.step' },
      },
    ]);
  });

  it('saves bytes as they are', async () => {
    const { invoke, calls } = recording(() => Promise.resolve(true));
    const bytes = new Uint8Array([1, 2, 3]);
    await desktopEnvironment(invoke).saveFile(bytes, 'part.stl');
    expect(calls[0]?.args).toBe(bytes);
  });

  it('tells a cancelled dialog and a file that could not be written apart', async () => {
    expect(await desktopEnvironment(recording(() => Promise.resolve(false)).invoke).saveFile('a', 'a.txt')).toBe(
      'cancelled',
    );
    expect(
      await desktopEnvironment(recording(() => Promise.reject(new Error('denied'))).invoke).saveFile('a', 'a.txt'),
    ).toBe('unwritable');
  });

  it('opens a page by its absolute address, a path relative to the page', () => {
    const { invoke, calls } = recording(() => Promise.resolve(null));
    const environment = desktopEnvironment(invoke);
    environment.openPage('https://example.org/a');
    environment.openPage('/docs/');
    expect(calls.map((call) => [call.command, call.args])).toEqual([
      [OPEN_PAGE_COMMAND, { url: 'https://example.org/a' }],
      [OPEN_PAGE_COMMAND, { url: new URL('/docs/', window.location.href).href }],
    ]);
  });
});
