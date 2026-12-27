// Files and pages in the desktop app: a file is saved through the system's dialog and a page opens in the system's
// browser, both by commands of the app's process. Everything else the app's webview does as a browser does: a file is
// opened through a file input, which the webview shows as the system's dialog to open a file; questions, the
// clipboard, frames, the motion and the theme of the system are the browser's.
import { browserEnvironment } from './browser-environment';
import type { UiEnvironment } from './commands/command';

/** The command of the desktop app that lets the user save bytes as a file; resolves whether they were saved. */
export const SAVE_COMMAND = 'save_file';

/** The command of the desktop app that opens an address of the web in the system's browser. */
export const OPEN_PAGE_COMMAND = 'open_page';

/** The header of the save command with the name the file is offered under, percent-encoded (headers are ASCII). */
export const FILE_NAME_HEADER = 'X-File-Name';

/**
 * Calls a command of the desktop app's process, as the webview's IPC does (the `invoke` of the shell's API): with a
 * raw body and headers, or with arguments as JSON. Resolves with what the command returns and rejects with the error
 * it returns.
 */
export type DesktopInvoke = (
  command: string,
  args: Uint8Array<ArrayBuffer> | Record<string, unknown>,
  options?: { readonly headers: Record<string, string> },
) => Promise<unknown>;

/**
 * The environment of the desktop app's webview, whose process `invoke` calls.
 *
 * # Preconditions
 * Runs in the desktop app's webview, with a document.
 */
export function desktopEnvironment(invoke: DesktopInvoke): UiEnvironment {
  return {
    ...browserEnvironment(),
    async saveFile(content, fileName) {
      const bytes = typeof content === 'string' ? new TextEncoder().encode(content) : content;
      try {
        const saved = await invoke(SAVE_COMMAND, bytes, {
          headers: { [FILE_NAME_HEADER]: encodeURIComponent(fileName) },
        });
        return saved === true ? 'saved' : 'cancelled';
      } catch {
        return 'unwritable';
      }
    },
    openPage(url) {
      invoke(OPEN_PAGE_COMMAND, { url: new URL(url, window.location.href).href }).catch(() => {
        // An address the system cannot open opens nothing, as a page a browser blocks.
      });
    },
  };
}
