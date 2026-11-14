// Files, pages and questions in a browser: a file input to open, a download to save, a new tab for a page, the
// browser's confirmation dialog, the clipboard.
import type { UiEnvironment } from './commands/command';

/**
 * The environment of a browser page.
 *
 * # Preconditions
 * Runs in a browser with a document.
 */
export function browserEnvironment(accept: string): UiEnvironment {
  return {
    openFile() {
      return new Promise((resolve) => {
        const input = document.createElement('input');
        input.type = 'file';
        input.accept = accept;
        input.addEventListener('change', () => {
          const file = input.files?.[0];
          if (!file) {
            resolve({ kind: 'cancelled' });
            return;
          }
          file.text().then(
            (content) => resolve({ kind: 'read', name: file.name, content }),
            () => resolve({ kind: 'unreadable' }),
          );
        });
        input.addEventListener('cancel', () => resolve({ kind: 'cancelled' }));
        input.click();
      });
    },
    saveFile(content, fileName) {
      const url = URL.createObjectURL(new Blob([content], { type: 'application/octet-stream' }));
      const link = document.createElement('a');
      link.href = url;
      link.download = fileName;
      link.click();
      URL.revokeObjectURL(url);
    },
    openPage(url) {
      window.open(url, '_blank', 'noopener');
    },
    confirm: (question) => window.confirm(question),
    copyText: (text) =>
      navigator.clipboard.writeText(text).then(
        () => true,
        // Refused, e.g. without the user's permission or outside a secure page.
        () => false,
      ),
  };
}
