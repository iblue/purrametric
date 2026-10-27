// Files and questions in a browser: a file input to open, a download to save, the browser's confirmation dialog.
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
            (content) => resolve({ kind: 'read', content }),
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
    confirm: (question) => window.confirm(question),
  };
}
