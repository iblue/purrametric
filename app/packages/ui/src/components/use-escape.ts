// Escape for what is open on top of the frame (a menu, a dialog): while it is open, Escape closes it wherever the focus
// is, before anything else sees the key.
import { useEffect } from 'react';

/**
 * While `active`, calls `onEscape` when Escape is pressed anywhere on the page, and keeps the key from everything else:
 * it listens in the capture phase of the window, so that no field, shortcut or mode sees the key first.
 *
 * # Preconditions
 * None.
 */
export function useEscape(active: boolean, onEscape: () => void): void {
  useEffect(() => {
    if (!active) {
      return;
    }
    const keyed = (event: KeyboardEvent) => {
      if (event.key === 'Escape') {
        event.preventDefault();
        event.stopPropagation();
        onEscape();
      }
    };
    window.addEventListener('keydown', keyed, true);
    return () => window.removeEventListener('keydown', keyed, true);
  }, [active, onEscape]);
}
