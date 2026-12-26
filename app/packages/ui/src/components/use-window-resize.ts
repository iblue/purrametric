// What follows the size of the window while it is shown, e.g. a menu placed inside it.
import { useEffect, useRef } from 'react';

/** Calls `resized`, as last rendered, whenever the window changes its size while the component is on the page. */
export function useWindowResize(resized: () => void): void {
  const latest = useRef(resized);
  useEffect(() => {
    latest.current = resized;
  });
  useEffect(() => {
    const listener = () => latest.current();
    window.addEventListener('resize', listener);
    return () => window.removeEventListener('resize', listener);
  }, []);
}
