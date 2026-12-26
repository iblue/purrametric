// The keys of a page of the settings: what the keys do that confirm and cancel it, wherever the focus is in it.
import { type KeyboardEvent, type ReactNode, useEffect, useRef } from 'react';

import { ENTER_KEY, ESCAPE_KEY } from '../commands/command';

/** Properties of the frame that hears the keys of a page. */
export interface PageKeysProps {
  /** What Enter in a field does, given the element of the page. */
  readonly enter: (page: HTMLElement) => void;
  /** What Escape in a field does. */
  readonly escape: () => void;
  readonly children: ReactNode;
}

/**
 * The frame of a page that hears Enter and Escape while a field of the page has the keys; elsewhere on the page they
 * are the shortcuts of the commands (see `useKeyboard`). As the page opens it takes the focus from the button that
 * opened it, which Enter would press again, unless a field of the page has taken it. A button and a list take the keys
 * themselves, a text of several lines takes Enter, and what a method of input still composes takes both to end it.
 */
export function PageKeys({ enter, escape, children }: PageKeysProps) {
  const page = useRef<HTMLDivElement>(null);
  useEffect(() => {
    const { activeElement } = document;
    if (activeElement !== document.body && page.current?.contains(activeElement) === false) {
      page.current.focus({ preventScroll: true });
    }
  }, []);
  const keyed = (event: KeyboardEvent<HTMLElement>) => {
    if (event.defaultPrevented || event.nativeEvent.isComposing || event.repeat) {
      return;
    }
    const line = event.target instanceof HTMLInputElement;
    if (event.key === ESCAPE_KEY && (line || event.target instanceof HTMLTextAreaElement)) {
      event.preventDefault();
      escape();
    } else if (event.key === ENTER_KEY && line) {
      event.preventDefault();
      enter(event.currentTarget);
    }
  };
  return (
    <div ref={page} className="pm-keyed" tabIndex={-1} onKeyDown={keyed}>
      {children}
    </div>
  );
}
