// The frame of a modal dialog: the panel over a backdrop with its icon and title. While it is open the keyboard belongs
// to it: the focus moves into it, Tab stays inside, Escape closes it wherever the focus is, and no shortcut of a command
// runs (see `modalOpen`). When it closes, the focus returns to what had it before.
import { type KeyboardEvent, type ReactNode, useId, useLayoutEffect, useRef } from 'react';

import { Icon, type IconName } from '../icons';
import { useEscape } from './use-escape';

/** What Tab stops at in a panel. */
const TAB_STOPS =
  'button:not(:disabled), input:not(:disabled), select:not(:disabled), textarea:not(:disabled), a[href], ' +
  '[tabindex]:not([tabindex="-1"])';

/** Marks the control of a panel that takes the focus as the dialog opens; without one it is the first control. */
export const FIRST_FOCUS = { 'data-first-focus': true } as const;

/** Whether a modal dialog is open, which takes every key of the page. */
export function modalOpen(): boolean {
  return document.querySelector('[aria-modal="true"]') !== null;
}

/** Properties of a modal dialog. */
export interface ModalDialogProps {
  /** The class of the panel beside that of every dialog, for its size. */
  readonly className: string;
  readonly icon: IconName;
  readonly title: string;
  /** Closes the dialog. */
  readonly close: () => void;
  /** What Enter in a field and the button of the type `submit` do; a dialog without it has nothing to submit. */
  readonly submit?: () => void;
  readonly children: ReactNode;
}

/** A modal dialog, open as long as it is rendered. */
export function ModalDialog({ className, icon, title, close, submit, children }: ModalDialogProps) {
  const panel = useRef<HTMLFormElement>(null);
  const titleId = useId();
  useEscape(true, close);
  useLayoutEffect(() => {
    const own = panel.current;
    const before = document.activeElement;
    (
      own?.querySelector<HTMLElement>('[data-first-focus]') ??
      own?.querySelector<HTMLElement>(TAB_STOPS) ??
      own
    )?.focus();
    return () => {
      // Unless closing the dialog has moved the focus on, e.g. into a page it opened.
      const now = document.activeElement;
      if (
        before instanceof HTMLElement &&
        before.isConnected &&
        (now === document.body || own?.contains(now) === true)
      ) {
        before.focus();
      }
    };
  }, []);
  const keyed = (event: KeyboardEvent) => {
    if (event.key !== 'Tab' || panel.current === null) {
      return;
    }
    const stops = [...panel.current.querySelectorAll<HTMLElement>(TAB_STOPS)];
    const [from, to] = event.shiftKey ? [stops[0], stops.at(-1)] : [stops.at(-1), stops[0]];
    if (document.activeElement === from || document.activeElement === panel.current) {
      event.preventDefault();
      to?.focus();
    }
  };
  return (
    <div
      className="dialog-backdrop"
      onPointerDown={(event) => {
        if (event.target === event.currentTarget) {
          // A press beside the panel leaves the focus in it.
          event.preventDefault();
        }
      }}
    >
      <form
        ref={panel}
        className={`dialog ${className}`}
        role="dialog"
        aria-modal="true"
        aria-labelledby={titleId}
        // A press on the panel beside its controls focuses the panel, not the page behind it.
        tabIndex={-1}
        onKeyDown={keyed}
        onSubmit={(event) => {
          event.preventDefault();
          submit?.();
        }}
      >
        <h2 id={titleId} className="dialog-title">
          <Icon name={icon} />
          {title}
        </h2>
        {children}
      </form>
    </div>
  );
}
