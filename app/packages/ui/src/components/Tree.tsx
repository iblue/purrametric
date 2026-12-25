// The frame of a tree of the left column (the feature tree of a part, the tree of an assembly): it is one stop of the
// Tab key, from which the arrow keys move between its rows. The pointer leaves the focus where a click on the empty page
// would, so that the keys go on to the shortcuts of the commands.
import {
  type FocusEvent,
  type KeyboardEvent,
  type MouseEvent,
  type PointerEventHandler,
  type ReactNode,
  type RefObject,
  useRef,
} from 'react';

/** The rows of a tree (see `TreeRow`), in the order they stand in, those of closed parents left out. */
const ROWS = '[role="treeitem"]';

/** Properties of a tree. */
export interface TreeProps {
  /** What the tree shows, for screen readers. */
  readonly label: string;
  /** Its element, for what is dragged across it. */
  readonly element?: RefObject<HTMLDivElement | null>;
  readonly onPointerMove?: PointerEventHandler<HTMLDivElement>;
  readonly onPointerUp?: PointerEventHandler<HTMLDivElement>;
  readonly onPointerCancel?: PointerEventHandler<HTMLDivElement>;
  readonly onLostPointerCapture?: PointerEventHandler<HTMLDivElement>;
  readonly children: ReactNode;
}

/** The rows of `tree` as they stand now. */
function rowsOf(tree: HTMLElement): readonly HTMLElement[] {
  return [...tree.querySelectorAll<HTMLElement>(ROWS)];
}

/** How deep a row lies in its tree. */
function levelOf(row: HTMLElement): number {
  return Number(row.ariaLevel ?? row.getAttribute('aria-level'));
}

/**
 * The row the key `key` goes to from the row at `at` of `rows`, or none for another key and where there is no row to go
 * to: the next and the one before, the first and the last, into an open parent and out to the parent.
 */
function rowAfter(key: string, rows: readonly HTMLElement[], at: number): HTMLElement | undefined {
  const row = rows[at];
  switch (key) {
    case 'ArrowDown':
      return rows[at + 1];
    case 'ArrowUp':
      return rows[at - 1];
    case 'Home':
      return rows[0];
    case 'End':
      return rows.at(-1);
    case 'ArrowRight':
      return row?.getAttribute('aria-expanded') === 'true' ? rows[at + 1] : undefined;
    case 'ArrowLeft':
      return row && rows.slice(0, at).findLast((other) => levelOf(other) < levelOf(row));
    default:
      return undefined;
  }
}

/** Moves the focus from row to row with the arrow keys, and lets Shift+Tab leave the tree. */
function moved(event: KeyboardEvent<HTMLDivElement>) {
  const rows = rowsOf(event.currentTarget);
  const at = rows.findIndex((row) => row === event.target);
  if (event.defaultPrevented || at < 0 || event.ctrlKey || event.metaKey || event.altKey) {
    return;
  }
  if (event.key === 'Tab' && event.shiftKey) {
    // The tree stands before its rows and would take the focus back; it is a stop again once they have lost it.
    event.currentTarget.tabIndex = -1;
    return;
  }
  const row = event.shiftKey ? undefined : rowAfter(event.key, rows, at);
  if (row !== undefined) {
    event.preventDefault();
    row.focus();
  }
}

/** Takes the focus from what has it and gives it to no row, as a click on the empty page does. */
function pressed(event: MouseEvent<HTMLDivElement>) {
  event.preventDefault();
  if (document.activeElement instanceof HTMLElement) {
    document.activeElement.blur();
  }
}

/** The tree, whose rows are `TreeRow`s among its children. */
export function Tree({ label, element, children, ...pointer }: TreeProps) {
  // The row that had the focus last, which Tab comes back to.
  const last = useRef<HTMLElement | null>(null);
  const focused = (event: FocusEvent<HTMLDivElement>) => {
    if (event.target === event.currentTarget) {
      const rows = rowsOf(event.currentTarget);
      const kept = rows.find((row) => row === last.current);
      (kept ?? rows.find((row) => row.getAttribute('aria-selected') === 'true') ?? rows[0])?.focus();
    } else if (event.target.matches(ROWS)) {
      last.current = event.target;
    }
  };
  return (
    <div
      ref={element}
      className="tree"
      role="tree"
      aria-label={label}
      aria-multiselectable
      tabIndex={0}
      onFocus={focused}
      onBlur={(event) => {
        event.currentTarget.tabIndex = 0;
      }}
      onKeyDown={moved}
      onMouseDown={pressed}
      {...pointer}
    >
      {children}
    </div>
  );
}
