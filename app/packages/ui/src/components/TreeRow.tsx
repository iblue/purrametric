// A row of the trees of the left column (the feature tree of a part, the tree of an assembly): its icon and text at its
// depth with a mark before it and a note after it, whether it is selected or hovered, the marks of an error or a
// warning with their text as the tooltip, and the chevron that opens or closes its children.
import type { KeyboardEvent } from 'react';

import { ENTER_KEY, SPACE_KEY } from '../commands/command';
import { Icon, type IconName } from '../icons';

/** Indentation of a tree row per level, in CSS pixels. */
const INDENT = 16;

/** Indentation of the first level, in CSS pixels. */
const ROOT_INDENT = 8;

/** A short mark of a row with its explanation. */
export interface TreeTag {
  readonly text: string;
  readonly tip: string;
}

/** Properties of a row of a tree. */
export interface TreeRowProps {
  readonly icon: IconName;
  readonly text: string;
  /** A short mark before the text, e.g. the state of a component, with its explanation as its tooltip. */
  readonly tag?: TreeTag | null;
  /**
   * A text after the name, in a lighter tone, with its explanation as its tooltip, e.g. what a Transform Sketch does to
   * which sketch.
   */
  readonly note?: TreeTag | null;
  readonly depth: number;
  readonly className?: string;
  readonly selected?: boolean;
  /** Whether the row stands for what is hovered, here or in the 3D view. */
  readonly hovered?: boolean;
  readonly error?: string | null;
  /** What the feature of the row says about its result, for a row that built; none without anything to say. */
  readonly warning?: string | null;
  /** Whether the row's children are shown, for a row that has children; none for a row without. */
  readonly expanded?: boolean | undefined;
  readonly onClick?: (toggle: boolean) => void;
  /** Opens or closes the children of a row that has them; without it a click on the chevron is a click on the row. */
  readonly onToggle?: (() => void) | undefined;
  readonly onDoubleClick?: (() => void) | undefined;
  readonly onMenu?: (at: { x: number; y: number }) => void;
  readonly onPointerEnter?: () => void;
  readonly onPointerLeave?: () => void;
}

/**
 * A row of a tree: icon, text, the marks of an error or a warning, and the chevron of a row with children; a click,
 * a double click and the context menu go to the handlers it is given. While it has the focus (see `Tree`), Space is a
 * click on it, Enter a double click, or a click if it has nothing for one, and the arrows to the right and to the left
 * open and close its children.
 */
export function TreeRow(props: TreeRowProps) {
  const {
    icon,
    text,
    tag,
    note,
    depth,
    className,
    selected,
    hovered,
    error,
    warning,
    expanded,
    onClick,
    onToggle,
    onDoubleClick,
    onMenu,
    ...hover
  } = props;
  const pressed = (event: KeyboardEvent<HTMLDivElement>) => {
    const multiple = event.ctrlKey || event.metaKey || event.shiftKey;
    const click = onClick && (() => onClick(multiple));
    const toggle = onToggle ?? click;
    const closed = expanded === false && event.key === 'ArrowRight';
    const opened = expanded === true && event.key === 'ArrowLeft';
    const act =
      event.key === SPACE_KEY
        ? click
        : event.key === ENTER_KEY && !multiple
          ? (onDoubleClick ?? click)
          : closed || opened
            ? toggle
            : undefined;
    if (act !== undefined && !event.altKey) {
      event.preventDefault();
      // Held down, the key does not act again and again.
      if (!event.repeat) {
        act();
      }
    }
  };
  return (
    <div
      className={`tree-row ${className ?? ''}${selected ? ' selected' : ''}${hovered ? ' hovered' : ''}`}
      style={{ paddingLeft: ROOT_INDENT + depth * INDENT }}
      role="treeitem"
      tabIndex={-1}
      aria-level={depth + 1}
      aria-selected={selected ?? false}
      aria-expanded={expanded}
      title={error ?? warning ?? text}
      onClick={(event) => onClick?.(event.ctrlKey || event.metaKey || event.shiftKey)}
      onDoubleClick={onDoubleClick}
      onKeyDown={pressed}
      onContextMenu={(event) => {
        if (onMenu) {
          event.preventDefault();
          onMenu({ x: event.clientX, y: event.clientY });
        }
      }}
      {...hover}
    >
      <span
        className={`tree-toggle${expanded ? ' open' : ''}`}
        onClick={
          onToggle &&
          ((event) => {
            event.stopPropagation();
            onToggle();
          })
        }
        onDoubleClick={onToggle && ((event) => event.stopPropagation())}
      >
        {expanded !== undefined && <Icon name="chevron" />}
      </span>
      <span className="tree-icon">
        <Icon name={icon} />
      </span>
      {tag && (
        <span className="tree-tag" title={tag.tip}>
          {tag.text}
        </span>
      )}
      <span className="tree-name">{text}</span>
      {note && (
        <span className="tree-note" title={note.tip}>
          {note.text}
        </span>
      )}
      {error && (
        <span className="tree-err" aria-label={error}>
          <Icon name="error" />
        </span>
      )}
      {!error && warning && (
        <span className="tree-err" aria-label={warning}>
          <Icon name="warning" />
        </span>
      )}
    </div>
  );
}
