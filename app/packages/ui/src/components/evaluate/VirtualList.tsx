// A list of many rows of one height of which only those in sight are in the page: the control points of a net or the
// Edges of a Face can be thousands.
import { type ReactNode, useEffect, useRef, useState } from 'react';

/** The rows kept above and below those in sight, so that a fast scroll shows no gap before the next frame. */
const OVERSCAN_ROWS = 6;

/** Properties of a virtual list. */
export interface VirtualListProps {
  /** What the list holds, for screen readers. */
  readonly label: string;
  readonly count: number;
  /** The height of every row, in CSS pixels. */
  readonly rowHeight: number;
  /** The most rows shown at once; a list with fewer is as high as its rows. */
  readonly visibleRows: number;
  /** The row to keep in sight: the list scrolls to it when it changes; none leaves the list where it is. */
  readonly reveal?: number | null;
  /** The row at an index, whose content fits the height; the list places it. */
  readonly renderRow: (index: number) => ReactNode;
}

/**
 * The first row in the page and the one after the last, of `count` rows of `rowHeight` in a list of `height` scrolled to
 * `top`.
 *
 * # Preconditions
 * `rowHeight` is positive.
 */
export function rowsInSight(top: number, height: number, rowHeight: number, count: number): readonly [number, number] {
  const first = Math.max(0, Math.floor(top / rowHeight) - OVERSCAN_ROWS);
  const end = Math.min(count, Math.ceil((top + height) / rowHeight) + OVERSCAN_ROWS);
  return [Math.min(first, end), end];
}

/** A list that renders only the rows in sight. */
export function VirtualList({ label, count, rowHeight, visibleRows, reveal = null, renderRow }: VirtualListProps) {
  const element = useRef<HTMLDivElement>(null);
  const [top, setTop] = useState(0);
  const height = Math.min(count, visibleRows) * rowHeight;
  useEffect(() => {
    const list = element.current;
    if (list === null || reveal === null) {
      return;
    }
    const at = reveal * rowHeight;
    if (at < list.scrollTop || at + rowHeight > list.scrollTop + height) {
      list.scrollTop = Math.max(0, at - (height - rowHeight) / 2);
      setTop(list.scrollTop);
    }
  }, [reveal, rowHeight, height]);
  const [first, end] = rowsInSight(top, height, rowHeight, count);
  return (
    <div
      ref={element}
      className="virtual-list"
      role="list"
      aria-label={label}
      style={{ height }}
      onScroll={(event) => setTop(event.currentTarget.scrollTop)}
    >
      <div style={{ height: count * rowHeight }}>
        <div style={{ transform: `translateY(${String(first * rowHeight)}px)` }}>
          {Array.from({ length: end - first }, (_, k) => (
            <div
              key={first + k}
              role="listitem"
              aria-setsize={count}
              aria-posinset={first + k + 1}
              style={{ height: rowHeight }}
            >
              {renderRow(first + k)}
            </div>
          ))}
        </div>
      </div>
    </div>
  );
}
