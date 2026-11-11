// The card at the pointer over a drawn debug value, while the Debug tab is open: which value it is (its colour and
// description) and the object of the kernel's world the shape under the pointer draws, as the kind and index of its ID
// with its name. What it shows comes from the kernel as it is: debug tools are for developers and show what the
// kernel delivers raw; only their frame (titles, buttons, tooltips) comes from the i18n.
import type { DebugObject, DebugValue, Revived } from '@purrametric/protocol';
import { debugCssColor } from '@purrametric/viewer/api';

import { useUi } from '../context';
import { useShownDebugValues } from './debug-values';

/** How far a card at the pointer keeps from it, in CSS pixels, to the right and down: clear of the cursor's arrow. */
export const POINTER_CARD_OFFSET = 14;

/** An object as the kernel writes its ID, e.g. `EdgeId(16)`. */
export function objectId(object: DebugObject): string {
  return `${object.kind}Id(${String(object.index)})`;
}

/** The name the kernel gave an object of a drawn value, or none if it has none (yet). */
export function nameOf(value: Revived<DebugValue>, object: DebugObject): string | null {
  return value.names.find((n) => n.object.kind === object.kind && n.object.index === object.index)?.name ?? null;
}

/** The card at the pointer over a drawn debug value. */
export function DebugHoverCard() {
  const hover = useUi((state) => (state.commandTab === 'debug' ? state.debugHover : null));
  const values = useShownDebugValues();
  const value = hover === null ? undefined : values[hover.hit.value]?.value;
  if (hover === null || value === undefined) {
    return null;
  }
  const { object } = hover.hit;
  const name = object === null ? null : nameOf(value, object);
  return (
    <div
      className="debug-hover"
      role="tooltip"
      style={{ left: hover.at.x + POINTER_CARD_OFFSET, top: hover.at.y + POINTER_CARD_OFFSET }}
    >
      <div className="debug-hover-value">
        <span className="debug-swatch" style={{ background: debugCssColor(hover.hit.value) }} />
        <span>{value.description}</span>
      </div>
      {object !== null && <div className="debug-hover-object">{objectId(object)}</div>}
      {name !== null && <div className="debug-hover-name">{name}</div>}
    </div>
  );
}
