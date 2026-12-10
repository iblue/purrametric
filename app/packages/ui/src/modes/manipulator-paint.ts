// The painting of the manipulator of the 3D view: its handles in the colours of their axes, the one under the pointer
// or being dragged in the colour of the hover and wider, the others receding while one is dragged.
import { emphasisCssColor, fillArrowHead, type OverlayContext, strokeScreenPath } from '@purrametric/viewer/api';

import { BOX_HALF_PX, type Handle, remainingAxis, sameHandle, type ShownHandle } from './manipulator';

/** The colours of the three axes: red, green and blue, as in the manipulators of other modellers. */
export const AXIS_COLORS: readonly [string, string, string] = ['#e5484d', '#30a46c', '#3b82f6'];

/** The colour of the centre box, which scales along every axis: a neutral grey. */
export const CENTRE_COLOR = '#8b94a1';

/** The width of the lines of a handle, in CSS pixels. */
export const HANDLE_LINE_WIDTH = 2;

/** The width of the lines of the handle under the pointer or being dragged, in CSS pixels: wider by one. */
export const HANDLE_HOT_LINE_WIDTH = 3;

/** The opacity of the fill of a plane square: translucent, so that the model shows through. */
export const SQUARE_FILL_OPACITY = 0.35;

/** The opacity of a handle that is not the one being dragged while one is: it recedes. */
export const RECEDING_OPACITY = 0.35;

/**
 * The color of a handle: that of its axis, for a square that of the axis it is the plane of, grey for the centre box.
 *
 * # Preconditions
 * None.
 */
export function colorOf(handle: Handle): string {
  switch (handle.kind) {
    case 'scaleAll':
      return CENTRE_COLOR;
    case 'move':
    case 'scale':
    case 'turn':
      return AXIS_COLORS[handle.axis];
    case 'plane': {
      // The square is in the color of the axis it is the plane of.
      return AXIS_COLORS[remainingAxis(handle.axes)];
    }
  }
}

/** Paints one handle in `color`, at the opacity and width its state asks for. */
function paintHandle(overlay: OverlayContext, shown: ShownHandle, color: string, hot: boolean, opacity: number): void {
  const { context } = overlay;
  context.save();
  context.globalAlpha = opacity;
  context.strokeStyle = color;
  context.fillStyle = color;
  context.lineWidth = hot ? HANDLE_HOT_LINE_WIDTH : HANDLE_LINE_WIDTH;
  context.lineJoin = 'round';
  const { handle, path, at } = shown;
  switch (handle.kind) {
    case 'move': {
      strokeScreenPath(context, path);
      const [from, tip] = path;
      if (from !== undefined && tip !== undefined) {
        fillArrowHead(context, from, tip);
      }
      break;
    }
    case 'turn':
      strokeScreenPath(context, path);
      break;
    case 'plane': {
      context.globalAlpha = opacity * SQUARE_FILL_OPACITY;
      context.beginPath();
      path.forEach((point, i) => (i === 0 ? context.moveTo(point.x, point.y) : context.lineTo(point.x, point.y)));
      context.closePath();
      context.fill();
      context.globalAlpha = opacity;
      context.stroke();
      break;
    }
    case 'scale':
    case 'scaleAll':
      if (at !== null) {
        context.fillRect(at.x - BOX_HALF_PX, at.y - BOX_HALF_PX, 2 * BOX_HALF_PX, 2 * BOX_HALF_PX);
      }
      break;
  }
  context.restore();
}

/**
 * Paints the handles `shown`: the one `dragged`, or else the one `hovered`, hot; while one is dragged the others recede.
 *
 * # Preconditions
 * None.
 *
 * # Cost
 * O(handles) strokes on the overlay.
 */
export function paintHandles(
  overlay: OverlayContext,
  shown: readonly ShownHandle[],
  dragged: Handle | null,
  hovered: Handle | null,
): void {
  for (const handle of shown) {
    const active = sameHandle(dragged, handle.handle);
    const hot = active || (dragged === null && sameHandle(hovered, handle.handle));
    const opacity = dragged === null || active ? 1 : RECEDING_OPACITY;
    paintHandle(overlay, handle, hot ? emphasisCssColor('hover') : colorOf(handle.handle), hot, opacity);
  }
}
