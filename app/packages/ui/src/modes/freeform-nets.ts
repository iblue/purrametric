// The nets of a Freeform in the 3D view while its page is open. With the preview the kernel reports per rebuilt face
// its net after the entries, the control points the held edges bind, the frame of the base net at every control point
// and the axes of the frame of every entry. Every net shows with its rows and columns, a knob at every control point,
// the bound ones grey. On the net of the one face entries move (a draft with one face), a click on a knob picks its
// control point, with the modifier that extends a selection it adds or removes one, with Alt the row along U it lies
// in, with both its column along V. The picked control points carry the arrows and the squares of the manipulator at
// their middle, in the axes of the entry a drag changes: dragging one changes the components of the entry's offset
// along its axes by the travel of the pointer, as the manipulator measures it on the screen; dragging a picked knob
// moves the points in the plane of the two axes the view sees broadest. A drag changes the last enabled entry made on
// the current net that moves exactly the picked points, or a new entry in the axes of the world that its first step
// appends; a press alone picks and changes nothing. Every component a drag changes lands on the steps of a length; the
// kernel builds the net.
import type { FreeformFaceView, Revived } from '@purrametric/protocol';
import type { AppState } from '@purrametric/store';
import {
  emphasisCssColor,
  nearestOnScreen,
  type OverlayContext,
  type ScreenPoint,
  strokeScreenPath,
  type Vec3,
} from '@purrametric/viewer/api';

import {
  type Entry,
  entryOf,
  type FreeformReport,
  type FreeformSpec,
  freeformReportOf,
  type NetPoint,
  newEntry,
  withComponent,
  withEntry,
} from '../features/freeform-feature';
import { changeDraft } from '../features/pages';
import { BASE_COLOR } from './control-points';
import { PRIMARY_BUTTON } from './controller';
import type { HandlesController, HandlesDependencies } from './handles';
import {
  type Handle,
  handleAt as manipulatorHandleAt,
  type ManipulatorFrame,
  type Projection,
  sameHandle as sameManipulatorHandle,
  shownHandles,
  type Vec,
  WORLD_FRAME_AXES,
} from './manipulator';
import { paintHandles } from './manipulator-paint';
import { changedComponents, draggedOffset, knobPlane, type OffsetDrag, shifting } from './offset-drag';
import { KNOB_HIT_PX, MARK_COLOR, MARK_HOVER_COLOR, MARK_LINE_WIDTH, paintKnob } from './knob';

/** The net of a face as the kernel reports it. */
export type FaceNet = Revived<FreeformFaceView>;

/** The colour of the knobs of picked control points: that of the selection. */
export const PICKED_COLOR = emphasisCssColor('selected');

/** The nets of the open page with the parameters they belong to. */
export interface PageNets {
  readonly spec: FreeformSpec;
  readonly report: FreeformReport;
}

/**
 * The nets of the open Freeform page as the kernel reported them with the preview shown (or the one still in view
 * while the next is pending), with the parameters of the draft.
 *
 * # Preconditions
 * None; without a Freeform's page, a preview or where it fails, none.
 */
export function pageNets(state: Pick<AppState, 'mode'>): PageNets | null {
  const { mode } = state;
  if (mode.kind !== 'editFeature' || mode.draft.spec.type !== 'freeform') {
    return null;
  }
  const report = freeformReportOf(state);
  return report === null ? null : { spec: mode.draft.spec, report };
}

/**
 * The net whose control points entries move: that of the one face of a draft with one face; none with several, and none
 * where that face is split and has several nets.
 *
 * # Preconditions
 * None.
 */
export function editableNet(found: PageNets): FaceNet | null {
  const [face, ...others] = found.report.faces;
  return found.spec.faces.length === 1 && others.length === 0 ? (face ?? null) : null;
}

/**
 * The control point of `net` at the index `node` of its nodes, by its row along U and its column along V.
 *
 * # Preconditions
 * `node` is an index of a node of `net`.
 */
export function netPoint(net: FaceNet, node: number): NetPoint {
  const across = net.counts[1];
  return [Math.floor(node / across), node % across];
}

/**
 * The control points picked after a click on the knob of `node` with `picked` picked before: with Alt (`behind`) the
 * row along U of the node, with Alt and the modifier that extends a selection (`toggle`) its column along V, with the
 * modifier alone `picked` with the node added or removed, else the node alone.
 *
 * # Preconditions
 * `node` is an index of a node of `net`.
 */
export function pickedAfter(
  net: FaceNet,
  picked: readonly number[],
  node: number,
  toggle: boolean,
  behind: boolean,
): readonly number[] {
  const [row, column] = netPoint(net, node);
  if (behind) {
    return net.nodes.map((_, n) => n).filter((n) => netPoint(net, n)[toggle ? 1 : 0] === (toggle ? column : row));
  }
  if (toggle) {
    return picked.includes(node) ? picked.filter((n) => n !== node) : [...picked, node];
  }
  return [node];
}

/** The middle of the control points `picked` of `net`, after the entries; none for none. */
function middleOf(net: FaceNet, picked: readonly number[]): Vec | null {
  const points = picked.flatMap((n) => {
    const at = net.nodes[n];
    return at === undefined ? [] : [at];
  });
  if (points.length === 0) {
    return null;
  }
  const sum = points.reduce<[number, number, number]>((s, p) => [s[0] + p[0], s[1] + p[1], s[2] + p[2]], [0, 0, 0]);
  return [sum[0] / points.length, sum[1] / points.length, sum[2] / points.length];
}

/**
 * The frame of the manipulator at the control points `picked` of `net`: their middle, with the axes of the entry a
 * drag of them changes (see `entryOf`): those of the world, the frame of the base net at the first picked point, or
 * the axes of its plane as the kernel reports them; those of the world without an entry, which a new one takes. None
 * for no picked point.
 *
 * # Preconditions
 * None.
 */
export function netFrame(found: PageNets, net: FaceNet, picked: readonly number[]): ManipulatorFrame | null {
  const origin = middleOf(net, picked);
  if (origin === null) {
    return null;
  }
  const k = entryOf(
    found.spec,
    net,
    picked.map((n) => netPoint(net, n)),
  );
  const entry = k === null ? undefined : found.spec.edits[k];
  const first = picked[0];
  switch (entry?.frame.type) {
    case undefined:
    case 'world':
      return { origin, axes: WORLD_FRAME_AXES };
    case 'surface':
      return { origin, axes: (first === undefined ? undefined : net.frames[first]) ?? WORLD_FRAME_AXES };
    case 'plane':
      return { origin, axes: (k === null ? undefined : net.entries[k]?.axes) ?? WORLD_FRAME_AXES };
  }
}

/** A handle under the pointer: a knob of a control point of the editable net, or a handle of the manipulator. */
export type NetHandle =
  { readonly kind: 'knob'; readonly node: number } | { readonly kind: 'manipulator'; readonly handle: Handle };

/**
 * The handle under the pointer at `screen`: the knob of a control point of the editable net within `KNOB_HIT_PX` (the
 * nearest of several), else a handle of the manipulator at the picked control points, `pixel` the size of a CSS pixel
 * on the model; none if none.
 *
 * # Preconditions
 * None.
 */
export function netHandleAt(
  project: Projection,
  pixel: number,
  found: PageNets,
  picked: readonly number[],
  screen: ScreenPoint,
): NetHandle | null {
  const net = editableNet(found);
  if (net === null) {
    return null;
  }
  const nodes = net.nodes.map((at, node) => ({ at, node }));
  const knob = nearestOnScreen(nodes, screen, KNOB_HIT_PX, (candidate) => project(candidate.at))?.item;
  if (knob !== undefined) {
    return { kind: 'knob', node: knob.node };
  }
  const frame = netFrame(found, net, picked);
  const handle = frame === null ? null : manipulatorHandleAt(shifting(shownHandles(project, frame, pixel)), screen);
  return handle === null ? null : { kind: 'manipulator', handle };
}

/** Whether two handles are the same; no handle is the same as none. */
function sameHandle(a: NetHandle | null, b: NetHandle | null): boolean {
  if (a === null || b === null) {
    return a === b;
  }
  switch (a.kind) {
    case 'knob':
      return b.kind === 'knob' && a.node === b.node;
    case 'manipulator':
      return b.kind === 'manipulator' && sameManipulatorHandle(a.handle, b.handle);
  }
}

/** The `count` points `at` gives for 0 to `count` − 1, without those it has none for. */
function lineOf(count: number, at: (k: number) => Vec3 | undefined): readonly Vec3[] {
  return Array.from({ length: count }, (_, k) => at(k)).filter((p): p is Vec3 => p !== undefined);
}

/** The rows along U and the columns along V of a net, each as its nodes in order. */
function linesOf(net: FaceNet): readonly (readonly Vec3[])[] {
  const [along, across] = net.counts;
  const node = (i: number, j: number) => net.nodes[i * across + j];
  return [
    ...Array.from({ length: along }, (_, i) => lineOf(across, (j) => node(i, j))),
    ...Array.from({ length: across }, (_, j) => lineOf(along, (i) => node(i, j))),
  ];
}

/**
 * Draws the nets of the report: the rows and columns of every net with a knob at every control point, the bound ones
 * grey, the picked ones of the editable net in the colour of the selection, the one `hot` in the colour of the hover;
 * and the arrows and squares of the manipulator at the picked points, the handle `hovered` in the colour of the hover,
 * the handle `dragged` as the manipulator shows a drag.
 *
 * # Preconditions
 * None.
 */
export function paintNets(
  overlay: OverlayContext,
  found: PageNets,
  picked: readonly number[],
  hot: number | null,
  hovered: Handle | null,
  dragged: Handle | null,
): void {
  const { context } = overlay;
  const project = (point: Vec3) => overlay.project(point);
  const editable = editableNet(found);
  context.save();
  context.lineCap = 'round';
  context.lineJoin = 'round';
  context.lineWidth = MARK_LINE_WIDTH;
  context.strokeStyle = MARK_COLOR;
  for (const net of found.report.faces) {
    for (const line of linesOf(net)) {
      strokeScreenPath(context, line.map(project));
    }
  }
  for (const net of found.report.faces) {
    net.nodes.forEach((at, node) => {
      const screen = project(at);
      if (screen === null) {
        return;
      }
      const mine = net === editable;
      const color =
        mine && node === hot
          ? MARK_HOVER_COLOR
          : mine && picked.includes(node)
            ? PICKED_COLOR
            : net.bound[node] === true
              ? BASE_COLOR
              : MARK_COLOR;
      paintKnob(context, screen, color);
    });
  }
  context.restore();
  const frame = editable === null ? null : netFrame(found, editable, picked);
  if (frame !== null) {
    paintHandles(overlay, shifting(shownHandles(project, frame, overlay.pixel)), dragged, hovered);
  }
}

/** What a drag holds: which entry, with the drag of its offset. */
export interface NetDrag extends OffsetDrag {
  /** The index of the entry, none while the drag has not changed the offset of a new entry yet. */
  readonly entry: number | null;
  /** The entry as the drag took hold of it: that of the draft, or a new one. */
  readonly held: Entry;
}

/**
 * The nets of the open Freeform page: drawn on the overlay (see `paintNets`), the handle under the pointer emphasized.
 * A press on a knob of the editable net picks control points (see `pickedAfter`); without a modifier it also starts a
 * drag of the picked points (the knob's alone, unless it is picked already) in the plane of `knobPlane`, a press on an
 * arrow or a square of the manipulator a drag along its axes. Both change the entry a drag of the picked points
 * changes (see `entryOf`), or a new entry of them in the axes of the world, which the first step that moves them
 * appends to the draft: a press alone changes nothing. Every step changes the draft (see `draggedOffset`) until the
 * button is released or the pointer leaves the view; the drag tells the store while it lasts (`setDragging`), which
 * previews coarse meanwhile. The picked points end with the page and when the net changes its size.
 *
 * # Preconditions
 * None; without a Freeform's page the nets are none and take no input.
 */
export function freeformNetsController({ app, viewer }: HandlesDependencies): HandlesController {
  let hovered: NetHandle | null = null;
  let drag: NetDrag | null = null;
  let picked: readonly number[] = [];
  /** The size of a CSS pixel on the model, as the last frame the viewer drew told it. */
  let pixel = 1;
  const stopPixel = viewer.onPixelSize((size) => {
    pixel = size;
  });
  const project: Projection = (point) => viewer.project(point);
  const current = () => pageNets(app.store.getState());
  const setHovered = (handle: NetHandle | null) => {
    if (!sameHandle(handle, hovered)) {
      hovered = handle;
      viewer.requestPaint();
    }
  };
  /** Ends the drag in progress, if one is: the store previews the draft at rest again. */
  const endDrag = () => {
    if (drag !== null) {
      drag = null;
      app.actions.setDragging(false);
      viewer.requestPaint();
    }
  };
  /** Starts a drag of the picked points by `handle`: of the entry that moves them, of a new one if there is none. */
  const startDrag = (found: PageNets, net: FaceNet, handle: NetHandle, grab: ScreenPoint): NetDrag | null => {
    const frame = netFrame(found, net, picked);
    if (frame === null) {
      return null;
    }
    const { spec } = found;
    const points = picked.map((n) => netPoint(net, n));
    const entry = entryOf(spec, net, points);
    const held = (entry === null ? undefined : spec.edits[entry]) ?? newEntry(net, points);
    const dragged = handle.kind === 'knob' ? knobPlane(project, frame) : handle.handle;
    return { entry, held, handle: dragged, frame, grab, offset: held.offset };
  };
  /** The numbers of control points of the editable net when the points were picked. */
  let counts: readonly number[] | null = null;
  const unsubscribe = app.store.subscribe((state, previous) => {
    if (state.mode !== previous.mode) {
      const found = pageNets(state);
      const net = found === null ? null : editableNet(found);
      if (net === null || (counts !== null && net.counts.some((count, axis) => count !== counts?.[axis]))) {
        picked = [];
      }
      if (found === null) {
        setHovered(null);
      }
      counts = net?.counts ?? null;
      viewer.requestPaint();
    }
  });
  return {
    pointerDown(input) {
      const found = current();
      const net = found === null ? null : editableNet(found);
      const handle =
        input.button !== PRIMARY_BUTTON || found === null
          ? null
          : netHandleAt(project, pixel, found, picked, input.screen);
      if (found === null || net === null || handle === null) {
        return false;
      }
      if (handle.kind === 'knob') {
        const extending = input.toggle || input.behind;
        picked =
          extending || !picked.includes(handle.node)
            ? pickedAfter(net, picked, handle.node, input.toggle, input.behind)
            : picked;
        if (extending) {
          viewer.requestPaint();
          return true;
        }
      }
      drag = startDrag(found, net, handle, input.screen);
      if (drag !== null) {
        app.actions.setDragging(true);
      }
      setHovered(handle);
      viewer.requestPaint();
      return true;
    },
    pointerMove(input) {
      if (drag === null) {
        const found = current();
        const handle = found === null ? null : netHandleAt(project, pixel, found, picked, input.screen);
        setHovered(handle);
        return handle !== null;
      }
      const { mode } = app.store.getState();
      const spec = mode.kind === 'editFeature' && mode.draft.spec.type === 'freeform' ? mode.draft.spec : null;
      const entry = drag.entry === null ? drag.held : spec?.edits[drag.entry];
      const offset = draggedOffset(project, drag, input.screen);
      if (spec === null || entry === undefined || offset === null) {
        return true;
      }
      const moved = changedComponents(drag.handle).reduce((next, c) => withComponent(next, c, offset[c]), entry);
      if (moved.offset.some((value, c) => value !== entry.offset[c])) {
        if (drag.entry === null) {
          drag = { ...drag, entry: spec.edits.length };
          changeDraft(app, { ...spec, edits: [...spec.edits, moved] });
        } else {
          changeDraft(app, withEntry(spec, drag.entry, moved));
        }
      }
      return true;
    },
    pointerUp() {
      const dragging = drag !== null;
      endDrag();
      return dragging;
    },
    pointerLeave() {
      endDrag();
      setHovered(null);
    },
    wheel: () => false,
    paint(overlay) {
      const found = current();
      if (found !== null) {
        const hot = hovered?.kind === 'knob' ? hovered.node : null;
        const handle = hovered?.kind === 'manipulator' ? hovered.handle : null;
        paintNets(overlay, found, picked, hot, handle, drag?.handle ?? null);
      }
    },
    dragging: () => drag !== null,
    hoveredObject: () => null,
    dispose() {
      endDrag();
      setHovered(null);
      stopPixel();
      unsubscribe();
    },
  };
}
