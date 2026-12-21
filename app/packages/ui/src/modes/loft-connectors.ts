// The connectors of a loft in the 3D view while its page is open. With the preview the kernel tells where the side
// edges of the loft run through its sections (the connectors) and the outline of each section as a polyline. A
// connector shows as a line through its points with a knob at each. Dragging a knob slides it along the outline of its
// section, snapping to the corners: the connector becomes a connection of the loft, or its connection moves, and the
// kernel matches the sections through it. A fixed connector, a side edge through the ends of open sections, shows as
// its line alone: it has no knobs and nothing drags it. The UI computes only on the screen: the point of the outline
// nearest to the pointer, and the fraction of its entity between two samples of it.
import type {
  LoftConnectionSpec,
  LoftConnectorView,
  LoftConnectorsView,
  OutlinePointView,
  ProfilePointSpec,
  Revived,
} from '@purrametric/protocol';
import { type AppState, shownAnswer } from '@purrametric/store';
import {
  emphasisCssColor,
  nearestOnScreen,
  type OverlayContext,
  type ScreenPoint,
  screenDistance,
  segmentParameter,
  strokeScreenPath,
  type Viewer,
} from '@purrametric/viewer/api';

import { changeDraft } from '../features/pages';
import { PRIMARY_BUTTON } from './controller';
import type { HandlesController, HandlesDependencies } from './handles';
import { KNOB_HIT_PX, MARK_COLOR, MARK_HOVER_COLOR, MARK_LINE_WIDTH, paintKnob } from './parameter-marks';

/** The colour of a connector the matching put where it is: that of a mark, set apart from the model. */
export const CONNECTOR_COLOR = MARK_COLOR;

/** The colour of a connector the user set, a connection of the loft: that of the selection, as a choice of the user. */
export const CONNECTION_COLOR = emphasisCssColor('selected');

/** A connector of the loft as the kernel reports it. */
type Connector = Revived<LoftConnectorView>;

/** A point of an outline of a section, or of a connector, as the kernel reports it. */
type OutlinePoint = Revived<OutlinePointView>;

/**
 * The connectors of the open loft page with the outlines of its sections, as the kernel matched them with the preview
 * shown (or the one still in view while the next is pending).
 *
 * # Preconditions
 * None; without a loft's page, a preview or connectors (the sections cannot be matched), none.
 */
export function pageConnectors(state: Pick<AppState, 'mode'>): Revived<LoftConnectorsView> | null {
  const { mode } = state;
  if (mode.kind !== 'editFeature' || mode.draft.spec.type !== 'loft') {
    return null;
  }
  const answer = shownAnswer(mode.draft.preview);
  return answer?.status === 'shown' ? answer.connectors : null;
}

/**
 * The indices of the connectors the view shows, in their order: every one with `all`; else the fixed ones, which show
 * where the boundary of the loft runs, and of the others those of the connections, and without any the first of them,
 * a knob that turns the matching of the sections.
 *
 * # Preconditions
 * None.
 */
export function shownConnectors(connectors: readonly Connector[], all: boolean): readonly number[] {
  const indices = connectors.map((_, index) => index);
  if (all) {
    return indices;
  }
  const movable = indices.filter((index) => connectors[index]?.fixed === false);
  const connected = movable.filter((index) => connectors[index]?.connection !== null);
  const first = connected.length > 0 ? connected : movable.slice(0, 1);
  return indices.filter((index) => connectors[index]?.fixed === true || first.includes(index));
}

/** A knob of a connector: its point on one section. */
export interface ConnectorKnob {
  /** The index of the connector. */
  readonly connector: number;
  /** The index of the section. */
  readonly section: number;
}

/** Whether two knobs are the same. */
export function sameKnob(a: ConnectorKnob | null, b: ConnectorKnob | null): boolean {
  return a === null || b === null ? a === b : a.connector === b.connector && a.section === b.section;
}

// A radial connector keeps its corner and slides on the circle. An open end is fixed on every section.
function canSlide(connector: Connector, section: number): boolean {
  return !connector.fixed && connector.anchor !== section;
}

/**
 * The knob of a shown connector under the pointer at `at` (within `KNOB_HIT_PX`), the nearest of several (the first
 * at equal distance); none if none. A fixed connector has no knobs.
 *
 * # Preconditions
 * `shown` holds indices of `connectors`.
 */
export function knobAt(
  view: Pick<Viewer, 'project'>,
  connectors: readonly Connector[],
  shown: readonly number[],
  at: ScreenPoint,
): ConnectorKnob | null {
  const knobs = shown.flatMap((connector) => {
    const rail = connectors[connector];
    return rail?.points.flatMap((_, section) => (canSlide(rail, section) ? [{ connector, section }] : [])) ?? [];
  });
  const position = (knob: ConnectorKnob) => connectors[knob.connector]?.points[knob.section]?.position ?? null;
  return (
    nearestOnScreen(knobs, at, KNOB_HIT_PX, (knob) => {
      const point = position(knob);
      return point === null ? null : view.project(point);
    })?.item ?? null
  );
}

/** Where a knob slides to on an outline: the place on the profile as a connection names it, and its point on the screen. */
export interface SlidPoint {
  readonly point: Revived<ProfilePointSpec>;
  readonly screen: ScreenPoint;
}

/**
 * Whether the point `index` of `outline` is an end of its entity: a neighbour along the outline is of another one, or
 * the outline ends there. Around a closed outline the neighbour of either end is the other's.
 */
function isCorner(outline: readonly OutlinePoint[], index: number, closed: boolean): boolean {
  const entity = outline[index]?.entity;
  const count = outline.length;
  if (!closed && (index === 0 || index === count - 1)) {
    return true;
  }
  // A closed outline runs once around, its last point the first again.
  const before = outline[index === 0 ? count - 2 : index - 1]?.entity;
  const after = outline[index === count - 1 ? 1 : index + 1]?.entity;
  return before !== entity || after !== entity;
}

/**
 * Where on the outline `outline` of a section the pointer at `at` slides a knob: to a corner, an end of an entity, if
 * one lies within `KNOB_HIT_PX` on the screen (the nearest); else to the point of the outline nearest on the screen,
 * between two samples of one entity at the fraction interpolated between theirs, between samples of two entities at
 * the nearer of them. None if no part of the outline lies in front of the camera.
 *
 * # Preconditions
 * `outline` runs once around if `closed`, its last point the first again, else from end to end of an open chain, with
 * fractions that grow or fall monotonically along an entity (see `LoftConnectorsView`).
 *
 * # Cost
 * O(points) projections, one allocation per point.
 */
export function slidTo(
  view: Pick<Viewer, 'project'>,
  outline: readonly OutlinePoint[],
  closed: boolean,
  at: ScreenPoint,
): SlidPoint | null {
  const screen = outline.map((point) => view.project(point.position));
  const corners = outline.map((_, index) => index).filter((index) => isCorner(outline, index, closed));
  const corner = nearestOnScreen(corners, at, KNOB_HIT_PX, (index) => screen[index] ?? null);
  const cornerPoint = corner === null ? undefined : outline[corner.item];
  const cornerScreen = corner === null ? null : (screen[corner.item] ?? null);
  if (cornerPoint !== undefined && cornerScreen !== null) {
    return { point: { entity: cornerPoint.entity, at: cornerPoint.at }, screen: cornerScreen };
  }
  let best: { readonly distance: number; readonly slid: SlidPoint } | null = null;
  for (let index = 0; index + 1 < outline.length; index++) {
    const [a, b, p, q] = [screen[index], screen[index + 1], outline[index], outline[index + 1]];
    if (a === null || b === null || a === undefined || b === undefined || p === undefined || q === undefined) {
      continue;
    }
    const t = segmentParameter(at.x, at.y, a.x, a.y, b.x, b.y);
    const on = { x: a.x + t * (b.x - a.x), y: a.y + t * (b.y - a.y) };
    const distance = screenDistance(at, on);
    if (best !== null && distance >= best.distance) {
      continue;
    }
    const nearer = 2 * t < 1 ? { point: p, screen: a } : { point: q, screen: b };
    const slid =
      p.entity === q.entity
        ? { point: { entity: p.entity, at: p.at + t * (q.at - p.at) }, screen: on }
        : { point: { entity: nearer.point.entity, at: nearer.point.at }, screen: nearer.screen };
    best = { distance, slid };
  }
  return best?.slid ?? null;
}

/**
 * The connections of a loft with the knob of `connector` on section `section` slid to `point`: in its connection
 * `connection` the point of the section replaced; without one, a new connection from the points of the connector with
 * that one replaced, added at the end. With the index of the connection the knob belongs to now.
 *
 * # Preconditions
 * `connection` is an index of `connections` or none; `section` an index of the points of `connector`.
 */
export function movedConnections(
  connections: readonly Revived<LoftConnectionSpec>[],
  connector: Connector,
  connection: number | null,
  section: number,
  point: Revived<ProfilePointSpec>,
): { readonly connections: readonly Revived<LoftConnectionSpec>[]; readonly connection: number } {
  const replaced = (points: readonly Revived<ProfilePointSpec>[]) =>
    points.map((old, index) => (index === section ? point : old));
  if (connection === null) {
    const points = connector.points.map(({ entity, at }) => ({ entity, at }));
    return { connections: [...connections, { points: replaced(points) }], connection: connections.length };
  }
  return {
    connections: connections.map((old, index) => (index === connection ? { points: replaced(old.points) } : old)),
    connection,
  };
}

/**
 * Draws a connector: the line through its points from the first section to the last, and a knob at each, in `color`.
 * A fixed connector is its line alone.
 *
 * # Preconditions
 * None.
 */
export function paintConnector(overlay: OverlayContext, connector: Connector, color: string): void {
  const { context } = overlay;
  const points = connector.points.map((point) => overlay.project(point.position));
  context.save();
  context.strokeStyle = color;
  context.lineWidth = MARK_LINE_WIDTH;
  context.lineCap = 'round';
  context.lineJoin = 'round';
  strokeScreenPath(context, points);
  context.restore();
  for (const [section, point] of points.entries()) {
    if (point !== null && canSlide(connector, section)) {
      paintKnob(context, point, color);
    }
  }
}

/**
 * A drag of a knob: which, the connector as it was grabbed and the outline of its section then, the connection it
 * belongs to, and where it slid last. The outline is kept from the grab: the sections stay as they are while a knob
 * slides along them, and a preview whose connections cross reports no connectors, from which the knob slides back.
 */
interface KnobDrag {
  readonly knob: ConnectorKnob;
  readonly connector: Connector;
  readonly outline: readonly OutlinePoint[];
  /** Whether the outline runs once around. */
  readonly closed: boolean;
  readonly connection: number | null;
  readonly slid: SlidPoint | null;
}

/**
 * The connectors of the open loft page: the shown ones drawn on the overlay (see `shownConnectors`, all of them while
 * the UI asks for all), the one with the knob under the pointer emphasized. A press on a knob starts a drag that slides
 * it along the outline of its section (see `slidTo`) and changes the connections of the draft at every step (see
 * `movedConnections`) until the button is released or the pointer leaves the view; it tells the store while it lasts
 * (`setDragging`), which previews coarse meanwhile. The dragged knob shows where it slid at once, before the preview
 * answers. The overlay is drawn again whenever the draft or the choice of the shown connectors changes.
 *
 * # Preconditions
 * None; without a loft's page the connectors are none and take no input.
 */
export function connectorsController({ app, ui, viewer }: HandlesDependencies): HandlesController {
  let hovered: ConnectorKnob | null = null;
  let drag: KnobDrag | null = null;
  const current = () => {
    const connectors = pageConnectors(app.store.getState());
    return connectors === null
      ? null
      : { connectors, shown: shownConnectors(connectors.connectors, ui.getState().allConnectors) };
  };
  const setHovered = (knob: ConnectorKnob | null) => {
    if (!sameKnob(knob, hovered)) {
      hovered = knob;
      viewer.requestPaint();
    }
  };
  /** Slides the knob of the drag `dragged` to `slid`: the draft's connections change, unless the knob stays. */
  const slide = (dragged: KnobDrag, slid: SlidPoint) => {
    const { mode } = app.store.getState();
    if (mode.kind !== 'editFeature' || mode.draft.spec.type !== 'loft') {
      return;
    }
    const last = dragged.slid?.point;
    drag = { ...dragged, slid };
    viewer.requestPaint();
    if (last !== undefined && last.entity === slid.point.entity && last.at === slid.point.at) {
      return;
    }
    const spec = mode.draft.spec;
    const moved = movedConnections(
      spec.connections,
      dragged.connector,
      dragged.connection,
      dragged.knob.section,
      slid.point,
    );
    drag = { ...drag, connection: moved.connection };
    changeDraft(app, { ...spec, connections: moved.connections });
  };
  /** Ends the drag in progress, if one is: the store previews the draft at rest again. */
  const endDrag = () => {
    if (drag !== null) {
      drag = null;
      app.actions.setDragging(false);
      viewer.requestPaint();
    }
  };
  const unsubscribeApp = app.store.subscribe((state, previous) => {
    if (state.mode !== previous.mode) {
      viewer.requestPaint();
    }
  });
  const unsubscribeUi = ui.subscribe((state, previous) => {
    if (state.allConnectors !== previous.allConnectors) {
      viewer.requestPaint();
    }
  });
  return {
    pointerDown(input) {
      const found = current();
      if (input.button !== PRIMARY_BUTTON || found === null) {
        return false;
      }
      const knob = knobAt(viewer, found.connectors.connectors, found.shown, input.screen);
      const connector = knob === null ? undefined : found.connectors.connectors[knob.connector];
      const outline = knob === null ? undefined : found.connectors.outlines[knob.section];
      if (knob === null || connector === undefined || outline === undefined) {
        return false;
      }
      const { closed } = found.connectors;
      drag = { knob, connector, outline, closed, connection: connector.connection, slid: null };
      app.actions.setDragging(true);
      setHovered(knob);
      return true;
    },
    pointerMove(input) {
      const found = current();
      if (drag === null) {
        const knob = found === null ? null : knobAt(viewer, found.connectors.connectors, found.shown, input.screen);
        setHovered(knob);
        return knob !== null;
      }
      const slid = slidTo(viewer, drag.outline, drag.closed, input.screen);
      if (slid !== null) {
        slide(drag, slid);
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
      const connectors = found?.connectors.connectors ?? [];
      // The dragged connector in the answer shown: that of its connection once the answer has it, else the one grabbed
      // while the answer has its index, else as it was grabbed (an answer without connectors).
      const dragged = drag?.connection ?? null;
      const answered = dragged === null ? -1 : connectors.findIndex((c) => c.connection === dragged);
      const grabbed = drag === null ? null : answered >= 0 ? answered : drag.knob.connector;
      const emphasized = grabbed ?? hovered?.connector ?? null;
      for (const index of found?.shown ?? []) {
        const connector = connectors[index];
        if (connector === undefined || index === grabbed) {
          continue;
        }
        const color =
          index === emphasized ? MARK_HOVER_COLOR : connector.connection === null ? CONNECTOR_COLOR : CONNECTION_COLOR;
        paintConnector(overlay, connector, color);
      }
      if (drag !== null && grabbed !== null) {
        paintConnector(overlay, connectors[grabbed] ?? drag.connector, MARK_HOVER_COLOR);
        if (drag.slid !== null) {
          paintKnob(overlay.context, drag.slid.screen, MARK_HOVER_COLOR);
        }
      }
    },
    dragging: () => drag !== null,
    hoveredObject: () => null,
    dispose() {
      endDrag();
      unsubscribeApp();
      unsubscribeUi();
    },
  };
}
