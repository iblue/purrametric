// The handles of the open Freeform page in the 3D view: the nets the kernel reports with the preview, and what a drag of
// them does. A click on a control point picks it, a click on a line of a net its row, a box drawn from beside the nets
// what lies in it; with the modifier that extends a selection each adds or takes away. A drag of a picked control point
// pushes along the normal of the face (in the axes of the world: in the plane the view sees broadest), one of an arrow
// or a square of the manipulator along its axes; Shift makes it ten times finer. A drag of a diamond slides a control
// point an edge binds along the derivative across the edge and sets the tension or the fullness of the edge.
//
// A drag is one stroke: every step of it changes the draft, from what it was at the press, by the whole way of the
// pointer, and the kernel builds the net. Once the drag ended and the kernel answered, the layer it reported takes the
// place of the stroke. Where the kernel cannot build the net, e.g. because it folds, the stroke is taken back. While B is
// held the view shows the faces as they were before the feature.
import type { ErrorView, Revived } from '@purrametric/protocol';
import type { AppState, Spec } from '@purrametric/store';
import type { OverlayContext, ScreenPoint, Vec3 } from '@purrametric/viewer/api';

import {
  type Component,
  COMPONENT_AXES,
  type Entry,
  type FaceNet,
  freeformReportOf,
  type FreeformReport,
  type FreeformSpec,
  MIN_TENSION,
  NEUTRAL_TENSION,
  newEntry,
  settled,
  withComponent,
  withEdge,
  withStroke,
} from '../features/freeform';
import { ESCAPE_KEY } from '../commands/command';
import { type FreeformTools, PAGE_FREEFORM_TOOLS } from '../features/freeform-tools';
import { changeDraft } from '../features/pages';
import { onSteps } from '../features/stepping';
import { formatRoundedEntry, translate } from '../i18n/i18n';
import { roundStep } from '../round-step';
import { type PointerInput, PRIMARY_BUTTON } from './controller';
import { FINE_SHARE, type FinePointer, followFine } from './fine-drag';
import { looksBack } from './look-back';
import {
  boxed,
  faceIndex,
  freeOf,
  netFrame,
  type NetHit,
  netHitAt,
  netPoint,
  pageNets,
  type PageNets,
  pickedAfter,
  pickedNet,
  type PickedPoints,
  type Role,
  roleOf,
  sameHit,
  type SlideKind,
} from './freeform-net';
import { paintNeedles, paintNets } from './freeform-paint';
import { hideHandleValue, showHandleValue } from './handle-value';
import type { HandlesController, HandlesDependencies } from './handles';
import {
  type Handle,
  handleAt,
  type ManipulatorFrame,
  moveAlong,
  type Projection,
  sameHandle,
  screenPerMillimetre,
  shownHandles,
  type Vec,
} from './manipulator';
import { changedComponents, draggedOffset, knobPlane, type Offset, type OffsetDrag, shifting } from './offset-drag';

/** How far the pointer goes from a press beside the nets before it draws a box, in CSS pixels: past a shaky click. */
const BOX_FROM_PX = 4;

/** The step of a tension and a fullness a drag sets: a hundredth, which moves a row by less than a pixel mostly. */
const JOINT_STEP = 0.01;

/** The axis of the frame of the surface along its outward normal. */
const NORMAL_AXIS = 2;

/** A drag of the picked control points: what the draft was, and the move it adds to it. */
interface MoveDrag extends OffsetDrag {
  readonly kind: 'move';
  readonly before: FreeformSpec;
  /** The move, by no offset. */
  readonly entry: Entry;
  readonly pointer: FinePointer;
}

/** A move a drag made, for which the user can type a length. */
type MadeMove = Pick<MoveDrag, 'entry' | 'before' | 'frame' | 'handle'>;

/** A drag of a control point that slides. */
interface SlideDrag {
  readonly kind: 'slide';
  readonly before: FreeformSpec;
  readonly role: Extract<Role, { kind: 'slide' }>;
  /** The value at the press. */
  readonly from: number;
  /** What the value grows by per millimetre of the way. */
  readonly perMillimetre: number;
  /** The control point with the direction it slides in as its first axis. */
  readonly frame: ManipulatorFrame;
  readonly grab: ScreenPoint;
  readonly pointer: FinePointer;
}

/** A press beside the nets, which becomes a box once the pointer went `BOX_FROM_PX`. */
interface BoxDrag {
  readonly kind: 'box';
  readonly from: ScreenPoint;
  readonly to: ScreenPoint;
  readonly toggle: boolean;
}

/** What the pointer drags. */
type NetDrag = MoveDrag | SlideDrag | BoxDrag;

/** What the draft of the open Freeform page is; none without one. */
function openSpec(state: Pick<AppState, 'mode'>): FreeformSpec | null {
  const { mode } = state;
  return mode.kind === 'editFeature' && mode.draft.spec.type === 'freeform' ? mode.draft.spec : null;
}

/**
 * The error with which the kernel failed or refused the preview of the open page, or none; none while the answer to the
 * last change is still on its way.
 */
function failureOf(state: Pick<AppState, 'mode'>): Revived<ErrorView> | null {
  const { mode } = state;
  if (mode.kind !== 'editFeature') {
    return null;
  }
  const { preview } = mode.draft;
  if (preview.status === 'refused') {
    return preview.error.type === 'refused' ? preview.error.error : null;
  }
  return preview.status === 'shown' && preview.feature?.status.type === 'failed' ? preview.feature.status.error : null;
}

/** The difference `a − b`. */
function between(a: Vec3, b: Vec3): Vec {
  return [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
}

/** The point `way` mm along the axes of `frame` from its origin. */
function pointAt({ origin, axes: [x, y, z] }: ManipulatorFrame, way: Offset): Vec {
  const along = (k: Component) => origin[k] + x[k] * way[0] + y[k] * way[1] + z[k] * way[2];
  return [along(0), along(1), along(2)];
}

/** The length of a vector. */
function lengthOf(v: Vec): number {
  return Math.hypot(v[0], v[1], v[2]);
}

/** `entry` moved by `offset`. */
function movedBy(entry: Entry, offset: Offset): Entry {
  return COMPONENT_AXES.reduce((next, { c }) => withComponent(next, c, offset[c]), entry);
}

/** A tension or a fullness as a drag or an entry may set it. */
function heldValue(sets: SlideKind, value: number): number {
  return sets === 'tension' ? Math.max(value, MIN_TENSION) : value;
}

/** The parameters with the tension or the fullness of the edges of `role` set to `value`. */
function withSlide(spec: FreeformSpec, role: SlideDrag['role'], value: number): FreeformSpec {
  return role.edges.reduce((next, edge) => withEdge(next, edge, { [role.sets]: heldValue(role.sets, value) }), spec);
}

/**
 * The handle of the manipulator a drag of a picked control point stands for: along the normal in the axes of the
 * surface, unless it is seen nearly end on; else the plane the view sees broadest.
 */
function knobHandle(project: Projection, frame: ManipulatorFrame, axes: FreeformTools['frame'], pixel: number): Handle {
  const normal = shownHandles(project, frame, pixel).find(
    ({ handle }) => handle.kind === 'move' && handle.axis === NORMAL_AXIS,
  );
  return axes === 'surface' && normal !== undefined ? normal.handle : knobPlane(project, frame);
}

/** The drag of the control point `node` of `net`, which slides as `role` says; none where its direction has no length. */
function slideOf(
  found: PageNets,
  net: FaceNet,
  node: number,
  role: SlideDrag['role'],
  grab: ScreenPoint,
): SlideDrag | null {
  const [first, second, at] = [net.nodes[role.arm[0]], net.nodes[role.arm[1]], net.nodes[node]];
  const [edge] = role.edges;
  if (first === undefined || second === undefined || at === undefined || edge === undefined) {
    return null;
  }
  const arm = between(second, first);
  const length = lengthOf(arm);
  if (length === 0) {
    return null;
  }
  const asked = found.spec.edges.find((condition) => condition.edge === edge.edge);
  const from = role.sets === 'tension' ? (asked?.tension ?? NEUTRAL_TENSION) : (asked?.fullness ?? 0);
  const direction: Vec = [arm[0] / length, arm[1] / length, arm[2] / length];
  return {
    kind: 'slide',
    before: found.spec,
    role,
    from,
    // The arm is as long as the tension times the one the face has; the fullness counts in arms.
    perMillimetre: (role.sets === 'tension' ? from : 1) / length,
    frame: { origin: at, axes: [direction, direction, direction] },
    grab,
    pointer: followFine(grab),
  };
}

/**
 * The nets of the open Freeform page as handles (see the head of the module): drawn on the overlay, what is under the
 * pointer emphasized. The picked control points and the settings of the drags are those of `UiState.freeform`. The drag
 * tells the store while it lasts (`setDragging`), which previews coarse meanwhile. How far a drag went stands beside it
 * as a value that can be typed (see `showHandleValue`), until the draft changes otherwise.
 *
 * # Preconditions
 * None; without a Freeform's page the nets are none and take no input.
 */
export function freeformNetsController({ app, ui, viewer }: HandlesDependencies): HandlesController {
  let hovered: NetHit | null = null;
  let hotHandle: Handle | null = null;
  let drag: NetDrag | null = null;
  /** The nets the kernel reported last, which a drag goes on with while the kernel cannot build the net. */
  let last: FreeformReport | null = null;
  /** The parameters whose value stands beside the handle, or none without one. */
  let valued: Spec | null = null;
  /** Whether a stroke ended or was typed whose answer decides whether it stands. */
  let undecided = false;
  /** The size of a CSS pixel on the model, as the last frame the viewer drew told it. */
  let pixel = 1;
  const stopPixel = viewer.onPixelSize((size) => {
    pixel = size;
  });
  const project: Projection = (point) => viewer.project(point);
  const tools = () => ui.getState().freeform;
  const setTools = (change: Partial<FreeformTools>) => ui.setState({ freeform: { ...tools(), ...change } });

  /** The nets that take input now: none while they are hidden or the input of the page is shown. */
  const current = (): PageNets | null => {
    const { mode } = app.store.getState();
    const compared = mode.kind === 'editFeature' && mode.draft.compared === true;
    return compared || !tools().net ? null : pageNets(app.store.getState());
  };
  const setHovered = (hit: NetHit | null, handle: Handle | null) => {
    if (!sameHit(hit, hovered) || !(handle === hotHandle || sameHandle(handle, hotHandle))) {
      viewer.requestPaint();
    }
    hovered = hit;
    hotHandle = handle;
  };
  const pick = (picked: PickedPoints | null) => {
    setTools({ picked });
    viewer.requestPaint();
  };
  /** Changes the parameters of the page as a step of a drag or of a typed value. */
  const change = (spec: FreeformSpec) => {
    valued = spec;
    changeDraft(app, spec);
  };
  const dropValue = () => {
    valued = null;
    hideHandleValue(ui);
  };

  /** The frame of the manipulator at the picked control points, or none. */
  const manipulatorFrame = (report: FreeformReport): ManipulatorFrame | null => {
    const { picked, frame } = tools();
    const net = pickedNet(report, picked);
    return net === null || picked === null ? null : netFrame(net, picked.nodes, frame);
  };

  /** Shows how far the move `drag` went, or lets the user type it once it ended. */
  const showMove = (move: MadeMove, offset: Offset, ended: boolean) => {
    const { entry, before, frame, handle } = move;
    const [single, second] = changedComponents(handle);
    if (single === undefined) {
      return;
    }
    const value = second === undefined ? offset[single] : lengthOf(offset);
    const typed = (wanted: number) => {
      // An arrow moves one component, a square two, whose direction stays.
      const to = (c: Component) => (second === undefined ? (c === single ? wanted : 0) : offset[c] * (wanted / value));
      const next: Offset = [to(0), to(1), to(2)];
      app.actions.undoDraft();
      undecided = true;
      change(withStroke(before, { type: 'move', entry: movedBy(entry, next) }));
      showMove(move, next, true);
    };
    showHandleValue(ui, {
      label: 'freeform.moved',
      unit: 'length',
      value,
      range: second === undefined ? 'any' : 'positive',
      at: pointAt(frame, offset),
      apply: ended ? typed : null,
    });
  };

  /** Shows the value the slide `drag` set, or lets the user type it once it ended. */
  const showSlide = (slide: SlideDrag, value: number, ended: boolean) => {
    const { sets } = slide.role;
    showHandleValue(ui, {
      label: sets === 'tension' ? 'freeform.tension' : 'freeform.fullness',
      unit: 'factor',
      value,
      range: sets === 'tension' ? 'positive' : 'any',
      at: slide.frame.origin,
      apply: ended
        ? (wanted) => {
            app.actions.undoDraft();
            undecided = true;
            change(withSlide(slide.before, slide.role, wanted));
            showSlide(slide, heldValue(sets, wanted), true);
          }
        : null,
    });
  };

  /** The drag of the picked control points of `net` by `handle`. */
  const moveOf = (found: PageNets, net: FaceNet, handle: Handle, grab: ScreenPoint): MoveDrag | null => {
    const { picked, frame: axes, falloff } = tools();
    const face = faceIndex(found, net);
    const frame = picked === null ? null : netFrame(net, picked.nodes, axes);
    if (picked === null || frame === null || face === null) {
      return null;
    }
    const points = picked.nodes.map((node) => netPoint(net, node));
    const entry = newEntry(found.spec, face, points, { frame: axes, falloff });
    return {
      kind: 'move',
      before: found.spec,
      entry,
      handle,
      frame,
      grab,
      offset: [0, 0, 0],
      pointer: followFine(grab),
    };
  };

  /** Follows the pointer with the drag of a move or a slide. */
  const follow = (dragged: MoveDrag | SlideDrag, input: PointerInput) => {
    const at = dragged.pointer.move(input.screen, input.fine);
    const share = input.fine ? FINE_SHARE : 1;
    if (dragged.kind === 'move') {
      const offset = draggedOffset(project, dragged, at, roundStep(pixel * share));
      if (offset !== null) {
        const still = offset.every((way) => way === 0);
        change(
          still ? dragged.before : withStroke(dragged.before, { type: 'move', entry: movedBy(dragged.entry, offset) }),
        );
        reached = { kind: 'move', offset };
        showMove(dragged, offset, false);
      }
      return;
    }
    const axis = screenPerMillimetre(project, dragged.frame, 0);
    if (axis !== null && Math.hypot(axis.x, axis.y) > 0) {
      const way = moveAlong(axis, dragged.grab, at) * dragged.perMillimetre;
      const value = heldValue(dragged.role.sets, onSteps(dragged.from + way, JOINT_STEP * share));
      change(withSlide(dragged.before, dragged.role, value));
      reached = { kind: 'slide', value };
      showSlide(dragged, value, false);
    }
  };
  /** Where the drag of a move or a slide got to, none before it moved. */
  let reached:
    { readonly kind: 'move'; readonly offset: Offset } | { readonly kind: 'slide'; readonly value: number } | null =
    null;

  /** Ends the drag in progress, if one is: a stroke waits for its answer, a box picks what lies in it. */
  const endDrag = () => {
    const ended = drag;
    drag = null;
    if (ended === null) {
      return;
    }
    if (ended.kind === 'box') {
      const found = current();
      const far = Math.hypot(ended.to.x - ended.from.x, ended.to.y - ended.from.y) >= BOX_FROM_PX;
      const inside = far && found !== null ? boxed(project, found.report, ended) : null;
      const before = tools().picked;
      if (inside !== null) {
        pick(pickedAfter(before, inside.face, inside.nodes, ended.toggle));
      } else if (!ended.toggle) {
        pick(null);
      }
    } else {
      if (reached !== null) {
        undecided = true;
        if (ended.kind === 'move' && reached.kind === 'move') {
          showMove(ended, reached.offset, true);
        } else if (ended.kind === 'slide' && reached.kind === 'slide') {
          showSlide(ended, reached.value, true);
        }
      }
      reached = null;
      app.actions.setDragging(false);
    }
    viewer.requestPaint();
  };

  /** Puts the reported layers in the place of answered strokes, or takes a stroke back that the kernel cannot build. */
  const decide = () => {
    const state = app.store.getState();
    const spec = openSpec(state);
    const { mode } = state;
    const answered =
      mode.kind === 'editFeature' && (mode.draft.preview.status === 'shown' || mode.draft.preview.status === 'refused');
    if (drag !== null || spec === null || !answered) {
      return;
    }
    const error = failureOf(state);
    if (error !== null) {
      if (undecided) {
        undecided = false;
        dropValue();
        app.actions.undoDraft();
        app.actions.notify('error', { kind: 'moveTakenBack', error });
      }
      return;
    }
    undecided = false;
    const report = freeformReportOf(state);
    const summed = report === null ? null : settled(spec, report);
    if (summed !== null) {
      valued = valued === spec ? summed : valued;
      app.actions.settleDraft(summed);
    }
  };

  const unsubscribe = app.store.subscribe((state, previous) => {
    if (state.mode === previous.mode) {
      return;
    }
    const spec = openSpec(state);
    if (spec === null) {
      if (openSpec(previous) !== null) {
        drag = null;
        reached = null;
        undecided = false;
        last = null;
        dropValue();
        setHovered(null, null);
        setTools(PAGE_FREEFORM_TOOLS);
      }
      return;
    }
    // A stroke of a tool of the page, whose answer decides as that of a drag does.
    const before = openSpec(previous);
    undecided ||= drag === null && (spec.strokes?.length ?? 0) > (before?.strokes?.length ?? 0);
    if (spec !== valued && drag === null && ui.getState().handleValue !== null) {
      dropValue();
    }
    const report = freeformReportOf(state);
    const { picked } = tools();
    if (report !== null) {
      const net = pickedNet(report, picked);
      const was = last?.faces.find((face) => face.face === picked?.face);
      last = report;
      if (picked !== null && (net === null || (was !== undefined && was.counts.some((n, k) => n !== net.counts[k])))) {
        setTools({ picked: null });
      }
    }
    viewer.requestPaint();
    // Not within the notification of the store, whose other listeners would hear of the later change first.
    queueMicrotask(decide);
  });
  const unsubscribeTools = ui.subscribe((state, previous) => {
    if (state.freeform !== previous.freeform || state.locale !== previous.locale) {
      viewer.requestPaint();
    }
  });

  /** What of the nets and the manipulator lies under the pointer: a control point goes first, a line last. */
  const under = (
    found: PageNets,
    screen: ScreenPoint,
  ): { readonly hit: NetHit | null; readonly handle: Handle | null } => {
    const hit = netHitAt(project, found.report, screen);
    if (hit?.kind === 'node') {
      return { hit, handle: null };
    }
    const frame = manipulatorFrame(found.report);
    const handle = frame === null ? null : handleAt(shifting(shownHandles(project, frame, pixel)), screen);
    return handle === null ? { hit, handle } : { hit: null, handle };
  };

  /** Whether a press where nothing of the nets lies is for the active field of the page: an object it takes is there. */
  const forField = (found: PageNets, screen: ScreenPoint): boolean => {
    const hit = viewer.pick(screen);
    return hit !== null && !(hit.kind === 'face' && found.spec.faces.includes(hit.name));
  };

  /** Begins what a press on a control point or a line of a net does. */
  const pressNet = (found: PageNets, hit: NetHit, input: PointerInput) => {
    const { net } = hit;
    const role = hit.kind === 'node' ? roleOf(net, hit.node) : null;
    if (hit.kind === 'node' && role?.kind === 'slide') {
      drag = slideOf(found, net, hit.node, role, input.screen);
      return;
    }
    const nodes = hit.kind === 'node' ? [hit.node] : freeOf(net, hit.line.nodes);
    const { picked } = tools();
    const already = picked?.face === net.face && nodes.every((node) => picked.nodes.includes(node));
    if (input.toggle || !already) {
      pick(pickedAfter(picked, net.face, nodes, input.toggle));
    }
    const frame = input.toggle ? null : manipulatorFrame(found.report);
    drag = frame === null ? null : moveOf(found, net, knobHandle(project, frame, tools().frame, pixel), input.screen);
  };

  return {
    pointerDown(input) {
      const found = current();
      if (input.button !== PRIMARY_BUTTON || found === null) {
        return false;
      }
      const { hit, handle } = under(found, input.screen);
      const net = pickedNet(found.report, tools().picked);
      if (handle !== null && net !== null) {
        drag = moveOf(found, net, handle, input.screen);
      } else if (hit !== null && !(hit.kind === 'line' && forField(found, input.screen))) {
        pressNet(found, hit, input);
      } else if (forField(found, input.screen)) {
        return false;
      } else {
        drag = { kind: 'box', from: input.screen, to: input.screen, toggle: input.toggle };
      }
      if (drag !== null && drag.kind !== 'box') {
        app.actions.setDragging(true);
      }
      setHovered(hit, handle);
      viewer.requestPaint();
      return true;
    },
    pointerMove(input) {
      if (drag === null) {
        const found = current();
        const { hit, handle } = found === null ? { hit: null, handle: null } : under(found, input.screen);
        const line = hit?.kind === 'line' && found !== null && forField(found, input.screen);
        setHovered(line ? null : hit, handle);
        return handle !== null || (hit !== null && !line);
      }
      if (drag.kind === 'box') {
        drag = { ...drag, to: input.screen };
        viewer.requestPaint();
      } else if (reached !== null || input.screen.x !== drag.grab.x || input.screen.y !== drag.grab.y) {
        follow(drag, input);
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
      setHovered(null, null);
    },
    wheel: () => false,
    keyDown({ key }) {
      if (current() !== null && looksBack(key)) {
        app.actions.setCompared(true);
        return true;
      }
      const given = current() !== null && tools().picked !== null && key === ESCAPE_KEY;
      if (given) {
        pick(null);
      }
      return given;
    },
    keyUp({ key }) {
      if (looksBack(key)) {
        app.actions.setCompared(false);
      }
    },
    paint(overlay: OverlayContext) {
      const { picked, net, needles, frame } = tools();
      const { mode } = app.store.getState();
      const spec = openSpec(app.store.getState());
      const report = spec === null ? null : (freeformReportOf(app.store.getState()) ?? (drag === null ? null : last));
      if (report === null || (mode.kind === 'editFeature' && mode.draft.compared === true)) {
        return;
      }
      if (needles) {
        const { locale } = ui.getState();
        paintNeedles(overlay, report, (distance, scale) =>
          translate(locale, scale === 1 ? 'freeform.farthest' : 'freeform.farthestScaled', {
            n0: formatRoundedEntry(locale, distance),
            n1: scale,
          }),
        );
      }
      if (net) {
        const shaped = pickedNet(report, picked);
        const at = shaped === null || picked === null ? null : netFrame(shaped, picked.nodes, frame);
        paintNets(overlay, report, {
          picked,
          hovered,
          manipulator:
            at === null ? null : { frame: at, hovered: hotHandle, dragged: drag?.kind === 'move' ? drag.handle : null },
          box: drag?.kind === 'box' ? drag : null,
        });
      }
    },
    dragging: () => drag !== null,
    hoveredObject: () => null,
    dispose() {
      drag = null;
      app.actions.setDragging(false);
      dropValue();
      stopPixel();
      unsubscribe();
      unsubscribeTools();
    },
  };
}
