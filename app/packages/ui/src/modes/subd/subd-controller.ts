// The controller of the open cage in the 3D view: it keeps the viewer's cage layer in step with the cage the store holds,
// lets the pointer find the elements of the kinds that are on (hover, click, toggling click, double-click on an edge or a
// face for its loop, rectangle on empty space or with a key that extends the selection), hands a press on a handle and the
// drag of an element to the manipulator, keeps the preview of the chosen tool in step, shows the shape before the last
// change while a key is held, and ends the tool and clears the selection on Escape. Keys of the display and the tool
// Delete are the shortcuts of their commands.
import type { Revived, SubdElement, SubdKinds } from '@purrametric/protocol';
import type { CagePickKind, OverlayContext, PickKind, ScreenPoint, ScreenRectangle } from '@purrametric/viewer/api';
import { staysClick } from '@purrametric/viewer/api';

import {
  type ControllerDependencies,
  hitName,
  type KeyInput,
  type ModeController,
  type PointerInput,
  PRIMARY_BUTTON,
} from '../controller';
import { CageFeed, PICK_KINDS } from './cage-feed';
import { followInfluence } from './influence';
import { createManipulator, showsHandle } from './manipulator-controller';
import { selectBy } from './queries';
import { leaveFields, pickableByTool, pickIntoTool } from './tool-fields';
import { applyTool, endTool, followPreview } from './tool-run';

/** The colour of the rectangle of a box selection: the selection's own. */
export const BOX_FILL = 'rgba(59, 130, 246, 0.12)';
export const BOX_STROKE = 'rgba(59, 130, 246, 0.9)';

/** The width of the outline of the rectangle of a box selection, in CSS pixels. */
export const BOX_LINE_WIDTH = 1;

/** The key that shows the shape before the last change while it is held: B, for before. */
export const LOOK_BACK_KEY = 'b';

/** Whether a key is that of `LOOK_BACK_KEY`, whatever Shift makes of it. */
function looksBack(key: string): boolean {
  return key.toLowerCase() === LOOK_BACK_KEY;
}

/** The kinds of elements a click finds for the kinds that are on, nearest in the order vertices, edges, faces. */
export function pickKindsOf(kinds: SubdKinds): readonly CagePickKind[] {
  return [
    ...(kinds.vertices ? [PICK_KINDS.vertex] : []),
    ...(kinds.edges ? [PICK_KINDS.edge] : []),
    ...(kinds.faces ? [PICK_KINDS.face] : []),
  ];
}

/** The rectangle between two screen positions, its sides ordered. */
export function rectangleBetween(a: ScreenPoint, b: ScreenPoint): ScreenRectangle {
  return { left: Math.min(a.x, b.x), top: Math.min(a.y, b.y), right: Math.max(a.x, b.x), bottom: Math.max(a.y, b.y) };
}

/** The elements of the ids of the viewer's hits of one kind, as the feed knows them; ids it does not know are left out. */
function elementsOfHits(feed: CageFeed, kind: CagePickKind, ids: readonly number[]): readonly Revived<SubdElement>[] {
  return ids.flatMap((id) => {
    const element = feed.elementOf(kind, id);
    return element === null ? [] : [element];
  });
}

/** A press of the left button that has not been released: where it began, and whether it extends the selection. */
interface Press {
  readonly at: ScreenPoint;
  readonly toggle: boolean;
  /** The press on a handle of the manipulator, which a drag starts with; none beside the handles. */
  readonly handle: PointerInput | null;
  /** The element under the press, which a drag moves; none beside the cage, and where a drag is a rectangle. */
  readonly element: Revived<SubdElement> | null;
  /** The pointer after it left the tolerance of a click: the corner opposite the press of the rectangle. */
  rectangle: ScreenPoint | null;
}

/**
 * The controller of the SubD mode.
 *
 * # Preconditions
 * The mode is `subd` and the store holds the open cage.
 */
export function subdController(dependencies: ControllerDependencies): ModeController {
  const { app, ui, viewer } = dependencies;
  const feed = new CageFeed(viewer);
  const manipulator = createManipulator(app, ui, viewer);
  const stopPreview = followPreview(app);
  const stopInfluence = followInfluence(app, ui, (influence) => {
    feed.setInfluence(influence);
    viewer.requestPaint();
  });
  let press: Press | null = null;
  /** The faces clicked, the last last: a double-click on a face joins the face before it. */
  const clickedFaces: Revived<SubdElement>[] = [];
  /** Whether the camera has been fitted to a cage that has elements, once. */
  let fitted = false;

  const kinds = (): readonly CagePickKind[] =>
    pickKindsOf(app.store.getState().subd?.kinds ?? { vertices: false, edges: false, faces: false });

  const sync = () => {
    const open = app.store.getState().subd;
    feed.sync(open);
    if (open?.tool === null && ui.getState().activeField !== null) {
      // The tool is over (applied, or ended elsewhere): no field takes picks any more.
      leaveFields(ui);
    }
    if (!fitted && open !== null && open.held.cage.vertices.size > 0) {
      fitted = true;
      viewer.fit();
    }
    viewer.requestPaint();
  };
  sync();
  const unsubscribe = app.store.subscribe(sync);
  viewer.setAltPressTaken((at) => manipulator.takes(at));

  /** The element of the cage under a position among the kinds that are on, or none. */
  const elementAt = (at: ScreenPoint): Revived<SubdElement> | null => {
    const hit = viewer.pickCage(at, kinds());
    return hit === null ? null : feed.elementOf(hit.kind, hit.id);
  };

  /** The elements in a rectangle among the kinds that are on, hidden ones too: the model does not hide from a box. */
  const elementsIn = (rectangle: ScreenRectangle): readonly Revived<SubdElement>[] => {
    const hits = viewer.pickCageBox(rectangle, kinds());
    return [
      ...elementsOfHits(feed, PICK_KINDS.vertex, hits.vertices),
      ...elementsOfHits(feed, PICK_KINDS.edge, hits.edges),
      ...elementsOfHits(feed, PICK_KINDS.face, hits.faces),
    ];
  };

  /**
   * The object of the model under a position that the active field of the chosen tool takes, or none: the 3D view picks
   * only the kinds of that field, so what it finds is one.
   */
  const pickedByField = (at: ScreenPoint) => (pickableByTool(app, ui).length === 0 ? null : viewer.pick(at));

  /**
   * The element a press at a position can drag: one of the cage where the handle can move it and no field takes picks of
   * the model. With a key that extends the selection a drag is a rectangle, also over the cage.
   */
  const draggableAt = (input: PointerInput): Revived<SubdElement> | null =>
    input.toggle || !manipulator.dragsElements() || pickableByTool(app, ui).length > 0 ? null : elementAt(input.screen);

  /** Makes a clicked element the selection, or takes it into it or out of it. */
  const select = (element: Revived<SubdElement>, toggle: boolean) => {
    if (element.kind === 'face') {
      clickedFaces.push(element);
    }
    if (toggle) {
      app.actions.toggleSubdSelected(element);
    } else {
      app.actions.setSubdSelection([element]);
    }
  };

  const hover = (elements: readonly Revived<SubdElement>[]) => {
    const now = app.store.getState().subd?.hovered ?? [];
    if (elements.length !== now.length || elements.some((element, i) => element !== now[i])) {
      app.actions.setSubdHover(elements);
    }
  };

  return {
    // The cage has its own picking; of the model only what the active field of the chosen tool takes is picked.
    pickable: (): readonly PickKind[] => pickableByTool(app, ui),

    pointerDown(input: PointerInput) {
      if (input.button !== PRIMARY_BUTTON) {
        return;
      }
      if (manipulator.takes(input.screen)) {
        // Without a drag it is a click on what lies under the handle.
        press = { at: input.screen, toggle: input.toggle, handle: input, element: null, rectangle: null };
        return;
      }
      const hit = pickedByField(input.screen);
      if (hit !== null && pickIntoTool(app, ui, hit)) {
        return;
      }
      press = { at: input.screen, toggle: input.toggle, handle: null, element: draggableAt(input), rectangle: null };
    },

    pointerMove(input: PointerInput) {
      if (press === null && manipulator.pointerMove(input)) {
        hover([]);
        return;
      }
      if (press !== null) {
        if (press.rectangle === null && staysClick(press.at, input.screen)) {
          return;
        }
        if (press.handle !== null) {
          manipulator.pointerDown(press.handle);
          press = null;
          manipulator.pointerMove(input);
        } else if (press.element !== null) {
          const { element, at } = press;
          press = null;
          hover([]);
          manipulator.dragElement(element, at, input);
        } else {
          press.rectangle = input.screen;
          viewer.requestPaint();
        }
        return;
      }
      const object = pickedByField(input.screen);
      if (object !== null) {
        // What the field would take is emphasized; the cage under it is not.
        app.actions.setHover(hitName(object));
        hover([]);
        return;
      }
      if (app.store.getState().hover !== null) {
        app.actions.setHover(null);
      }
      const element = elementAt(input.screen);
      hover(element === null ? [] : [element]);
    },

    pointerUp(input: PointerInput) {
      if (manipulator.pointerUp()) {
        return;
      }
      const pressed = press;
      press = null;
      if (pressed === null || input.button !== PRIMARY_BUTTON) {
        return;
      }
      if (pressed.rectangle !== null) {
        const found = elementsIn(rectangleBetween(pressed.at, pressed.rectangle));
        if (pressed.toggle) {
          app.actions.addSubdSelection(found);
        } else {
          app.actions.setSubdSelection(found);
        }
        viewer.requestPaint();
        return;
      }
      const element = elementAt(pressed.at);
      if (element === null) {
        if (!pressed.toggle && pressed.handle === null) {
          app.actions.setSubdSelection([]);
        }
        return;
      }
      if (pressed.element !== null && !showsHandle(app.store.getState().subd)) {
        // What a tool that adds a component shows is made by the click on it, which then selects as any other.
        void applyTool(app).then(() => select(element, false));
      } else {
        select(element, pressed.toggle);
      }
    },

    doubleClick(input: PointerInput) {
      const element = elementAt(input.screen);
      if (element === null) {
        return;
      }
      const how = input.toggle ? 'extend' : 'replace';
      if (element.kind === 'edge') {
        void selectBy(app, [{ type: 'loop', edge: element }], how);
      } else if (element.kind === 'face') {
        // The two clicks of the double-click selected the face; the face before them is the other one of the pair.
        const before = clickedFaces
          .toReversed()
          .find((face) => face.number !== element.number || face.image !== element.image);
        if (before !== undefined) {
          void selectBy(app, [{ type: 'faceLoop', first: before, second: element }], how);
        }
      }
    },

    pointerLeave() {
      press = null;
      manipulator.pointerLeave();
      hover([]);
      if (app.store.getState().hover !== null) {
        app.actions.setHover(null);
      }
      viewer.requestPaint();
    },

    wheel: () => false,

    keyDown(input: KeyInput) {
      if (looksBack(input.key)) {
        app.actions.lookBackSubd(true);
        return true;
      }
      if (input.key !== 'Escape') {
        return false;
      }
      if (manipulator.cancel()) {
        return true;
      }
      if (press?.handle != null) {
        press = null;
        return true;
      }
      const open = app.store.getState().subd;
      if (ui.getState().activeField !== null && pickableByTool(app, ui).length > 0) {
        // The field gives the pointer back to the cage.
        leaveFields(ui);
        return true;
      }
      if (open?.tool != null) {
        void endTool(app, ui);
        return true;
      }
      if (open !== null && open.selection.size > 0) {
        app.actions.setSubdSelection([]);
        return true;
      }
      return false;
    },

    keyUp(input: KeyInput) {
      if (looksBack(input.key)) {
        app.actions.lookBackSubd(false);
      }
    },

    paint(overlay: OverlayContext) {
      manipulator.paint(overlay);
      if (press?.rectangle != null) {
        const { left, top, right, bottom } = rectangleBetween(press.at, press.rectangle);
        const { context } = overlay;
        context.save();
        context.fillStyle = BOX_FILL;
        context.strokeStyle = BOX_STROKE;
        context.lineWidth = BOX_LINE_WIDTH;
        context.fillRect(left, top, right - left, bottom - top);
        context.strokeRect(left, top, right - left, bottom - top);
        context.restore();
      }
    },

    dispose() {
      unsubscribe();
      stopPreview();
      stopInfluence();
      manipulator.dispose();
      leaveFields(ui);
      app.actions.setHover(null);
      viewer.setAltPressTaken(null);
      feed.sync(null);
      viewer.requestPaint();
    },
  };
}
