// The controller of the 3D view while a page of the assembly is open: a click puts what it picks into the page (a
// component as a seed or to move, a face or a base plane as a direction, a plane or the reference of a mate, the next
// empty reference of a mate taking the picks then), or, on the page Insert Component, places the chosen component
// where the kernel finds the point under the pointer; while one is chosen it follows the pointer there. On the pages
// that move components the handles of a motion come first: a drag of one ends in a request that moves the component or
// adds a step to the exploded view.
import type { App, AssemblyPage } from '@purrametric/store';
import { emphasisCssColor, type OverlayContext, type PickHit } from '@purrametric/viewer/api';
import type { StoreApi } from 'zustand/vanilla';

import { type ControllerDependencies, type ModeController, PRIMARY_BUTTON } from '../modes/controller';
import type { UiState } from '../ui-store';
import { createGizmo } from './gizmo';
import {
  closeAssemblyPage,
  explodeMotion,
  explodeRequest,
  fieldAfterPick,
  gizmoFrame,
  moveRequest,
  pickableOn,
  pickedInto,
  placeRequest,
  placingDefinition,
} from './pages';
import { placedComponent } from './shown';

/** The radius of the mark where a component being placed goes, in CSS pixels. */
const PLACE_MARK_RADIUS = 5;

/** The length of the arms of that mark beyond its circle, in CSS pixels. */
const PLACE_MARK_ARM = 4;

/** The page of the assembly that is open, if one is. */
function openPage(app: App): AssemblyPage | null {
  const { mode } = app.store.getState();
  return mode.kind === 'assembly' ? mode.page : null;
}

/** Inserts the component of the page where a click placed it, and closes the page once the kernel did. */
async function place(app: App, ui: StoreApi<UiState>, hit: PickHit | null): Promise<boolean> {
  const page = openPage(app);
  const request = page === null ? null : placeRequest(page, hit);
  if (request === null) {
    return false;
  }
  if (await app.actions.assemblyRequest(request)) {
    closeAssemblyPage(app, ui);
  }
  return true;
}

/** Draws the mark where the component being placed goes: a circle with four arms, in the colour of the hover. */
function paintPlaceMark(overlay: OverlayContext, ui: StoreApi<UiState>) {
  const placing = ui.getState().placing;
  const at = placing === null ? null : overlay.project(placing.at);
  if (at === null) {
    return;
  }
  const { context } = overlay;
  const reach = PLACE_MARK_RADIUS + PLACE_MARK_ARM;
  context.save();
  context.strokeStyle = emphasisCssColor('hover');
  context.beginPath();
  context.arc(at.x, at.y, PLACE_MARK_RADIUS, 0, 2 * Math.PI);
  context.moveTo(at.x - reach, at.y);
  context.lineTo(at.x + reach, at.y);
  context.moveTo(at.x, at.y - reach);
  context.lineTo(at.x, at.y + reach);
  context.stroke();
  context.restore();
}

/**
 * The controller of a page of the assembly.
 *
 * # Preconditions
 * The mode is `assembly`.
 */
export function assemblyController({ app, ui, viewer }: ControllerDependencies): ModeController {
  const gizmo = createGizmo(viewer, () => {
    const page = openPage(app);
    const assembly = app.store.getState().assembly;
    return page === null || assembly === null ? null : gizmoFrame(page, assembly.view);
  });

  /** Follows the pointer with the component chosen to insert, where the 3D view finds a point under it. */
  const follow = (page: AssemblyPage, hit: PickHit | null) => {
    const assembly = app.store.getState().assembly;
    if (page.kind !== 'insert' || page.source === null || assembly === null) {
      return;
    }
    const placing =
      hit === null || !('point' in hit)
        ? null
        : { definition: placingDefinition(assembly.view, page.source), at: hit.point };
    if (placing !== null || ui.getState().placing !== null) {
      ui.setState({ placing });
      viewer.requestPaint();
    }
  };

  return {
    pickable() {
      const page = openPage(app);
      return page === null ? [] : pickableOn(page, ui.getState().activeField);
    },
    pointerDown(input) {
      if (input.button !== PRIMARY_BUTTON || gizmo.pointerDown(input)) {
        return;
      }
      const page = openPage(app);
      const hit = viewer.pick(input.screen);
      if (page === null || page.kind === 'insert') {
        void place(app, ui, hit);
        return;
      }
      const field = ui.getState().activeField;
      const next = hit === null || hit.kind === 'debug' ? null : pickedInto(page, field, hit, app);
      if (next !== null) {
        app.actions.setAssemblyPage(next);
        ui.setState({ activeField: fieldAfterPick(next, field) });
      }
    },
    pointerMove(input) {
      if (gizmo.pointerMove(input)) {
        app.actions.setHover(null);
        return;
      }
      const hit = viewer.pick(input.screen);
      const page = openPage(app);
      if (page !== null) {
        follow(page, hit);
      }
      const { assembly } = app.store.getState();
      app.actions.setHover(hit?.kind === 'placement' ? placedComponent(assembly, hit.placement) : null);
      const plane = hit?.kind === 'basePlane' ? hit.plane : null;
      if (ui.getState().hoverPlane !== plane) {
        ui.setState({ hoverPlane: plane });
      }
    },
    pointerUp() {
      const motion = gizmo.pointerUp();
      const page = openPage(app);
      if (motion === null || page === null) {
        return;
      }
      const explode = explodeMotion(motion);
      const request =
        page.kind === 'move' ? moveRequest(page, motion) : explode === null ? null : explodeRequest(page, explode);
      if (request !== null) {
        void app.actions.assemblyRequest(request);
      }
    },
    doubleClick() {},
    pointerLeave() {
      gizmo.pointerLeave();
      app.actions.setHover(null);
      ui.setState({ hoverPlane: null, placing: null });
    },
    wheel: () => false,
    keyDown: () => false,
    paint(overlay) {
      paintPlaceMark(overlay, ui);
      gizmo.paint(overlay);
    },
    dispose() {
      gizmo.dispose();
    },
  };
}
