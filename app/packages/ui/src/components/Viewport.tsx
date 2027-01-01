// The 3D view with what floats over it: the buttons of the view (HUD), in the corner OK and Cancel of the open page or
// sketch and the commands the mode offers there, the messages, the badge of a running request, the editor of a
// dimension, the value of the handle dragged last and the request log. The viewport creates the viewer on its canvases,
// feeds it the model views, tells the store the size of a pixel on the model, and passes pointer, wheel and key events to
// the controller of the mode.
import {
  activeView,
  type AppState,
  basePlanesOf,
  facesAndEdgesBesides,
  facesWithEdges,
  hoveredObjects,
  inputView,
  markedErrors,
  shownAnswer,
  visibleViews,
} from '@purrametric/store';
import {
  type CameraState,
  type EmphasisSet,
  type PickKind,
  type ScreenPoint,
  staysClick,
  type Viewer,
} from '@purrametric/viewer/api';
import {
  type MouseEvent as ReactMouseEvent,
  type PointerEvent as ReactPointerEvent,
  type ReactNode,
  type RefObject,
  useEffect,
  useMemo,
  useRef,
  useState,
} from 'react';
import { shallow } from 'zustand/vanilla/shallow';

import { runShortcut } from '../commands/current-context';
import { ctrl, currentCommandContext, ENTER_KEY, matches, SEPARATOR, SPACE_KEY } from '../commands/command';
import { CURVE_MENU, DISPLAY_STYLE_COMMANDS, displayStyleIcon, PLANE_MENU, VIEW_MENU } from '../commands/registry';
import { useAppState, useBugReporterState, useTranslate, useUi, useUiContext } from '../context';
import type { MessageKey } from '../i18n/i18n';
import { Icon, type IconName } from '../icons';
import type { PickedObject } from '../features/feature-module';
import {
  draftBasePlanes,
  draftNames,
  faceMenu,
  focusOf,
  pageVisibility,
  placementCommands,
} from '../features/registry';
import { pickableIn } from '../features/pages';
import { HandleValueField } from '../modes/handle-value-field';
import { MODES } from '../modes/registry';
import { SketchComb } from '../modes/sketch/sketch-comb';
import { facesOfSurfaceSketch, flatView, stagedView, withRegions, wrappedView } from '../modes/sketch/flat';
import { framePlanesAsBase, isCurveEntity, lookupSketch } from '../modes/sketch/sketch-model';
import type { ModeController, PointerInput, WheelInput } from '../modes/controller';
import { bugReportController } from '../modes/model-controller';
import { shownBasePlanes } from './base-planes';
import { BusyBadge } from './BusyBadge';
import { CommandButton } from './CommandButton';
import { placementMenu } from '../assembly/commands';
import { InContextBanner } from '../assembly/InContextBanner';
import { pageComponents, pageFocus } from '../assembly/pages';
import { emphasizedMembers, shownAssembly } from '../assembly/shown';
import { ConnectionBanner } from './ConnectionBanner';
import { DebugHoverCard } from './DebugHoverCard';
import { useShownDebugValues } from './debug-values';
import { DimensionEditor } from './DimensionEditor';
import { modalOpen } from './ModalDialog';
import { RequestLog } from './RequestLog';
import { StrainLegend } from './StrainLegend';
import { Toasts } from './Toasts';
import { useCommandValue } from './use-commands';
import { useViewSelector, ViewSelectorTag } from './ViewSelector';
import { shownTheme } from '../theme';
import { forgetCamera, restoredSketchOpened } from '../view-memory';
import { StructuralLegend } from '../evaluate/structural';
import { useEvaluateDisplay, useViewsOfMap } from '../evaluate/use-evaluate-display';

/** The inputs keys are typed into: every one but a check box, which only the space bar presses. */
const TYPED = 'input:not([type="checkbox"]), textarea, select, [contenteditable]:not([contenteditable="false"])';

/** Whether a key event belongs to a text field, where keys are typed and are no commands. */
function typing(target: EventTarget | null): boolean {
  return target instanceof Element && target.closest(`${TYPED}, [role="textbox"]`) !== null;
}

/** What the modifiers held during an event of the pointer or a key say to a pointer input. */
function modifiersOf(
  event: Pick<KeyboardEvent, 'ctrlKey' | 'metaKey' | 'shiftKey' | 'altKey'>,
): Pick<PointerInput, 'toggle' | 'suppressSnap' | 'behind' | 'fine'> {
  return {
    toggle: event.ctrlKey || event.metaKey || event.shiftKey,
    suppressSnap: event.ctrlKey || event.metaKey,
    behind: event.altKey,
    fine: event.shiftKey,
  };
}

/** The pointer input of a pointer event, relative to the canvas. */
function pointerInput(event: ReactPointerEvent | ReactMouseEvent): PointerInput {
  const rect = event.currentTarget.getBoundingClientRect();
  return {
    screen: { x: event.clientX - rect.left, y: event.clientY - rect.top },
    button: event.button,
    ...modifiersOf(event),
  };
}

/**
 * Creates the viewer with the model views of the moment; the UI's state holds it while it lives. When the browser took
 * the graphics context away and gives it back, another viewer takes its place, which looks from where the first did.
 */
function useViewer(model: HTMLCanvasElement | null, overlay: HTMLCanvasElement | null): Viewer | null {
  const { app, ui, createViewer, environment } = useUiContext();
  /** Where the viewer looked from whose graphics context came back, for the one after it. */
  const [lostCamera, setLostCamera] = useState<CameraState | null>(null);
  useEffect(() => {
    if (!createViewer || !model || !overlay) {
      return;
    }
    const created = createViewer(
      { model, overlay },
      {
        motion: ui.getState().motion,
        rendering: ui.getState().evaluateSettings.display.rendering,
        theme: shownTheme(ui.getState()),
      },
    );
    if (!created) {
      ui.setState({ viewerUnavailable: true });
      return;
    }
    created.enableNavigation();
    // The store asks for meshes as fine as the view shows them.
    const stopPixelSize = created.onPixelSize((pixel) => app.actions.setPixelSize(pixel));
    // The views first, so that the first standard view fits them; later views come with the state.
    created.setModelViews(app.store.getState().views);
    // The viewer measures its canvases only when told to; the layout decides their size.
    const observer = new ResizeObserver(() => created.resize());
    observer.observe(model);
    // The layout stays the same on a screen with another scale, the pixels it covers do not.
    const stopPixelRatio = environment.onPixelRatioChange(() => created.resize());
    const stopRestoring = created.onContextRestored(() => setLostCamera(created.camera()));
    // After a reload the view starts where it was (see `useDocumentView`); otherwise isometric.
    const restored = lostCamera ?? ui.getState().restoring?.camera ?? null;
    if (restored === null) {
      created.showStandardView('isometric');
    } else {
      created.setCamera(restored);
    }
    ui.setState({ viewer: created });
    return () => {
      stopPixelSize();
      stopPixelRatio();
      stopRestoring();
      observer.disconnect();
      ui.setState({ viewer: null });
      created.dispose();
    };
  }, [app, ui, createViewer, environment, model, overlay, lostCamera]);
  return useUi((state) => state.viewer);
}

/** Keeps what the viewer shows in step with the state: views, emphasis, base planes, the open sketch's plane. */
function useViewerState(viewer: Viewer | null) {
  const { app, ui } = useUiContext();
  const mode = useAppState((state) => state.mode);
  const applied = useAppState((state) => state.selection);
  // While a bug report is open, the objects it marks are shown as selected instead of the selection of the mode.
  const report = useBugReporterState();
  const selection = useMemo(
    () => (report?.open === true ? report.objects.map((o) => o.name) : applied),
    [report, applied],
  );
  const hover = useAppState((state) => state.hover);
  const hoverReference = useAppState((state) => state.hoverReference);
  const complete = useViewsOfMap();
  const hiddenBodies = useAppState((state) => state.subd?.baseHidden ?? state.hiddenBodies);
  const activeField = useUi((state) => state.activeField);
  const views = useMemo(() => {
    const input = mode.kind === 'editFeature' ? complete[mode.draft.reference] : complete.Main;
    const hidden = pageVisibility(
      mode,
      activeField,
      input.bodies.map((body) => body.name),
      hiddenBodies,
    );
    return visibleViews(complete, hidden);
  }, [complete, hiddenBodies, mode, activeField]);
  const flat = useAppState((state) => state.flat);
  const facesShown = useUi((state) => facesOfSurfaceSketch(state.unwrapped));
  const sketch = useAppState((state) => state.sketch);
  // An open Surface Sketch is drawn wrapped, on its Faces as their laid meshes have them, or unwrapped: its Faces lie
  // in the flat, in the plane of the sketch, in place of what the sketch builds on; or at a stage between. Wrapped and
  // on the way, its regions lie on its Faces, where what is in front hides them; in the flat the overlay draws them.
  const shownViews = useMemo(() => {
    if (mode.kind !== 'sketch' || !flat) {
      return views;
    }
    const { laid } = flat;
    const base =
      facesShown === 'wrapped'
        ? wrappedView(views.Base, laid)
        : facesShown === 'flat'
          ? flatView(views.Base, laid, flat.frame)
          : stagedView(views.Base, laid, facesShown);
    const onFaces =
      !sketch || facesShown === 'flat'
        ? base
        : facesShown === 'wrapped'
          ? withRegions(base, sketch, laid, (place) => laid.faces[place]?.positions ?? null)
          : withRegions(base, sketch, laid, (place) => facesShown.faces[place]?.positions ?? null);
    return { ...views, Base: onFaces };
  }, [mode.kind, flat, views, facesShown, sketch]);
  const part = useAppState((state) => state.part);
  const names = useAppState((state) => state.names);
  // A hovered feature or body (e.g. a row of the tree) stands for the objects it consists of.
  const hovered = useMemo(
    () => hoveredObjects({ hover, hoverReference, views, part, mode, names, sketch }),
    [hover, hoverReference, views, part, mode, names, sketch],
  );
  const connection = useAppState((state) => state.connection);
  const basePlanesShown = useUi((state) => state.basePlanesShown);
  const hoverPlane = useUi((state) => state.hoverPlane);
  // The errors of the features the user looks at: their objects emphasized, their places marked.
  const errors = useMemo(() => markedErrors({ mode, part, hover, selection: applied }), [mode, part, hover, applied]);
  const errorObjects = useMemo(() => errors.flatMap((error) => error.objects), [errors]);
  useEffect(() => {
    viewer?.setErrorMarkers(errors.flatMap((error) => (error.position === null ? [] : [error.position])));
  }, [viewer, errors]);
  useEffect(() => {
    viewer?.setModelViews(shownViews);
  }, [viewer, shownViews]);
  // Unwrap turns the camera to look at the flat from the front once the Faces arrived in it and the view shows them
  // there (after the effect above); Wrap turns it back to where it looked from while the sketch was wrapped as the
  // Faces set out back, and so does closing the sketch while they are not at rest on the model.
  const unwrapped = useUi((state) => state.unwrapped);
  const unwrappedBefore = useRef(unwrapped);
  useEffect(() => {
    const before = unwrappedBefore.current;
    unwrappedBefore.current = unwrapped;
    const frame = app.store.getState().sketch?.frame;
    const arrived = before?.shown.kind === 'moving' && unwrapped?.shown.kind === 'flat';
    const leaving = before?.shown.kind === 'flat' && unwrapped?.shown.kind === 'moving';
    const left =
      before !== null && unwrapped === null && !(before.shown.kind === 'moving' && before.shown.toward === 'faces');
    if (arrived && frame) {
      viewer?.lookAt(frame);
    } else if (before !== null && (leaving || left)) {
      viewer?.turnTo(before.camera);
    }
  }, [viewer, unwrapped, app]);
  useEffect(() => {
    viewer?.setActiveView(activeView(mode));
    viewer?.setPickView(mode.kind === 'editFeature' ? mode.draft.reference : null);
    viewer?.setReferenceView(mode.kind === 'editFeature' ? mode.draft.reference : null);
    const answer = mode.kind === 'editFeature' ? shownAnswer(mode.draft.preview) : null;
    viewer?.setGhost(
      mode.kind === 'editFeature' && mode.draft.previewMode === 'ghost' && answer?.status === 'shown'
        ? answer.changedObjects
        : [],
    );
  }, [viewer, mode]);
  // What the fields of a draft hold shows as selected: the plane a new sketch is placed on, the edges of a fillet. From
  // the source view of the draft where the result shown no longer has them, see the reference overlays of the viewer.
  // In a 3D sketch the planes of its frame are the base planes: selected there, they show as selected.
  const placedOn = useMemo(
    () => (mode.kind === 'editFeature' ? draftBasePlanes(mode.draft) : framePlanesAsBase(sketch, selection)),
    [mode, sketch, selection],
  );
  const hoveredPlanes = useMemo(
    () => (hoverPlane === null ? framePlanesAsBase(sketch, hover === null ? [] : [hover]) : [hoverPlane]),
    [hoverPlane, sketch, hover],
  );
  const inFields = useMemo(() => (mode.kind === 'editFeature' ? draftNames(mode.draft) : []), [mode]);
  // The objects a mode works on show as they are and the rest of the model fades: those of a page, the Faces of an
  // open Surface Sketch, and in the model those an Evaluate tool looks at. What the field of a page offers is outlined.
  const offered = useUi((state) => state.offered);
  const evaluateFocus = useUi((state) => state.evaluateFocus);
  const { faded, outlined } = useMemo(() => {
    const input = inputView({ mode, views });
    const focus =
      mode.kind === 'editFeature'
        ? focusOf(mode.draft.spec)
        : mode.kind === 'sketch' && flat
          ? flat.laid.faces.map((face) => face.face)
          : mode.kind === 'model'
            ? evaluateFocus
            : null;
    return {
      faded: focus === null ? [] : facesAndEdgesBesides(input, focus),
      outlined: mode.kind === 'editFeature' ? facesWithEdges(input, offered) : [],
    };
  }, [mode, views, offered, flat, evaluateFocus]);
  useEffect(() => {
    const sets: EmphasisSet[] = [
      { emphasis: 'faded', names: faded },
      { emphasis: 'offered', names: outlined },
      { emphasis: 'selected', names: [...selection, ...inFields], basePlanes: placedOn },
      { emphasis: 'error', names: [...errorObjects] },
      {
        emphasis: 'hover',
        names: hovered,
        basePlanes: hoveredPlanes,
        ...(hoverReference && mode.kind === 'editFeature' ? { view: mode.draft.reference } : {}),
      },
    ];
    viewer?.setEmphasis(sets);
  }, [
    viewer,
    faded,
    outlined,
    selection,
    hovered,
    hoveredPlanes,
    errorObjects,
    placedOn,
    inFields,
    hoverReference,
    mode,
  ]);
  const assembly = useAppState((state) => state.assembly);
  const hasBody =
    (mode.kind === 'editFeature' ? complete : views)[activeView(mode)].bodies.length > 0 ||
    (assembly?.view.occurrences.length ?? 0) > 0;
  const pickable = useMemo(() => pickableIn(mode, activeField).includes('basePlane'), [mode, activeField]);
  // The base planes and the construction planes leave the view while a planar sketch is edited, as a plane in the plane
  // of the sketch would lie over it; a 3D sketch has no plane of its own and puts points and lines on them.
  const planesShown = mode.kind !== 'sketch' || sketch?.space === 'spatial';
  useEffect(() => {
    const planes = planesShown ? basePlanesOf(connection) : [];
    const [hoveredPlane = null] = hoveredPlanes;
    viewer?.setBasePlanes(
      shownBasePlanes(planes, { always: basePlanesShown, hasBody, pickable, hovered: hoveredPlane, held: placedOn }),
    );
  }, [viewer, connection, basePlanesShown, planesShown, hasBody, pickable, hoveredPlanes, placedOn]);
  useEffect(() => {
    viewer?.setConstructionPlanesShown(planesShown);
  }, [viewer, planesShown]);
  const t = useTranslate();
  useEffect(() => {
    viewer?.setAxisLabels([t('axis.x'), t('axis.y'), t('axis.z')]);
    viewer?.setBasePlaneLabels({ Front: t('plane.Front'), Top: t('plane.Top'), Right: t('plane.Right') });
  }, [viewer, t]);
  // In the sketcher the sketch draws its own origin (see the sketch painter), in the sketch's frame.
  const originShown = useUi((state) => state.originShown);
  useEffect(() => {
    viewer?.setOriginShown(originShown && mode.kind !== 'sketch');
  }, [viewer, originShown, mode.kind]);
  const displayStyle = useUi((state) => state.displayStyle);
  useEffect(() => {
    viewer?.setDisplayStyle(displayStyle);
  }, [viewer, displayStyle]);
  const motion = useUi((state) => state.motion);
  useEffect(() => {
    viewer?.setMotion(motion);
  }, [viewer, motion]);
  const theme = useUi(shownTheme);
  useEffect(() => {
    viewer?.setTheme(theme);
  }, [viewer, theme]);
  const sketchFeature = mode.kind === 'sketch' ? mode.feature : null;
  useEffect(() => {
    const open = app.store.getState().sketch;
    // A sketch opened again after a reload keeps the camera where it was, and so does a 3D sketch, which has no plane to
    // look at.
    if (
      viewer &&
      sketchFeature !== null &&
      open !== null &&
      open.space === 'planar' &&
      !restoredSketchOpened(app.store.getState(), ui)
    ) {
      viewer.lookAt(open.frame);
    }
  }, [viewer, sketchFeature, app, ui]);
}

/**
 * Keeps the assembly the 3D view draws in step with the state: its occurrences with the emphasis of their components
 * (selected, held by the open page, hovered), faded beside the occurrences a page shows alone, and a component on its
 * way into the assembly. While a page shows occurrences alone, nothing is shown as selected.
 */
function useAssemblyDrawing(viewer: Viewer | null) {
  const assembly = useAppState((state) => state.assembly);
  const selection = useAppState((state) => state.selection);
  const hover = useAppState((state) => state.hover);
  const mode = useAppState((state) => state.mode);
  const placing = useUi((state) => state.placing);
  const neighbours = useAppState((state) => state.neighbours);
  const shown = useMemo(() => {
    if (assembly === null) {
      return null;
    }
    const focus = mode.kind === 'assembly' ? pageFocus(mode.page, assembly.view) : null;
    const held = mode.kind === 'assembly' ? pageComponents(mode.page) : emphasizedMembers(assembly, selection);
    const selected = focus === null ? held : [];
    return shownAssembly(assembly, { selected, hover, focus }, mode.kind === 'assembly' ? placing : null, neighbours);
  }, [assembly, selection, hover, mode, placing, neighbours]);
  useEffect(() => {
    viewer?.setAssembly(shown);
  }, [viewer, shown]);
}

/**
 * Shows each document that takes the place of the one held (a new, an opened or, when the application starts, the kept
 * one) isometrically and as a whole; after a reload the kept one stays where the camera saw it before.
 *
 * # Preconditions
 * Called after what gives the viewer the document (`useViewerState`, `useAssemblyDrawing`), so that it is fitted to it.
 */
function useDocumentView(viewer: Viewer | null) {
  const { app, ui } = useUiContext();
  const number = useAppState((state) => state.documentNumber);
  const seen = useRef(0);
  useEffect(() => {
    if (viewer === null || seen.current === number) {
      return;
    }
    seen.current = number;
    const restored = (ui.getState().restoring?.camera ?? null) !== null;
    forgetCamera(ui);
    if (!restored || app.store.getState().unopened !== null) {
      viewer.showStandardView('isometric');
    }
  }, [viewer, number, app, ui]);
}

/**
 * Keeps the debug values in the view (the variables the debugger draws and the inspected object), and hides the model
 * while the Debug tab asks so.
 */
function useDebugDrawing(viewer: Viewer | null) {
  const values = useShownDebugValues();
  const modelHidden = useUi((state) => state.commandTab === 'debug' && state.debugModelHidden);
  useEffect(() => {
    viewer?.setDebug(values);
  }, [viewer, values]);
  useEffect(() => {
    viewer?.setModelShown(!modelHidden);
  }, [viewer, modelHidden]);
}

/** Whether two lists of pick kinds are the same. */
function samePickable(a: readonly PickKind[], b: readonly PickKind[]): boolean {
  return a.length === b.length && a.every((kind, i) => kind === b[i]);
}

/**
 * Creates the controller of the mode with its overlay, and keeps what the viewer lets the user pick in step with it.
 * The controller lives in a ref: it is used by event handlers, never for rendering.
 */
function useController(viewer: Viewer | null): RefObject<ModeController | null> {
  const { app, ui, environment, bugReporter } = useUiContext();
  const modeKind = useAppState((state) => state.mode.kind);
  // While the form of a bug report is open, a click marks objects in the report instead of acting in the mode.
  const reporting = useBugReporterState()?.open ?? false;
  const controller = useRef<ModeController | null>(null);
  useEffect(() => {
    if (!viewer) {
      return;
    }
    const dependencies = { app, ui, viewer, environment };
    const created =
      reporting && bugReporter !== null
        ? bugReportController(dependencies, bugReporter)
        : MODES[modeKind].createController(dependencies);
    controller.current = created;
    const removeOverlay = viewer.addOverlay(
      (overlay) => created.paint(overlay),
      () => created.reach?.() ?? [],
    );
    // On the Debug tab the drawn debug values are pickable too, so that hovering one tells what it is.
    const kinds = (): readonly PickKind[] =>
      ui.getState().commandTab === 'debug' ? [...created.pickable(), 'debug'] : created.pickable();
    let pickable: readonly PickKind[] = kinds();
    viewer.setPickable(pickable);
    const updatePickable = () => {
      const next = kinds();
      if (!samePickable(next, pickable)) {
        pickable = next;
        viewer.setPickable(next);
      }
    };
    const unsubscribeApp = app.store.subscribe(updatePickable);
    const unsubscribeUi = ui.subscribe(updatePickable);
    viewer.requestPaint();
    return () => {
      unsubscribeApp();
      unsubscribeUi();
      removeOverlay();
      created.dispose();
      controller.current = null;
    };
  }, [viewer, modeKind, app, ui, environment, reporting, bugReporter]);
  return controller;
}

/** The controllers of the 3D view: that of the mode, and that of the view selector while it is shown. */
interface Controllers {
  readonly mode: RefObject<ModeController | null>;
  readonly selector: RefObject<ModeController | null>;
}

/**
 * The controller the pointer, the wheel and the keys of the view go to now: that of the view selector while it is
 * shown, which takes the view from the mode, else that of the mode; none before there is one.
 */
function activeController({ mode, selector }: Controllers): ModeController | null {
  return selector.current ?? mode.current;
}

/**
 * Passes turns of the wheel over the overlay to the controller first; one it handles (e.g. over the knob of a mark)
 * does not reach the viewer's navigation, which would zoom. The listener sits on the viewport in the capture phase, so
 * that it runs before the navigation's on the overlay, and is not passive, so that it can keep the page from scrolling.
 */
function useWheel(viewport: HTMLElement | null, overlay: HTMLCanvasElement | null, controllers: Controllers) {
  useEffect(() => {
    if (viewport === null || overlay === null) {
      return;
    }
    const listener = (event: WheelEvent) => {
      if (event.target !== overlay) {
        return;
      }
      const rect = overlay.getBoundingClientRect();
      const input: WheelInput = {
        screen: { x: event.clientX - rect.left, y: event.clientY - rect.top },
        deltaY: event.deltaY,
        deltaMode: event.deltaMode,
      };
      if (activeController(controllers)?.wheel(input) === true) {
        event.preventDefault();
        event.stopPropagation();
      }
    };
    viewport.addEventListener('wheel', listener, { capture: true, passive: false });
    return () => viewport.removeEventListener('wheel', listener, { capture: true });
  }, [viewport, overlay, controllers]);
}

/** What the browser takes to select all text of the page, which the frame has none of: it does nothing by itself. */
const SELECT_ALL = ctrl('a');

/**
 * Passes keys to the controller first, then to the shortcuts of the commands. The controller hears of the release of every
 * key it handled, wherever the focus is by then, and of all of them where the page loses the keyboard.
 */
function useKeyboard(controllers: Controllers) {
  const { app, ui, environment, debugger: debug, partTests, bugReporter } = useUiContext();
  useEffect(() => {
    /** The keys the controller handled that are held, with the controller that did. */
    const held = new Map<string, ModeController>();
    const release = (key: string) => {
      held.get(key)?.keyUp?.({ key });
      held.delete(key);
    };
    const released = (event: KeyboardEvent) => release(event.key);
    const left = () => [...held.keys()].forEach(release);
    const listener = (event: KeyboardEvent) => {
      // A dimension being typed and an open modal dialog take the keys themselves.
      const { dimension } = ui.getState();
      if (event.defaultPrevented || event.isComposing || typing(event.target) || dimension || modalOpen()) {
        return;
      }
      // Space and Enter belong to a focused control, which they press; held down, Space must not show and hide the
      // view selector in turn, nor Enter apply the page it has just opened.
      if (
        ((event.key === SPACE_KEY || event.key === ENTER_KEY) && event.repeat) ||
        ((event.key === SPACE_KEY || event.key === ENTER_KEY) &&
          event.target instanceof Element &&
          event.target.closest('button, input, a[href], summary, [role="button"], dialog, [role="dialog"]') !== null)
      ) {
        return;
      }
      const plain = !event.ctrlKey && !event.metaKey && !event.altKey;
      const controller = activeController(controllers);
      const handled = plain && (controller?.keyDown({ key: event.key }) ?? false);
      if (handled && controller !== null) {
        held.set(event.key, controller);
      }
      if (
        handled ||
        runShortcut(event, currentCommandContext(app, ui, environment, debug, partTests, bugReporter)) ||
        matches(SELECT_ALL, event)
      ) {
        event.preventDefault();
      }
    };
    window.addEventListener('keydown', listener);
    window.addEventListener('keyup', released);
    window.addEventListener('blur', left);
    return () => {
      window.removeEventListener('keydown', listener);
      window.removeEventListener('keyup', released);
      window.removeEventListener('blur', left);
    };
  }, [app, ui, environment, debug, partTests, bugReporter, controllers]);
}

/**
 * Passes a modifier pressed or released while the pointer rests on the view to the controller as a move of the pointer
 * in place: what the pointer shows depends on the modifiers, and a click would take them, moved or not. `pointer` holds
 * the pointer as last seen on the view.
 */
function useModifiers(controllers: Controllers, pointer: RefObject<PointerInput | null>) {
  useEffect(() => {
    const listener = (event: KeyboardEvent) => {
      const resting = pointer.current;
      if (resting === null) {
        return;
      }
      const now = { ...resting, ...modifiersOf(event) };
      if (
        now.toggle !== resting.toggle ||
        now.suppressSnap !== resting.suppressSnap ||
        now.behind !== resting.behind ||
        now.fine !== resting.fine
      ) {
        pointer.current = now;
        activeController(controllers)?.pointerMove(now);
      }
    };
    window.addEventListener('keydown', listener);
    window.addEventListener('keyup', listener);
    return () => {
      window.removeEventListener('keydown', listener);
      window.removeEventListener('keyup', listener);
    };
  }, [controllers, pointer]);
}

/** A group of commands in the corner of the view, one below the other; nothing without commands. */
function CornerGroup({ commands }: { readonly commands: readonly string[] }) {
  if (commands.length === 0) {
    return null;
  }
  return (
    <div className="corner-group">
      {commands.map((id) => (
        <CommandButton key={id} id={id} look="corner" />
      ))}
    </div>
  );
}

/**
 * The corner of the view: OK and Cancel of the mode, the commands that end it as on its page, and apart from them the
 * commands the mode offers there.
 */
function Corner() {
  const { confirmation } = MODES[useAppState((state) => state.mode.kind)];
  const offered = useCommandValue((context) => MODES[context.state.mode.kind].cornerCommands(context), shallow);
  return (
    <div className="corner">
      <CornerGroup commands={confirmation === null ? [] : [confirmation.ok, confirmation.cancel]} />
      <CornerGroup commands={offered} />
    </div>
  );
}

/** Properties of a menu of the HUD. */
/** Properties of a popover of the HUD. */
interface HudPopoverProps {
  readonly label: MessageKey;
  readonly icon: IconName;
  /** Whether a click inside closes it, as for a menu of commands; a popover of settings stays open. */
  readonly closeOnClick: boolean;
  readonly className: string;
  readonly children: ReactNode;
}

/**
 * A button of the HUD that opens a popover below it. A press outside of it or Escape closes it; a press outside only
 * closes it and does nothing else.
 */
function HudPopover({ label, icon, closeOnClick, className, children }: HudPopoverProps) {
  const t = useTranslate();
  const viewerless = useUi((state) => state.viewer === null);
  const [open, setOpen] = useState(false);
  const group = useRef<HTMLDivElement>(null);
  useEffect(() => {
    if (!open) {
      return;
    }
    const pressed = (event: PointerEvent) => {
      if (event.target instanceof Node && !group.current?.contains(event.target)) {
        event.preventDefault();
        event.stopPropagation();
        setOpen(false);
      }
    };
    const keyed = (event: KeyboardEvent) => {
      if (event.key === 'Escape') {
        event.stopPropagation();
        setOpen(false);
      }
    };
    // In the capture phase, so that the press closes the popover before anything under the pointer sees it.
    window.addEventListener('pointerdown', pressed, true);
    window.addEventListener('keydown', keyed, true);
    return () => {
      window.removeEventListener('pointerdown', pressed, true);
      window.removeEventListener('keydown', keyed, true);
    };
  }, [open]);
  return (
    <div className="hud-group" ref={group}>
      <button
        className={`hud-btn${open ? ' active' : ''}`}
        title={t(label)}
        aria-label={t(label)}
        aria-expanded={open}
        disabled={viewerless}
        onClick={() => setOpen(!open)}
      >
        <Icon name={icon} />
      </button>
      {open && (
        <div className={className} onClick={closeOnClick ? () => setOpen(false) : undefined}>
          {children}
        </div>
      )}
    </div>
  );
}

/** Properties of a menu of the HUD. */
interface HudMenuProps {
  readonly label: MessageKey;
  readonly icon: IconName;
  /** The commands, with `SEPARATOR` between groups. */
  readonly commands: readonly string[];
}

/**
 * A button of the HUD that opens its commands as a list below it, each with its icon and its label. Choosing one
 * closes the list.
 */
function HudMenu({ label, icon, commands }: HudMenuProps) {
  return (
    <HudPopover label={label} icon={icon} closeOnClick className="hud-menu">
      {commands.map((id, i) =>
        id === SEPARATOR ? (
          <hr key={`after-${commands[i - 1] ?? 'start'}`} className="hud-separator" />
        ) : (
          <CommandButton key={id} id={id} look="menu" />
        ),
      )}
    </HudPopover>
  );
}

/** The buttons of the view. The menu of the display styles shows the chosen one. */
function Hud() {
  const displayStyle = useUi((state) => state.displayStyle);
  // The switch of the materials only where a look is set: without one there is nothing to switch.
  const hasLooks = useAppState((state) => state.views[activeView(state.mode)].looks.size > 0);
  return (
    <div className="hud">
      <CommandButton id="fit" look="hud" />
      <CommandButton id="normalTo" look="hud" />
      <CommandButton id="viewSelector" look="hud" />
      <HudMenu
        label="view.displayStyle"
        icon={displayStyleIcon(displayStyle)}
        commands={[...DISPLAY_STYLE_COMMANDS, SEPARATOR, 'basicRendering', ...(hasLooks ? ['materials'] : [])]}
      />
      <CommandButton id="basePlanes" look="hud" />
      <CommandButton id="origin" look="hud" />
    </div>
  );
}

/**
 * What the Evaluate tools keep showing in the view while their panels are closed (the section, the analysis of the
 * faces), each named with a button that switches it off, so that a coloured or cut model is never a riddle.
 */
function ShownAnalyses() {
  const t = useTranslate();
  const { ui } = useUiContext();
  const section = useUi((state) => state.sectionShown);
  const analysis = useUi((state) => state.faceAnalysis);
  const shown: (readonly [MessageKey, () => void])[] = [];
  if (section) {
    shown.push(['command.section', () => ui.setState({ sectionShown: false })]);
  }
  if (analysis !== null && analysis !== 'structural') {
    shown.push([`command.${analysis}`, () => ui.setState({ faceAnalysis: null })]);
  }
  if (shown.length === 0) {
    return null;
  }
  return (
    <div className="hud-shown">
      {shown.map(([label, off]) => (
        <span key={label} className="hud-chip">
          {t(label)}
          <button type="button" title={t('evaluate.switchOff')} aria-label={t('evaluate.switchOff')} onClick={off}>
            <Icon name="cancel" />
          </button>
        </span>
      ))}
    </div>
  );
}

/** The right mouse button, which pans the view and opens the context menu. */
const SECONDARY_BUTTON = 2;

/**
 * What a context menu opened at `at` acts on: in the model and on a page the object the 3D view picks there (of the
 * kinds the mode lets it pick), in a sketch the curve of the sketch under the pointer; none on nothing.
 */
function menuTarget(state: AppState, viewer: Viewer | null, at: ScreenPoint): PickedObject | null {
  if (state.mode.kind === 'sketch') {
    const open = state.sketch;
    const hover = state.hover;
    return open !== null && hover !== null && isCurveEntity(lookupSketch(open), hover)
      ? { kind: 'sketchCurve', name: hover }
      : null;
  }
  const hit = viewer?.pick(at) ?? null;
  return hit === null || hit.kind === 'debug' || hit.kind === 'origin' || hit.kind === 'placement' ? null : hit;
}

/**
 * Opens the context menu of the view on a release of the right button that did not move: the viewer's navigation
 * pans with a right drag and suppresses the browser's context menu on the overlay. Opened in the model on a base plane
 * or a planar face, the menu offers a sketch on it first; a face it is opened on becomes the selection, as a feature
 * does in the tree. On a component of an assembly it offers the menu of a component, on a face of another component
 * while a part is edited in context what can be made on it (see `placementMenu`).
 */
function useContextMenu(viewer: Viewer | null) {
  const { app, ui } = useUiContext();
  const pressed = useRef<{ readonly x: number; readonly y: number } | null>(null);
  return {
    down(event: ReactPointerEvent) {
      if (event.button === SECONDARY_BUTTON) {
        pressed.current = { x: event.clientX, y: event.clientY };
      }
    },
    up(event: ReactPointerEvent) {
      const start = pressed.current;
      if (event.button !== SECONDARY_BUTTON || !start) {
        return;
      }
      pressed.current = null;
      // Farther, the right button panned the view instead.
      if (!staysClick(start, { x: event.clientX, y: event.clientY })) {
        return;
      }
      const state = app.store.getState();
      const at = { x: event.clientX, y: event.clientY };
      const screen = pointerInput(event).screen;
      const hit = state.mode.kind === 'model' ? (viewer?.pick(screen) ?? null) : null;
      const placed = hit?.kind === 'placement' ? placementMenu(app, hit.placement, hit.name) : null;
      if (placed !== null) {
        const commands = [...placed.commands, SEPARATOR, ...VIEW_MENU];
        ui.setState({ menu: { at, commands, target: null, occurrence: placed.occurrence } });
        return;
      }
      const on = menuTarget(state, viewer, screen);
      const offered = on === null || state.mode.kind !== 'model' ? [] : placementCommands(state, on);
      const curve = on?.kind === 'edge' || on?.kind === 'sketchCurve';
      const ofFace = state.mode.kind === 'model' && on?.kind === 'face' ? faceMenu(state, on.name) : [];
      const target = offered.length > 0 || curve || ofFace.length > 0 ? on : null;
      // In the model an object the menu acts on becomes the selection, as a feature does in the tree.
      if (state.mode.kind === 'model' && target !== null && 'name' in target) {
        app.actions.select([target.name]);
      }
      const acting = [
        ...(target?.kind === 'basePlane' || target?.kind === 'plane' ? PLANE_MENU : []),
        ...ofFace,
        ...(curve ? CURVE_MENU : []),
      ];
      const commands = target ? [...offered, SEPARATOR, ...acting, SEPARATOR, ...VIEW_MENU] : VIEW_MENU;
      ui.setState({ menu: { at, commands, target, occurrence: null } });
    },
  };
}

/** The viewport. */
export function Viewport() {
  const t = useTranslate();
  const { createViewer, ui } = useUiContext();
  const unavailable = useUi((state) => state.viewerUnavailable);
  const [model, setModel] = useState<HTMLCanvasElement | null>(null);
  const [overlay, setOverlay] = useState<HTMLCanvasElement | null>(null);
  const [section, setSection] = useState<HTMLElement | null>(null);
  const viewer = useViewer(model, overlay);
  const menu = useContextMenu(viewer);
  const controller = useController(viewer);
  // Where the pointer was last seen on the view, for what comes to act under a pointer that rests.
  const pointer = useRef<PointerInput | null>(null);
  const selector = useViewSelector(viewer, overlay, controller, pointer);
  const controllers = useMemo(() => ({ mode: controller, selector }), [controller, selector]);
  useViewerState(viewer);
  useAssemblyDrawing(viewer);
  useDocumentView(viewer);
  useEvaluateDisplay(viewer);
  useDebugDrawing(viewer);
  useKeyboard(controllers);
  useModifiers(controllers, pointer);
  useWheel(section, overlay, controllers);
  const logOpen = useUi((state) => state.logOpen);
  // Only tools that read the pointer from the view (the curvature under it) need it in the state.
  const pointerAt = (at: ScreenPoint | null) => {
    if (ui.getState().faceAnalysis === 'curvature') {
      ui.setState({ pointerAt: at });
    }
  };
  return (
    <section className="viewport" ref={setSection} aria-label={t('viewport.label')}>
      <canvas className="gl" ref={setModel} />
      <canvas
        className="overlay"
        ref={setOverlay}
        tabIndex={0}
        aria-label={t('viewport.label')}
        onPointerDown={(event) => {
          event.currentTarget.focus({ preventScroll: true });
          // Until the button is released the pointer is the view's, wherever it goes: a drag ends where it is released.
          event.currentTarget.setPointerCapture(event.pointerId);
          menu.down(event);
          activeController(controllers)?.pointerDown(pointerInput(event));
        }}
        onPointerMove={(event) => {
          pointer.current = pointerInput(event);
          activeController(controllers)?.pointerMove(pointer.current);
          pointerAt(pointer.current.screen);
        }}
        onPointerUp={(event) => {
          activeController(controllers)?.pointerUp(pointerInput(event));
          menu.up(event);
        }}
        onPointerCancel={(event) => activeController(controllers)?.pointerUp(pointerInput(event))}
        onPointerLeave={() => {
          pointer.current = null;
          activeController(controllers)?.pointerLeave();
          pointerAt(null);
        }}
        onDoubleClick={(event) => activeController(controllers)?.doubleClick(pointerInput(event))}
        onContextMenu={(event) => event.preventDefault()}
      />
      {!createViewer && <div className="viewport-missing">{t('viewport.missing')}</div>}
      {unavailable && <div className="viewport-missing">{t('viewport.unavailable')}</div>}
      <div className="vp-top">
        <Hud />
        <InContextBanner />
        <ConnectionBanner />
        <ShownAnalyses />
      </div>
      <StrainLegend />
      <StructuralLegend />
      <SketchComb />
      <Corner />
      <Toasts />
      <BusyBadge />
      <DebugHoverCard />
      <DimensionEditor />
      <HandleValueField view={overlay} />
      <ViewSelectorTag />
      {logOpen && <RequestLog />}
    </section>
  );
}
