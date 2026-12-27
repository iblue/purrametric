// The registry of commands, and the tabs of the command toolbar that list them. Commands act on the state of the
// application through the store's actions; none talks to the kernel itself.
import { DOCS_PATH } from '@purrametric/kernel-client/debug-server';
import type { DerivationKindSpec, FeatureEdit, FrameView, NameId, Revived } from '@purrametric/protocol';
import {
  type AppState,
  basePlanesOf,
  canRedoDocument,
  canUndoDocument,
  documentReady,
  isReady,
  neighbourOf,
  type Op,
  outsideObjects,
  selectedFeature,
  selectedFeatures,
} from '@purrametric/store';
import type { DisplayStyle } from '@purrametric/viewer/api';

import { ASSEMBLY_COMMANDS, ASSEMBLY_TAB_PANELS } from '../assembly/commands';
import { addIntoDraft, draftComplete } from '../features/pages';
import { type FeatureKind, selectedBodies } from '../features/feature-module';
import { FEATURE_COMMANDS, featurePanels, FEATURES, openFeaturePage } from '../features/registry';
import type { MessageKey } from '../i18n/i18n';
import type { IconName } from '../icons';
import {
  CONSTRAINT_KINDS,
  type ConstraintKind,
  constraintOps,
  PLANAR_CONSTRAINTS,
  SPATIAL_CONSTRAINTS,
} from '../modes/sketch/constraints';
import { MODE_HISTORY } from '../modes/history';
import { SPATIAL_TOOLS } from '../modes/sketch/tool-registry';
import { OFFSET_PAGE, offsetDraft, type OffsetSources } from '../modes/sketch/dimensions';
import {
  convertSplineOps,
  derivationOps,
  derivationSources,
  offsetCurves,
  deletionOps,
  handleOps,
  raiseDegreeOps,
} from '../modes/sketch/selection-ops';
import { lookupSketch } from '../modes/sketch/sketch-model';
import { flatChangesSomething } from '../modes/sketch/strain-tint';
import { SUBD_COMMANDS, SUBD_TAB_PANELS } from '../modes/subd/commands';
import type { SketchToolId } from '../modes/sketch/tools';
import {
  changeEvaluateSettings,
  type CommandTab,
  type EvaluateTool,
  pageConfirmed,
  type UiState,
  VIEW_SELECTOR_SHOWN,
} from '../ui-store';
import { defaultSection } from '../evaluate/section';
import {
  type Command,
  command,
  type CommandContext,
  ctrl,
  DELETE_KEY,
  ENTER_KEY,
  entriesTaken,
  ESCAPE_KEY,
  hasSolid,
  inModel,
  key,
  SEPARATOR,
  shift,
  SPACE_KEY,
  type Shortcut,
} from './command';
import { type CommandPanel, panel } from './panel';
import { askName, downloadAs, exportStepAs, storeUnder } from './part-document';

/** Step out: Shift with the key of step into, as in common debuggers. */
const STEP_OUT_SHORTCUT: Shortcut = shift('f11');

/** The standard views of the view menu, in this order; the view selector offers all of them. */
const STANDARD_VIEWS = ['front', 'top', 'right', 'isometric'] as const;

/** The icon of each standard view: the cube with the face the view looks at in the accent. */
const STANDARD_VIEW_ICONS: Readonly<Record<(typeof STANDARD_VIEWS)[number], IconName>> = {
  front: 'viewFront',
  top: 'viewTop',
  right: 'viewRight',
  isometric: 'viewIsometric',
};

/** The commands that turn the view to a standard view, in the order of `STANDARD_VIEWS`. */
const STANDARD_VIEW_COMMANDS: readonly string[] = STANDARD_VIEWS.map((view) => `view.${view}`);

/** The display styles of the HUD, in this order: from the most to the least drawn of the faces. */
const DISPLAY_STYLES: readonly DisplayStyle[] = [
  'shadedWithEdgesAndTriangles',
  'shadedWithEdges',
  'shaded',
  'wireframe',
];

/** The icon, label and tip of each display style. */
const DISPLAY_STYLE_TEXTS: Readonly<
  Record<DisplayStyle, { readonly icon: IconName; readonly label: MessageKey; readonly tip: MessageKey }>
> = {
  shadedWithEdgesAndTriangles: {
    icon: 'displayShadedWithEdgesAndTriangles',
    label: 'command.displayShadedWithEdgesAndTriangles',
    tip: 'tip.displayShadedWithEdgesAndTriangles',
  },
  shadedWithEdges: {
    icon: 'displayShadedWithEdges',
    label: 'command.displayShadedWithEdges',
    tip: 'tip.displayShadedWithEdges',
  },
  shaded: { icon: 'displayShaded', label: 'command.displayShaded', tip: 'tip.displayShaded' },
  wireframe: { icon: 'displayWireframe', label: 'command.displayWireframe', tip: 'tip.displayWireframe' },
};

/** The icon of a display style, e.g. for the menu of the HUD that shows the chosen one. */
export function displayStyleIcon(style: DisplayStyle): IconName {
  return DISPLAY_STYLE_TEXTS[style].icon;
}

/** The commands that choose a display style, in the order of `DISPLAY_STYLES`. */
export const DISPLAY_STYLE_COMMANDS: readonly string[] = DISPLAY_STYLES.map((style) => `display.${style}`);

/** Whether a sketch is open. */
function inSketch({ state }: CommandContext): boolean {
  return state.mode.kind === 'sketch' && state.sketch !== null;
}

/** Whether a planar sketch is open: what exists only in a plane (the grid, projections onto it) applies. */
function inPlanarSketch(context: CommandContext): boolean {
  return inSketch(context) && context.state.sketch?.space === 'planar';
}

/**
 * Whether a sketch is open that lies in a plane in space: what crosses or outlines the model on that plane (Pierce,
 * Silhouette) applies. A Surface Sketch is planar only in its flat, which no plane in space carries.
 */
function inPlaneInSpace(context: CommandContext): boolean {
  return inPlanarSketch(context) && context.state.sketch?.surface == null;
}

/** Whether a Surface Sketch is open whose Faces the kernel laid flat: it can be drawn wrapped and unwrapped. */
function inSurfaceSketch(context: CommandContext): boolean {
  return inSketch(context) && context.state.sketch?.surface != null && context.state.flat !== null;
}

/**
 * Whether the strain tint is offered: a Surface Sketch is open whose flat changes lengths (see `strainTintOffered` of
 * the sketch module) and its Faces are at rest in the flat, where the tint is shown.
 */
function strainTintOffered(context: CommandContext): boolean {
  return (
    inSurfaceSketch(context) &&
    flatChangesSomething(context.state.sketch?.surface) &&
    context.uiState.unwrapped?.shown.kind === 'flat'
  );
}

/** Whether a sketch is open in whose space a tool or a constraint kind exists, by the sets of the space. */
function inSketchOf(context: CommandContext, planarOnly: boolean, spatialOnly: boolean): boolean {
  return planarOnly
    ? inPlanarSketch(context)
    : spatialOnly
      ? inSketch(context) && !inPlanarSketch(context)
      : inSketch(context);
}

/**
 * Whether the document is shown with no page, sketch or cage open, and the kernel ready: a part, an assembly, or a part
 * edited in context, which the commands of the file save with its assembly.
 */
function atDocument({ state }: CommandContext): boolean {
  return documentReady(state) && state.mode.kind === 'model';
}

const FILE_COMMANDS: readonly Command[] = [
  command({
    id: 'newPart',
    icon: 'new',
    label: 'command.newPart',
    tip: 'tip.newPart',
    enabled: atDocument,
    run({ app, environment, t }) {
      if (environment.confirm(t('confirm.newPart'))) {
        void app.actions.newPart();
      }
    },
  }),
  command({
    id: 'openPart',
    icon: 'open',
    label: 'command.openPart',
    tip: 'tip.openPart',
    shortcut: ctrl('o'),
    enabled: atDocument,
    run: ({ ui }) => ui.setState({ partDialog: { kind: 'library' } }),
  }),
  command({
    id: 'savePart',
    icon: 'save',
    label: 'command.savePart',
    tip: 'tip.savePart',
    shortcut: ctrl('s'),
    enabled: atDocument,
    run(context) {
      const { name } = context.state.document;
      void (name === null ? askName(context, 'store') : storeUnder(context, name));
    },
  }),
  command({
    id: 'downloadPart',
    icon: 'download',
    label: 'command.downloadPart',
    tip: 'tip.downloadPart',
    enabled: atDocument,
    run(context) {
      const { name } = context.state.document;
      void (name === null ? askName(context, 'download') : downloadAs(context, name));
    },
  }),
  command({
    id: 'exportStep',
    icon: 'exportStep',
    label: 'command.exportStep',
    tip: 'tip.exportStep',
    enabled: (context) => inModel(context) && hasSolid(context.state),
    run(context) {
      const { name } = context.state.document;
      void (name === null ? askName(context, 'exportStep') : exportStepAs(context, name));
    },
  }),
  command({
    id: 'exportStl',
    icon: 'exportStl',
    label: 'command.exportStl',
    tip: 'tip.exportStl',
    enabled: (context) => inModel(context) && hasSolid(context.state),
    run(context) {
      if (context.state.document.name === null) {
        void askName(context, 'exportStl');
      } else {
        context.ui.setState({ partDialog: { kind: 'exportStl' } });
      }
    },
  }),
  command({
    id: 'undo',
    icon: 'undo',
    label: 'command.undo',
    tip: 'tip.undo',
    shortcut: ctrl('z'),
    enabled: (context) =>
      MODE_HISTORY[context.state.mode.kind]?.canUndo(context.state, context.uiState) ??
      (atDocument(context) && canUndoDocument(context.state)),
    run({ app, state, uiState }) {
      const history = MODE_HISTORY[state.mode.kind];
      if (history) {
        history.undo(app, uiState);
      } else {
        void app.actions.undo();
      }
    },
  }),
  command({
    id: 'redo',
    icon: 'redo',
    label: 'command.redo',
    tip: 'tip.redo',
    shortcut: ctrl('y'),
    enabled: (context) =>
      MODE_HISTORY[context.state.mode.kind]?.canRedo(context.state) ??
      (atDocument(context) && canRedoDocument(context.state)),
    run({ app, state }) {
      const history = MODE_HISTORY[state.mode.kind];
      if (history) {
        history.redo(app);
      } else {
        void app.actions.redo();
      }
    },
  }),
  command({
    id: 'bugReport',
    icon: 'bugReport',
    label: 'command.bugReport',
    tip: 'tip.bugReport',
    shortcut: ctrl('b', true),
    independent: true,
    enabled: ({ bugReporter }) => bugReporter !== null,
    run: ({ bugReporter }) => bugReporter?.actions.open(),
  }),
  command({
    id: 'requestLog',
    icon: 'log',
    label: 'command.requestLog',
    tip: 'tip.requestLog',
    independent: true,
    active: ({ uiState }) => uiState.logOpen,
    run: ({ ui, uiState }) => ui.setState({ logOpen: !uiState.logOpen }),
  }),
  command({
    id: 'showVersion',
    icon: 'info',
    label: 'command.showVersion',
    tip: 'tip.showVersion',
    run: ({ ui }) => ui.setState({ versionOpen: true }),
  }),
];

/** The command that opens the search of commands, from anywhere in the application. */
const SEARCH_COMMAND: Command = command({
  id: 'searchCommands',
  icon: 'search',
  label: 'command.searchCommands',
  tip: 'tip.searchCommands',
  independent: true,
  shortcut: key('s'),
  run: ({ ui }) => ui.setState({ commandSearch: true }),
});

/** The command that chooses a tool of the sketcher. */
function toolCommand(tool: SketchToolId, icon: IconName, label: MessageKey, tip: MessageKey, shortcut?: Shortcut) {
  return command({
    id: `tool.${tool}`,
    icon,
    label,
    tip,
    ...(shortcut ? { shortcut } : {}),
    independent: true,
    takesKeys: true,
    enabled: (context) => inSketchOf(context, !SPATIAL_TOOLS.has(tool), false),
    active: ({ uiState }) => uiState.sketchTool === tool,
    run: ({ ui }) => ui.setState({ sketchTool: tool, dimension: null, editedPattern: null }),
  });
}

/** The icon and texts of each constraint kind. */
const CONSTRAINT_LOOK: { readonly [K in ConstraintKind]: { icon: IconName; label: MessageKey; tip: MessageKey } } = {
  horizontal: { icon: 'horizontal', label: 'constraint.horizontal', tip: 'tip.constraint.horizontal' },
  vertical: { icon: 'vertical', label: 'constraint.vertical', tip: 'tip.constraint.vertical' },
  depth: { icon: 'depth', label: 'constraint.depth', tip: 'tip.constraint.depth' },
  parallel: { icon: 'parallel', label: 'constraint.parallel', tip: 'tip.constraint.parallel' },
  perpendicular: { icon: 'perpendicular', label: 'constraint.perpendicular', tip: 'tip.constraint.perpendicular' },
  collinear: { icon: 'collinear', label: 'constraint.collinear', tip: 'tip.constraint.collinear' },
  tangent: { icon: 'tangent', label: 'constraint.tangent', tip: 'tip.constraint.tangent' },
  curvatureContinuous: {
    icon: 'curvatureContinuous',
    label: 'constraint.curvatureContinuous',
    tip: 'tip.constraint.curvatureContinuous',
  },
  g3: { icon: 'g3', label: 'constraint.g3', tip: 'tip.constraint.g3' },
  equalLength: { icon: 'equalLength', label: 'constraint.equalLength', tip: 'tip.constraint.equalLength' },
  equalRadius: { icon: 'equalRadius', label: 'constraint.equalRadius', tip: 'tip.constraint.equalRadius' },
  pointOnCurve: { icon: 'pointOnCurve', label: 'constraint.pointOnCurve', tip: 'tip.constraint.pointOnCurve' },
  pierce: { icon: 'pierce', label: 'constraint.pierce', tip: 'tip.constraint.pierce' },
  fix: { icon: 'fix', label: 'constraint.fix', tip: 'tip.constraint.fix' },
  coincident: { icon: 'coincident', label: 'constraint.coincident', tip: 'tip.constraint.coincident' },
  midpoint: { icon: 'midpoint', label: 'constraint.midpoint', tip: 'tip.constraint.midpoint' },
  symmetric: { icon: 'symmetric', label: 'constraint.symmetric', tip: 'tip.constraint.symmetric' },
  concentric: { icon: 'concentric', label: 'constraint.concentric', tip: 'tip.constraint.concentric' },
  onPlane: { icon: 'onPlane', label: 'constraint.onPlane', tip: 'tip.constraint.onPlane' },
};

/** The open sketch by name, with the objects outside it, or none if no sketch is open. */
function openLookup(state: AppState) {
  return state.sketch ? lookupSketch(state.sketch, outsideObjects(state), state.curveImages) : null;
}

/** The operations of a constraint kind on the sketch's selection. */
function selectionConstraints(kind: ConstraintKind, { state }: CommandContext) {
  const lookup = openLookup(state);
  return lookup ? constraintOps(kind, state.selection, lookup) : [];
}

const CONSTRAINT_COMMANDS: readonly Command[] = CONSTRAINT_KINDS.map((kind) =>
  command({
    id: `constraint.${kind}`,
    ...CONSTRAINT_LOOK[kind],
    enabled: (context) =>
      inSketchOf(context, PLANAR_CONSTRAINTS.has(kind), SPATIAL_CONSTRAINTS.has(kind)) &&
      selectionConstraints(kind, context).length > 0,
    run(context) {
      // All operations of one command are one batch: one step of the sketch's history.
      void context.app.actions.editSketch(selectionConstraints(kind, context));
    },
  }),
);

/** The entities of the open sketch, without the copies on other turns of a Surface Sketch, which follow theirs. */
function drawnEntities({ sketch }: AppState): readonly NameId[] {
  return (sketch?.entities ?? []).filter(({ copy }) => copy === null).map(({ name }) => name);
}

/** The operations that delete what can be deleted of the open sketch's selection. */
function deletable({ state }: CommandContext): readonly Op[] {
  return state.sketch ? deletionOps(state.selection, lookupSketch(state.sketch)) : [];
}

/** The operations that show the missing handles of the open splines among the open sketch's selection. */
function handles({ state }: CommandContext): readonly Op[] {
  return state.sketch ? handleOps(state.selection, lookupSketch(state.sketch)) : [];
}

/** The operations that raise the degree of the splines by control points among the open sketch's selection. */
function raisedDegrees({ state }: CommandContext): readonly Op[] {
  return state.sketch ? raiseDegreeOps(state.selection, lookupSketch(state.sketch)) : [];
}

/** The operations that convert the splines among the open sketch's selection into the other kind. */
function convertedSplines({ state }: CommandContext): readonly Op[] {
  return state.sketch ? convertSplineOps(state.selection, lookupSketch(state.sketch)) : [];
}

/** The operations that take the objects outside the open sketch among its selection into it by a derivation. */
function derivation(kind: DerivationKindSpec, { state, uiState }: CommandContext): readonly Op[] {
  const lookup = openLookup(state);
  const componentOf = (name: NameId) => neighbourOf(state, name)?.join() ?? '';
  return lookup ? derivationOps(state.selection, lookup, kind, uiState.construction, componentOf) : [];
}

/** What an offset takes among the open sketch's selection: curves of the sketch and objects outside it. */
function offsetSources({ state }: CommandContext): OffsetSources {
  const lookup = openLookup(state);
  return lookup
    ? {
        entities: offsetCurves(state.selection, lookup),
        sources: derivationSources(state.selection, lookup, 'offset'),
      }
    : { entities: [], sources: [] };
}

/** Whether the open sketch's selection holds anything an offset takes. */
function canOffset(context: CommandContext): boolean {
  const { entities, sources } = offsetSources(context);
  return entities.length + sources.length > 0;
}

const SKETCH_COMMANDS: readonly Command[] = [
  command({
    id: 'finishSketch',
    icon: 'exitSketch',
    label: 'command.finishSketch',
    tip: 'tip.finishSketch',
    enabled: inSketch,
    run: ({ app }) => void app.actions.finishSketch(),
  }),
  command({
    id: 'cancelSketch',
    icon: 'cancel',
    label: 'command.cancelSketch',
    tip: 'tip.cancelSketch',
    enabled: inSketch,
    run: ({ app }) => void app.actions.cancelSketch(),
  }),
  toolCommand('select', 'select', 'tool.select', 'tip.tool.select'),
  toolCommand('line', 'line', 'tool.line', 'tip.tool.line', key('l')),
  toolCommand('rect', 'rect', 'tool.rect', 'tip.tool.rect', key('r')),
  toolCommand('centerRect', 'centerRect', 'tool.centerRect', 'tip.tool.centerRect'),
  toolCommand('slot', 'slot', 'tool.slot', 'tip.tool.slot'),
  toolCommand('polygon', 'polygon', 'tool.polygon', 'tip.tool.polygon'),
  toolCommand('circle', 'circle', 'tool.circle', 'tip.tool.circle', key('c')),
  toolCommand('ellipse', 'ellipse', 'tool.ellipse', 'tip.tool.ellipse'),
  toolCommand('arc', 'arc', 'tool.arc', 'tip.tool.arc', key('a')),
  toolCommand('threePointArc', 'threePointArc', 'tool.threePointArc', 'tip.tool.threePointArc'),
  toolCommand('tangentArc', 'tangentArc', 'tool.tangentArc', 'tip.tool.tangentArc'),
  toolCommand('conic', 'conic', 'tool.conic', 'tip.tool.conic'),
  toolCommand('spline', 'spline', 'tool.spline', 'tip.tool.spline'),
  toolCommand('controlPointSpline', 'controlPointSpline', 'tool.controlPointSpline', 'tip.tool.controlPointSpline'),
  toolCommand('text', 'sketchText', 'tool.text', 'tip.tool.text'),
  toolCommand('point', 'point', 'tool.point', 'tip.tool.point', key('p')),
  toolCommand('dimension', 'dimension', 'tool.dimension', 'tip.tool.dimension', key('d')),
  toolCommand('trim', 'trim', 'tool.trim', 'tip.tool.trim', key('t')),
  toolCommand('split', 'split', 'tool.split', 'tip.tool.split'),
  toolCommand('insertSplinePoint', 'insertSplinePoint', 'tool.insertSplinePoint', 'tip.tool.insertSplinePoint'),
  toolCommand('extend', 'extend', 'tool.extend', 'tip.tool.extend'),
  toolCommand('fillet', 'sketchFillet', 'tool.fillet', 'tip.tool.fillet'),
  toolCommand('chamfer', 'sketchChamfer', 'tool.chamfer', 'tip.tool.chamfer'),
  toolCommand('bridge', 'bridge', 'tool.bridge', 'tip.tool.bridge'),
  toolCommand('mirror', 'sketchMirror', 'tool.mirror', 'tip.tool.mirror'),
  {
    ...toolCommand('linearPattern', 'sketchLinearPattern', 'token.LinearPattern', 'tip.tool.linearPattern'),
    searchLabel: 'tool.linearPattern',
  },
  {
    ...toolCommand('circularPattern', 'sketchCircularPattern', 'token.CircularPattern', 'tip.tool.circularPattern'),
    searchLabel: 'tool.circularPattern',
  },
  {
    ...toolCommand('curvePattern', 'sketchCurvePattern', 'token.CurvePattern', 'tip.tool.curvePattern'),
    searchLabel: 'tool.curvePattern',
  },
  command({
    id: 'construction',
    independent: true,
    icon: 'construction',
    label: 'command.construction',
    searchLabel: 'search.construction',
    tip: 'tip.construction',
    shortcut: key('g'),
    enabled: inSketch,
    active: ({ uiState }) => uiState.construction,
    run: ({ ui, uiState }) => ui.setState({ construction: !uiState.construction }),
  }),
  command({
    id: 'grid',
    independent: true,
    icon: 'grid',
    label: 'command.grid',
    tip: 'tip.grid',
    enabled: inPlanarSketch,
    active: ({ uiState }) => uiState.gridSnap,
    run: ({ ui, uiState }) => ui.setState({ gridShown: !uiState.gridSnap, gridSnap: !uiState.gridSnap }),
  }),
  command({
    id: 'unwrap',
    icon: 'unwrap',
    label: 'command.unwrap',
    tip: 'tip.unwrap',
    enabled: (context) => inSurfaceSketch(context) && context.uiState.unwrapped === null && context.viewer !== null,
    run({ ui, viewer }) {
      if (viewer) {
        ui.setState({
          unwrapped: { camera: viewer.camera(), shown: { kind: 'moving', toward: 'flat', stage: null }, strain: null },
        });
      }
    },
  }),
  command({
    id: 'wrap',
    icon: 'wrap',
    label: 'command.wrap',
    tip: 'tip.wrap',
    // At rest in the flat: Wrap starts once Unwrap arrived, and runs once.
    enabled: (context) =>
      inSurfaceSketch(context) &&
      context.uiState.unwrapped?.shown.kind === 'flat' &&
      context.uiState.unwrapped.shown.fading === null,
    run({ ui }) {
      const { unwrapped } = ui.getState();
      if (unwrapped?.shown.kind === 'flat') {
        ui.setState({
          unwrapped: { ...unwrapped, shown: { kind: 'flat', shadows: unwrapped.shown.shadows, fading: 'out' } },
        });
      }
    },
  }),
  command({
    id: 'strainTint',
    icon: 'strainTint',
    label: 'command.strainTint',
    tip: 'tip.strainTint',
    enabled: strainTintOffered,
    active: ({ uiState }) => uiState.unwrapped?.strain != null,
    run({ ui }) {
      const { unwrapped } = ui.getState();
      if (unwrapped) {
        ui.setState({ unwrapped: { ...unwrapped, strain: unwrapped.strain === null ? 'length' : null } });
      }
    },
  }),
  command({
    id: 'strainTintAngles',
    icon: 'strainTintAngles',
    label: 'command.strainTintAngles',
    tip: 'tip.strainTintAngles',
    enabled: (context) => strainTintOffered(context) && context.uiState.unwrapped?.strain != null,
    active: ({ uiState }) => uiState.unwrapped?.strain === 'angle',
    run({ ui }) {
      const { unwrapped } = ui.getState();
      if (unwrapped?.strain != null) {
        ui.setState({ unwrapped: { ...unwrapped, strain: unwrapped.strain === 'angle' ? 'length' : 'angle' } });
      }
    },
  }),
  command({
    id: 'angleRaster',
    independent: true,
    icon: 'angleRaster',
    label: 'command.angleRaster',
    tip: 'tip.angleRaster',
    enabled: inPlanarSketch,
    active: ({ uiState }) => uiState.angleRaster,
    run: ({ ui, uiState }) => ui.setState({ angleRaster: !uiState.angleRaster }),
  }),
  command({
    id: 'sketchComb',
    icon: 'comb',
    label: 'command.sketchComb',
    tip: 'tip.sketchComb',
    enabled: inSketch,
    active: ({ uiState }) => uiState.sketchComb,
    run: ({ ui, uiState }) => ui.setState({ sketchComb: !uiState.sketchComb }),
  }),
  command({
    id: 'showHandles',
    icon: 'showHandles',
    label: 'command.showHandles',
    tip: 'tip.showHandles',
    enabled: (context) => inSketch(context) && handles(context).length > 0,
    // All handles of one command are one batch: one step of the sketch's history.
    run: (context) => void context.app.actions.editSketch(handles(context)),
  }),
  command({
    id: 'raiseSplineDegree',
    icon: 'raiseSplineDegree',
    label: 'command.raiseSplineDegree',
    tip: 'tip.raiseSplineDegree',
    enabled: (context) => inSketch(context) && raisedDegrees(context).length > 0,
    // All splines of one command are one batch: one step of the sketch's history.
    run: (context) => void context.app.actions.editSketch(raisedDegrees(context)),
  }),
  command({
    id: 'convertSpline',
    icon: 'convertSpline',
    label: 'command.convertSpline',
    tip: 'tip.convertSpline',
    enabled: (context) => inSketch(context) && convertedSplines(context).length > 0,
    // All splines of one command are one batch: one step of the sketch's history.
    run: (context) => void context.app.actions.editSketch(convertedSplines(context)),
  }),
  ...CONSTRAINT_COMMANDS,
  command({
    id: 'convertEntities',
    icon: 'convert',
    label: 'command.convertEntities',
    tip: 'tip.convertEntities',
    enabled: (context) => inSketch(context) && derivation({ type: 'convert' }, context).length > 0,
    run: (context) => void context.app.actions.editSketch(derivation({ type: 'convert' }, context)),
  }),
  command({
    id: 'offsetEntities',
    icon: 'offset',
    label: 'command.offsetEntities',
    tip: 'tip.offsetEntities',
    enabled: (context) => inPlanarSketch(context) && canOffset(context),
    run: (context) =>
      context.ui.setState({
        dimension: {
          draft: offsetDraft(offsetSources(context), context.uiState.construction),
          place: OFFSET_PAGE,
        },
      }),
  }),
  command({
    id: 'silhouetteEntities',
    icon: 'silhouette',
    label: 'command.silhouetteEntities',
    tip: 'tip.silhouetteEntities',
    enabled: (context) => inPlaneInSpace(context) && derivation({ type: 'silhouette' }, context).length > 0,
    run: (context) => void context.app.actions.editSketch(derivation({ type: 'silhouette' }, context)),
  }),
  command({
    id: 'intersectionPoints',
    icon: 'pierce',
    label: 'command.intersectionPoints',
    tip: 'tip.intersectionPoints',
    enabled: (context) => inPlaneInSpace(context) && derivation({ type: 'intersection' }, context).length > 0,
    run: (context) => void context.app.actions.editSketch(derivation({ type: 'intersection' }, context)),
  }),
  command({
    id: 'selectAllEntities',
    icon: 'select',
    label: 'command.selectAllEntities',
    tip: 'tip.selectAllEntities',
    shortcut: ctrl('a'),
    enabled: (context) => inSketch(context) && drawnEntities(context.state).length > 0,
    run: ({ app, state }) => app.actions.select(drawnEntities(state)),
  }),
  command({
    id: 'deleteSelection',
    icon: 'trash',
    label: 'command.deleteSelection',
    tip: 'tip.deleteSelection',
    shortcut: key(DELETE_KEY),
    enabled: (context) => inSketch(context) && deletable(context).length > 0,
    run: (context) => void context.app.actions.editSketch(deletable(context)),
  }),
];

/**
 * The commands of an open feature page: apply the draft and close the page, or close it without applying. OK needs a
 * complete draft (see `draftComplete`), the confirmation the page asks for, if it asks one (see `pageConfirmed`), and
 * no field with an entry it does not take (see `UiState.untakenEntries`).
 */
const PAGE_COMMANDS: readonly Command[] = [
  command({
    id: 'commitFeature',
    icon: 'ok',
    label: 'common.ok',
    tip: 'tip.commitFeature',
    shortcut: key(ENTER_KEY),
    enabled: ({ state, uiState }) =>
      state.mode.kind === 'editFeature' &&
      draftComplete(state.mode.draft) &&
      pageConfirmed(uiState) &&
      entriesTaken(uiState),
    run: ({ app }) => void app.actions.commitFeature(),
  }),
  command({
    id: 'cancelFeature',
    icon: 'cancel',
    label: 'common.cancel',
    tip: 'tip.cancelFeature',
    shortcut: key(ESCAPE_KEY),
    enabled: ({ state }) => state.mode.kind === 'editFeature',
    run: ({ app }) => void app.actions.cancelFeature(),
  }),
];

/** Display commands for the selected Bodies, including those selected by a Face. */
const BODY_VISIBILITY = [true, false].map((hidden) =>
  command({
    id: hidden ? 'hideBody' : 'showBody',
    icon: hidden ? 'hide' : 'show',
    label: hidden ? 'command.hideBody' : 'command.showBody',
    tip: hidden ? 'tip.hideBody' : 'tip.showBody',
    enabled: (context) =>
      inModel(context) && selectedBodies(context.state).some((name) => context.state.hiddenBodies.has(name) !== hidden),
    run: ({ app, state }) => app.actions.setBodiesHidden(selectedBodies(state), hidden),
  }),
);

/** The changes that suppress the selected features, or bring them back, of those that are not so already. */
function suppressible(context: CommandContext, suppressed: boolean): readonly Revived<FeatureEdit>[] {
  const features = inModel(context) ? selectedFeatures(context.state) : [];
  return features
    .filter((feature) => feature.suppressed !== suppressed)
    .map(({ name }) => ({ type: 'suppress', feature: name, suppressed }));
}

const FEATURE_TREE_COMMANDS: readonly Command[] = [
  ...BODY_VISIBILITY,
  command({
    id: 'editFeature',
    icon: 'edit',
    label: 'command.editFeature',
    tip: 'tip.editFeature',
    enabled: (context) => inModel(context) && selectedFeature(context.state, 'featureOrFace') !== null,
    run({ app, ui, state }) {
      const selected = selectedFeature(state, 'featureOrFace');
      if (selected) {
        openFeaturePage(app, ui, selected.feature.spec, selected.feature.name);
      }
    },
  }),
  command({
    id: 'suppress',
    icon: 'suppress',
    label: 'command.suppress',
    tip: 'tip.suppress',
    enabled: (context) => suppressible(context, true).length > 0,
    run: (context) => void context.app.actions.editAll(suppressible(context, true)),
  }),
  command({
    id: 'unsuppress',
    icon: 'unsuppress',
    label: 'command.unsuppress',
    tip: 'tip.unsuppress',
    enabled: (context) => suppressible(context, false).length > 0,
    run: (context) => void context.app.actions.editAll(suppressible(context, false)),
  }),
  command({
    id: 'rollbackHere',
    icon: 'rollback',
    label: 'command.rollbackHere',
    tip: 'tip.rollbackHere',
    enabled: (context) => inModel(context) && selectedFeature(context.state) !== null,
    run({ app, state }) {
      const selected = selectedFeature(state);
      if (selected) {
        void app.actions.edit({ type: 'setRollback', position: selected.index });
      }
    },
  }),
  command({
    id: 'rollbackToEnd',
    icon: 'rollback',
    label: 'command.rollbackToEnd',
    tip: 'tip.rollbackToEnd',
    enabled: (context) =>
      inModel(context) && !!context.state.part && context.state.part.rollback < context.state.part.features.length,
    run({ app, state }) {
      if (state.part) {
        void app.actions.edit({ type: 'setRollback', position: state.part.features.length });
      }
    },
  }),
  command({
    id: 'deleteFeature',
    icon: 'trash',
    label: 'command.deleteFeature',
    tip: 'tip.deleteFeature',
    shortcut: key(DELETE_KEY),
    enabled: (context) => inModel(context) && selectedFeatures(context.state).length > 0,
    run: ({ app, state }) =>
      void app.actions.editAll(selectedFeatures(state).map(({ name }) => ({ type: 'remove', feature: name }))),
  }),
];

/**
 * The frame of the plane a context menu was opened on, or none: of a base plane as the kernel reports it, of a
 * construction plane as the main view shows it (a hidden one is not in the view and has no frame to look at).
 */
function menuPlaneFrame({ state, uiState }: CommandContext): Revived<FrameView> | null {
  const target = uiState.menu?.target;
  if (target?.kind === 'basePlane') {
    return basePlanesOf(state.connection).find((view) => view.plane === target.plane)?.frame ?? null;
  }
  if (target?.kind === 'plane') {
    return state.views.Main.planes.find((plane) => plane.name === target.name)?.frame ?? null;
  }
  return null;
}

/** The edge or the curve of a sketch a context menu was opened on, or none. */
function menuCurve({
  uiState,
}: CommandContext): { readonly kind: 'edge' | 'sketchCurve'; readonly name: NameId } | null {
  const target = uiState.menu?.target;
  return target?.kind === 'edge' || target?.kind === 'sketchCurve' ? { kind: target.kind, name: target.name } : null;
}

/** The commands that act on the selection itself. */
const SELECTION_COMMANDS: readonly Command[] = [
  command({
    id: 'selectTangentChain',
    icon: 'tangentChain',
    label: 'command.selectTangentChain',
    tip: 'tip.selectTangentChain',
    enabled: (context) => menuCurve(context) !== null,
    run(context) {
      const curve = menuCurve(context);
      if (!curve) {
        return;
      }
      const { app, ui } = context;
      void app.actions.tangentChain(curve.name).then((chain) => {
        // On a page the chain goes into the active field; elsewhere it becomes the selection.
        if (chain !== null && !addIntoDraft(app, ui, curve.kind, chain)) {
          app.actions.select(chain);
        }
      });
    },
  }),
];

const VIEW_COMMANDS: readonly Command[] = [
  command({
    id: 'viewSelector',
    icon: 'views',
    label: 'view.selector',
    tip: 'tip.viewSelector',
    shortcut: key(SPACE_KEY),
    enabled: ({ viewer }) => viewer !== null,
    active: ({ uiState }) => uiState.viewSelector !== null,
    run: ({ ui, uiState }) => ui.setState({ viewSelector: uiState.viewSelector === null ? VIEW_SELECTOR_SHOWN : null }),
  }),
  command({
    id: 'fit',
    icon: 'fit',
    label: 'command.fit',
    tip: 'tip.fit',
    shortcut: key('f'),
    enabled: ({ viewer }) => viewer !== null,
    run: ({ viewer }) => viewer?.fit(),
  }),
  command({
    id: 'normalTo',
    icon: 'normalTo',
    label: 'command.normalTo',
    tip: 'tip.normalTo',
    shortcut: key('n'),
    enabled: (context) => context.viewer !== null && inSketch(context),
    run({ viewer, state }) {
      if (viewer && state.sketch) {
        viewer.lookAt(state.sketch.frame);
      }
    },
  }),
  command({
    id: 'lookAtPlane',
    icon: 'normalTo',
    label: 'command.lookAtPlane',
    tip: 'tip.lookAtPlane',
    enabled: (context) => context.viewer !== null && menuPlaneFrame(context) !== null,
    run(context) {
      const frame = menuPlaneFrame(context);
      if (context.viewer && frame) {
        context.viewer.lookAt(frame);
      }
    },
  }),
  command({
    id: 'basePlanes',
    icon: 'planes',
    label: 'command.basePlanes',
    tip: 'tip.basePlanes',
    active: ({ uiState }) => uiState.basePlanesShown,
    run: ({ ui, uiState }) => ui.setState({ basePlanesShown: !uiState.basePlanesShown }),
  }),
  command({
    id: 'origin',
    independent: true,
    icon: 'origin',
    label: 'command.origin',
    tip: 'tip.origin',
    active: ({ uiState }) => uiState.originShown,
    run: ({ ui, uiState }) => ui.setState({ originShown: !uiState.originShown }),
  }),
  ...DISPLAY_STYLES.map((style) =>
    command({
      id: `display.${style}`,
      ...DISPLAY_STYLE_TEXTS[style],
      active: ({ uiState }) => uiState.displayStyle === style,
      run: ({ ui }) => ui.setState({ displayStyle: style }),
    }),
  ),
  command({
    id: 'basicRendering',
    icon: 'lighting',
    label: 'command.basicRendering',
    tip: 'tip.basicRendering',
    active: ({ uiState }) => uiState.evaluateSettings.display.rendering === 'basic',
    run: ({ ui, uiState }) =>
      changeEvaluateSettings(ui, 'display', {
        rendering: uiState.evaluateSettings.display.rendering === 'basic' ? 'full' : 'basic',
      }),
  }),
  command({
    id: 'materials',
    icon: 'appearance',
    label: 'command.materials',
    tip: 'tip.materials',
    active: ({ uiState }) => uiState.evaluateSettings.display.materials,
    run: ({ ui, uiState }) =>
      changeEvaluateSettings(ui, 'display', { materials: !uiState.evaluateSettings.display.materials }),
  }),
  ...STANDARD_VIEWS.map((view) =>
    command({
      id: `view.${view}`,
      icon: STANDARD_VIEW_ICONS[view],
      label: `view.${view}`,
      tip: 'tip.standardView',
      enabled: ({ viewer }) => viewer !== null,
      run: ({ viewer }) => viewer?.showStandardView(view),
    }),
  ),
];

/** Whether the kernel is stopped under the debugger. */
function debugStopped({ debug }: CommandContext): boolean {
  return debug?.state.status === 'stopped';
}

/**
 * The commands of the debugger of the kernel: run, stop and step the kernel while the Debug tab is open. The keys are
 * those of common debuggers (F5 continue, F6 pause, F10 step over, F11 step into, Shift+F11 step out).
 */
const DEBUG_COMMANDS: readonly Command[] = [
  command({
    id: 'debug.continue',
    icon: 'continue',
    label: 'command.debugContinue',
    tip: 'tip.debugContinue',
    independent: true,
    shortcut: key('f5'),
    enabled: debugStopped,
    run: ({ debug }) => void debug?.debugger.actions.continue(),
  }),
  command({
    id: 'debug.pause',
    icon: 'pause',
    label: 'command.debugPause',
    tip: 'tip.debugPause',
    independent: true,
    shortcut: key('f6'),
    enabled: ({ debug }) => debug?.state.status === 'running',
    run: ({ debug }) => void debug?.debugger.actions.pause(),
  }),
  command({
    id: 'debug.stepOver',
    icon: 'stepOver',
    label: 'command.debugStepOver',
    tip: 'tip.debugStepOver',
    independent: true,
    shortcut: key('f10'),
    enabled: debugStopped,
    run: ({ debug }) => void debug?.debugger.actions.stepOver(),
  }),
  command({
    id: 'debug.stepInto',
    icon: 'stepInto',
    label: 'command.debugStepInto',
    tip: 'tip.debugStepInto',
    independent: true,
    shortcut: key('f11'),
    enabled: debugStopped,
    run: ({ debug }) => void debug?.debugger.actions.stepInto(),
  }),
  command({
    id: 'debug.stepOut',
    icon: 'stepOut',
    label: 'command.debugStepOut',
    tip: 'tip.debugStepOut',
    independent: true,
    shortcut: STEP_OUT_SHORTCUT,
    enabled: debugStopped,
    run: ({ debug }) => void debug?.debugger.actions.stepOut(),
  }),
  evaluateCommand('xray', 'xray', 'command.xray', 'tip.xray'),
  command({
    id: 'debug.hideModel',
    icon: 'hide',
    label: 'command.debugHideModel',
    tip: 'tip.debugHideModel',
    independent: true,
    active: ({ uiState }) => uiState.debugModelHidden,
    run: ({ ui, uiState }) => ui.setState({ debugModelHidden: !uiState.debugModelHidden }),
  }),
  command({
    id: 'debug.docs',
    icon: 'docs',
    label: 'command.debugDocs',
    tip: 'tip.debugDocs',
    independent: true,
    run: ({ environment }) => environment.openPage(`${DOCS_PATH}/`),
  }),
];

/** The Evaluate tools that also work while a feature's page is open, on the part as the page shows it. */
const TOOLS_ON_PAGES: ReadonlySet<EvaluateTool> = new Set([
  'section',
  'zebra',
  'contours',
  'sides',
  'draftAnalysis',
  'curvature',
  'comb',
  'continuity',
]);

/** What an Evaluate tool switches on in the view when it opens, beyond its panel. */
function openedDisplay(tool: EvaluateTool, uiState: UiState, state: AppState): Partial<UiState> {
  switch (tool) {
    case 'zebra':
    case 'contours':
    case 'sides':
    case 'draftAnalysis':
    case 'curvature':
      return { faceAnalysis: tool };
    case 'section':
      return { section: uiState.section ?? defaultSection(state), sectionShown: true };
    case 'measure':
    case 'massProperties':
    case 'interference':
    case 'comb':
    case 'continuity':
    case 'appearance':
    case 'xray':
      return {};
  }
}

/**
 * The command of an Evaluate tool: it opens the tool in the left column (and switches on what the tool shows in the
 * view: its analysis of the faces, the section), or closes the tool; one tool is open at a time. What a tool shows in
 * the view stays on when it closes; the tool's panel switches it off. While another tab is in front, no panel shows,
 * and the command of an analysis of the faces switches the analysis on and off, e.g. by its key from the page of a
 * feature.
 */
function evaluateCommand(
  tool: EvaluateTool,
  icon: IconName,
  label: MessageKey,
  tip: MessageKey,
  shortcut?: Shortcut,
): Command {
  return command({
    ...(shortcut ? { shortcut } : {}),
    id: tool,
    icon,
    label,
    tip,
    enabled: (context) =>
      TOOLS_ON_PAGES.has(tool)
        ? isReady(context.state) && (context.state.mode.kind === 'model' || context.state.mode.kind === 'editFeature')
        : inModel(context),
    active: ({ uiState }) => uiState.evaluateTool === tool,
    run: ({ ui, uiState, state }) => {
      const opened = { evaluateTool: tool, ...openedDisplay(tool, uiState, state) };
      if (uiState.commandTab !== 'evaluate' && 'faceAnalysis' in opened) {
        ui.setState(uiState.faceAnalysis === tool ? { faceAnalysis: null, evaluateTool: null } : opened);
      } else {
        ui.setState(uiState.evaluateTool === tool ? { evaluateTool: null } : opened);
      }
    },
  });
}

/** The commands of the tools that measure, analyse and dress the part, on the Evaluate tab. */
const EVALUATE_COMMANDS: readonly Command[] = [
  evaluateCommand('measure', 'measure', 'command.measure', 'tip.measure'),
  evaluateCommand('massProperties', 'massProperties', 'command.massProperties', 'tip.massProperties'),
  evaluateCommand('interference', 'interference', 'command.interference', 'tip.interference'),
  evaluateCommand('section', 'section', 'command.section', 'tip.section'),
  evaluateCommand('zebra', 'zebra', 'command.zebra', 'tip.zebra', key('z')),
  evaluateCommand('contours', 'contours', 'command.contours', 'tip.contours', key('h')),
  evaluateCommand('sides', 'sides', 'command.sides', 'tip.sides', key('i')),
  evaluateCommand('draftAnalysis', 'draftAnalysis', 'command.draftAnalysis', 'tip.draftAnalysis'),
  evaluateCommand('curvature', 'curvature', 'command.curvature', 'tip.curvature'),
  evaluateCommand('comb', 'comb', 'command.comb', 'tip.comb'),
  evaluateCommand('continuity', 'continuity', 'command.continuity', 'tip.continuity'),
  evaluateCommand('appearance', 'appearance', 'command.appearance', 'tip.appearance'),
];

/** The tests that changed in the last run of the part tests. */
function changedTests({ partTests }: CommandContext): string[] {
  return partTests?.state.report?.tests.filter((t) => t.verdict === 'changed').map((t) => t.test) ?? [];
}

/**
 * The commands of the part tests on the Debug tab: show them (and run them the first time), keep the open part as a
 * new test, and approve every changed test.
 */
const PART_TEST_COMMANDS: readonly Command[] = [
  command({
    id: 'tests.show',
    icon: 'tests',
    label: 'command.partTests',
    tip: 'tip.partTests',
    enabled: ({ partTests }) => partTests !== null,
    active: ({ uiState }) => uiState.debugColumn === 'tests',
    run({ ui, uiState, partTests }) {
      if (uiState.debugColumn === 'tests') {
        void partTests?.partTests.actions.run();
      }
      ui.setState({ debugColumn: 'tests' });
    },
  }),
  command({
    id: 'tests.save',
    icon: 'save',
    label: 'command.saveAsTest',
    tip: 'tip.saveAsTest',
    enabled: (context) =>
      context.partTests !== null && inModel(context) && (context.state.part?.features.length ?? 0) > 0,
    run({ ui, partTests }) {
      ui.setState({ debugColumn: 'tests' });
      partTests?.partTests.actions.startDraft();
    },
  }),
  command({
    id: 'tests.approve',
    icon: 'ok',
    label: 'command.approveChanged',
    tip: 'tip.approveChanged',
    enabled: (context) => context.partTests?.state.status === 'idle' && changedTests(context).length > 0,
    run: (context) => void context.partTests?.partTests.actions.approve(changedTests(context)),
  }),
];

/** The commands about the variables of the part: the equations dialog. */
const VARIABLE_COMMANDS: readonly Command[] = [
  command({
    id: 'equations',
    icon: 'equations',
    label: 'command.equations',
    tip: 'tip.equations',
    enabled: inModel,
    run: ({ ui }) => ui.setState({ partDialog: { kind: 'equations' } }),
  }),
];

/** Every command. */
export const COMMANDS: readonly Command[] = [
  ...FILE_COMMANDS,
  SEARCH_COMMAND,
  ...FEATURE_COMMANDS,
  ...PAGE_COMMANDS,
  ...SKETCH_COMMANDS,
  ...SUBD_COMMANDS,
  ...ASSEMBLY_COMMANDS,
  ...FEATURE_TREE_COMMANDS,
  ...SELECTION_COMMANDS,
  ...VIEW_COMMANDS,
  ...EVALUATE_COMMANDS,
  ...VARIABLE_COMMANDS,
  ...DEBUG_COMMANDS,
  ...PART_TEST_COMMANDS,
];

const BY_ID = new Map(COMMANDS.map((entry) => [entry.id, entry]));

/**
 * The command with an id.
 *
 * # Preconditions
 * `id` is the id of a command of the registry.
 */
export function commandById(id: string): Command {
  const found = BY_ID.get(id);
  if (!found) {
    throw new Error(`no command ${id}`);
  }
  return found;
}

/** The ids of the commands of the constraint kinds, as the Sketch tab names them. */
function constraints(...kinds: readonly ConstraintKind[]): readonly string[] {
  return kinds.map((kind) => `constraint.${kind}`);
}

/**
 * The panels of each tab of the command toolbar, in order. A command is in one panel of a tab only; a command of a
 * tab that has no panel is not on the bar, and the search does not find it by its tab.
 */
export const COMMAND_TAB_PANELS: { readonly [T in CommandTab]: readonly CommandPanel[] } = {
  debug: [
    panel({
      id: 'run',
      label: 'panel.run',
      sections: [['debug.continue', 'debug.pause']],
      promoted: ['debug.continue', 'debug.pause'],
    }),
    panel({
      id: 'step',
      label: 'panel.step',
      sections: [['debug.stepOver', 'debug.stepInto', 'debug.stepOut']],
      promoted: ['debug.stepOver', 'debug.stepInto', 'debug.stepOut'],
    }),
    panel({
      id: 'tests',
      label: 'panel.tests',
      sections: [['tests.show', 'tests.save', 'tests.approve']],
      promoted: ['tests.show', 'tests.save', 'tests.approve'],
    }),
    panel({
      id: 'tools',
      label: 'panel.tools',
      sections: [['debug.hideModel', 'debug.docs']],
      promoted: ['debug.hideModel', 'debug.docs'],
    }),
  ],
  evaluate: [
    panel({
      id: 'measure',
      label: 'panel.measure',
      sections: [['measure', 'massProperties', 'interference', 'section']],
      promoted: ['measure', 'massProperties', 'section'],
    }),
    panel({
      id: 'analyze',
      label: 'panel.analyze',
      sections: [['zebra', 'contours', 'sides', 'draftAnalysis', 'curvature', 'comb', 'continuity']],
      promoted: ['zebra', 'contours', 'curvature'],
    }),
    panel({
      id: 'display',
      label: 'panel.display',
      sections: [['appearance', 'xray']],
      promoted: ['appearance', 'xray'],
    }),
  ],
  features: [
    ...featurePanels('features'),
    panel({ id: 'tools', label: 'panel.tools', sections: [['equations']], promoted: ['equations'] }),
  ],
  surfaces: featurePanels('surfaces'),
  subd: SUBD_TAB_PANELS,
  assembly: ASSEMBLY_TAB_PANELS,
  sketch: [
    panel({
      id: 'sketch',
      label: 'panel.sketch',
      sections: [['finishSketch', 'tool.select', 'selectAllEntities'], ['surfaceSketch']],
      promoted: ['finishSketch', 'tool.select'],
    }),
    panel({
      id: 'draw',
      label: 'panel.draw',
      sections: [
        ['tool.line', 'tool.rect', 'tool.centerRect', 'tool.slot', 'tool.polygon'],
        ['tool.circle', 'tool.ellipse', 'tool.arc', 'tool.threePointArc', 'tool.tangentArc', 'tool.conic'],
        ['tool.spline', 'tool.controlPointSpline', 'tool.text', 'tool.point'],
      ],
      promoted: ['tool.line', 'tool.rect', 'tool.circle'],
    }),
    panel({
      id: 'constrain',
      label: 'panel.constrain',
      sections: [
        ['tool.dimension', ...constraints('equalLength', 'equalRadius')],
        constraints('horizontal', 'vertical', 'depth', 'parallel', 'perpendicular', 'collinear'),
        constraints('coincident', 'midpoint', 'pointOnCurve', 'concentric', 'symmetric', 'fix', 'pierce', 'onPlane'),
        constraints('tangent', 'curvatureContinuous', 'g3'),
      ],
      promoted: ['tool.dimension', 'constraint.coincident', 'constraint.tangent'],
    }),
    panel({
      id: 'modify',
      label: 'panel.modify',
      sections: [
        ['tool.trim', 'tool.split', 'tool.extend', 'tool.fillet', 'tool.chamfer', 'tool.bridge', 'deleteSelection'],
        ['tool.mirror', 'tool.linearPattern', 'tool.circularPattern', 'tool.curvePattern'],
        ['showHandles', 'tool.insertSplinePoint', 'raiseSplineDegree', 'convertSpline'],
      ],
      promoted: ['tool.trim', 'tool.extend', 'tool.fillet'],
    }),
    panel({
      id: 'derive',
      label: 'panel.derive',
      sections: [['convertEntities', 'offsetEntities', 'silhouetteEntities', 'intersectionPoints']],
      promoted: ['convertEntities', 'offsetEntities'],
    }),
    panel({
      id: 'aids',
      label: 'panel.aids',
      sections: [
        ['construction', 'grid', 'angleRaster'],
        ['sketchComb', 'strainTint', 'strainTintAngles'],
      ],
      promoted: ['construction', 'grid', 'sketchComb'],
    }),
  ],
};

/**
 * The commands of the panels of a tab, in the order of the panels and their menus.
 *
 * # Preconditions
 * None.
 */
export function commandsOnTab(tab: CommandTab): readonly string[] {
  return COMMAND_TAB_PANELS[tab].flatMap((entry) => entry.sections.flat());
}

/** A command listed on a tab, with the tab it is shown under. */
export interface TabCommand {
  readonly id: string;
  readonly tab: CommandTab;
}

/**
 * The commands listed on the tabs `tabs`, each once, in the order of the tabs, their panels and their menus. A command
 * that is on several tabs (e.g. Extrude on Features and on Surfaces) is shown under the tab `current` if it is on it,
 * and under the first tab of `tabs` that lists it otherwise.
 *
 * # Preconditions
 * None.
 */
export function tabCommands(tabs: readonly CommandTab[], current: CommandTab): readonly TabCommand[] {
  const listed = new Map<string, CommandTab>();
  for (const tab of tabs) {
    for (const id of commandsOnTab(tab)) {
      if (!listed.has(id) || tab === current) {
        listed.set(id, tab);
      }
    }
  }
  return [...listed].map(([id, tab]) => ({ id, tab }));
}

/** A menu of the title bar: its name and its commands in sections. */
export interface TitleMenu {
  readonly id: string;
  readonly label: MessageKey;
  readonly sections: readonly (readonly string[])[];
}

/**
 * The menus of the title bar, after the brand: the file, made, opened, stored and exchanged, and what the application
 * is.
 */
export const TITLE_MENUS: readonly TitleMenu[] = [
  {
    id: 'file',
    label: 'menu.file',
    sections: [
      ['newPart', 'newAssembly', 'openPart'],
      ['savePart', 'downloadPart'],
      ['importStep', 'exportStep', 'exportStl'],
    ],
  },
  { id: 'about', label: 'menu.about', sections: [['showVersion']] },
];

/** The commands of the title bar as buttons after its menus. */
export const TITLE_COMMANDS: readonly string[] = ['undo', 'redo'];

/** The commands of the title bar as buttons at its end, after the choice of the language. */
export const TITLE_END_COMMANDS: readonly string[] = ['requestLog', 'bugReport'];

/**
 * The commands of the context menu of selected features of the kinds `kinds` in the tree: those every feature has, and
 * among them those that all these kinds have (e.g. Edit Sketch for a sketch, Edit SubD for a SubD), never those of
 * other kinds. Those that act on one feature only are disabled while several are selected.
 *
 * # Preconditions
 * `kinds` has at least one kind.
 */
export function featureMenu(kinds: readonly FeatureKind[]): readonly string[] {
  const [first = [], ...others] = kinds.map((kind) => FEATURES[kind].treeMenu);
  return [
    'editFeature',
    ...first.filter((id) => others.every((menu) => menu.includes(id))),
    'suppress',
    'unsuppress',
    'rollbackHere',
    'rollbackToEnd',
    'deleteFeature',
  ];
}

/**
 * The commands that act on a plane (a base plane or a construction plane) in a context menu, after those that place a
 * feature on it.
 */
export const PLANE_MENU: readonly string[] = ['lookAtPlane'];

/** The commands for selected Bodies in the feature tree. */
export const BODY_MENU: readonly string[] = ['hideBody', 'showBody', 'deleteBody'];

/** The commands that act on an edge or a curve of a sketch in a context menu. */
export const CURVE_MENU: readonly string[] = ['selectTangentChain'];

/**
 * The commands of the context menu of the 3D view, in every mode: the fit, the view selector with all standard views,
 * and the most used of them directly.
 */
export const VIEW_MENU: readonly string[] = ['fit', 'viewSelector', SEPARATOR, ...STANDARD_VIEW_COMMANDS];
