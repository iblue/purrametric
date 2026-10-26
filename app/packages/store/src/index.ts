// The state of the application and its flows between the UI and the kernel, the debugger of the native kernel, and the
// part tests of the kernel, and the bug reports.
export type {
  AutosaveStorage,
  BusyState,
  DapChannel,
  DebugProtocol,
  RequestLogEntry,
  RequestStatus,
  Transport,
} from '@purrametric/kernel-client';
export {
  type App,
  type AppActions,
  type AppDependencies,
  type BugCapture,
  type AppState,
  type Connection,
  createApp,
  DRAG_TAG,
  type Inspected,
  type ModelViewListener,
  PREVIEW_TAG,
} from './app-store';
export {
  createDebugger,
  type Debugger,
  type DebuggerActions,
  type DebuggerDependencies,
  type DebuggerState,
  type DebugStatus,
  type DrawnVariable,
  drawnValues,
  type Inspection,
  isOpen,
  memberPath,
  opensAtStop,
  type ShownSource,
  MAIN_THREAD,
  STACK_DEPTH,
  type TextView,
  type VariablePath,
} from './debugger';
export {
  type BugReporter,
  type BugReporterActions,
  type BugReporterDependencies,
  type BugReporterState,
  type BugReportError,
  type BugReportStatus,
  createBugReporter,
  type MarkedKind,
  type MarkedObject,
  kernelBugsIn,
} from './bug-reports';
export { holdsBytes } from './debug-text';
export { type Held, type HeldMode, heldIds, heldNames, renamedHeld, type SpecNames } from './held';
export {
  createPartTests,
  type PartTests,
  type PartTestsActions,
  type PartTestsDependencies,
  type PartTestsError,
  type PartTestsState,
  type PartTestsStatus,
} from './part-tests';
export { bodiesOf, type HoverSource, hoveredObjects, hoveredRows, makersOf } from './hover';
export {
  addressIn,
  decodeDrawing,
  drawingCall,
  type DrawingCall,
  drawingKey,
  isIdType,
  memberExpression,
  type NamedVariable,
  WORLD_TYPE,
  worldAmong,
} from './debug-drawing';
export { type FeatureDraft, type Mode, MODEL_MODE, type PreviewAnswer, type PreviewState, type Spec } from './mode';
export { addNames, EMPTY_NAMES, NAME_TEXT_DEPTH, type NameTable, nameText, type NameVocabulary } from './names';
export type { Notice, NoticeMessage } from './notices';
export {
  bodyNames,
  isReady,
  shownAnswer,
  type SketchStatus,
  sketchStatus,
  type ViewChoice,
  viewChoice,
} from './selectors';
export {
  named,
  type Op,
  type Ref,
  resolveRef,
  SketchBatch,
  type SketchOpResult,
  type SketchPreviewResult,
  type SketchPosition,
} from './sketch-batch';
export {
  bodyOfFace,
  type ComposedView,
  composeView,
  EMPTY_VIEW,
  EMPTY_VIEWS,
  fullModelView,
  isTopologyOf,
  type ModelViews,
  sketchOfRegion,
  VIEW_KINDS,
  type ViewObject,
  viewObjects,
} from './views';
