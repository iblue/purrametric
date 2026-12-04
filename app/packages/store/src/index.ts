// The state of the application and its flows between the UI and the kernel, the debugger of the native kernel, and the
// part tests of the kernel, and the bug reports.
export type {
  AutosaveStorage,
  BusyState,
  KeptPart,
  DapChannel,
  DebugProtocol,
  RequestLogEntry,
  RequestStatus,
  SafeStorage,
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
  type Evaluation,
  type EvaluationAnswer,
  type EvaluationKind,
  type EvaluationQuery,
  type Evaluations,
  EVALUATION_KINDS,
  NO_EVALUATIONS,
  PREVIEW_TAG,
  REFRESH_DELAY_MS,
  REFRESH_TAG,
  type SmoothNeighbours,
  type StepExport,
} from './app-store';
export { type Font, type FontLibrary, memoryFonts } from './fonts';
export { documentLabel, labelledDocument, type PartDocument, partName, UNNAMED } from './document';
export {
  memoryLibrary,
  newestFirst,
  type PartLibrary,
  type RenameResult,
  type StoredPart,
  type StoreResult,
} from './part-library';
export {
  createDebugger,
  type Debugger,
  type DebuggerActions,
  type DebuggerDependencies,
  type DebuggerState,
  type DebugStatus,
  type DrawFailure,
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
export { bodiesOf, type HoverSource, hoveredObjects, hoveredRows, makersOf, type ViewHoverSource } from './hover';
export { dragQuality, fineQuality } from './mesh-quality';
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
export {
  type FeatureDraft,
  type Mode,
  MODEL_MODE,
  type PreviewAnswer,
  type PreviewState,
  type PreviewMode,
  type Spec,
} from './mode';
export {
  addNames,
  EMPTY_NAMES,
  NAME_TEXT_DEPTH,
  nameLabel,
  type NameTable,
  nameText,
  ownNameLabel,
  type NameVocabulary,
  toggled,
} from './names';
export type { Notice, NoticeMessage } from './notices';
export {
  activeView,
  inputView,
  basePlanesOf,
  bodyNames,
  isReady,
  isSurfaceSketch,
  markedErrors,
  type PlacedFeature,
  selectedFeature,
  shownAnswer,
  type SketchStatus,
  sketchHolds,
  sketchStatus,
  surfaceSketchOfRegion,
} from './selectors';
export {
  named,
  type Op,
  type Ref,
  resolveRef,
  SketchBatch,
  type SketchOpResult,
  type SketchPosition,
  turned,
} from './sketch-batch';
export type { OpenFlat } from './surface-sketch';
export {
  bodyOfFace,
  facesAndEdgesBesides,
  facesWithEdges,
  isTopologyOf,
  sketchOfCurve,
  sketchOfRegion,
  sketchProfile,
  type ViewObject,
  viewObjects,
  viewMiddle,
  viewPolylines,
} from './views';
