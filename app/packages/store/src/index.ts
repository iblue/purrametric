// The state of the application and its flows between the UI and the kernel.
export type { AutosaveStorage, BusyState, RequestLogEntry, RequestStatus, Transport } from '@purrametric/kernel-client';
export {
  type App,
  type AppActions,
  type AppDependencies,
  type AppState,
  type Connection,
  createApp,
  DRAG_TAG,
  type ModelViewListener,
  PREVIEW_TAG,
} from './app-store';
export { type FeatureDraft, type Mode, MODEL_MODE, type PreviewState, type Spec } from './mode';
export { addNames, EMPTY_NAMES, NAME_TEXT_DEPTH, type NameTable, nameText, type NameVocabulary } from './names';
export type { Notice, NoticeMessage } from './notices';
export { bodyNames, isReady, type SketchStatus, sketchStatus, type ViewChoice, viewChoice } from './selectors';
export type {
  ConstraintDraft,
  EntityDraft,
  SketchAction,
  SketchOpResult,
  SketchPosition,
  SketchRef,
  Ticket,
} from './sketch-actions';
export {
  bodyOfFace,
  type ComposedView,
  composeView,
  EMPTY_VIEW,
  EMPTY_VIEWS,
  fullModelView,
  type ModelViews,
  sketchOfRegion,
  VIEW_KINDS,
} from './views';
