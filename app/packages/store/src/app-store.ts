// The state of the application and the flows between the UI and the kernel. The kernel holds the document, a part or
// an assembly; the store holds what the kernel last reported (the part, the views, the names, the open sketch, the
// assembly with the meshes of its definitions) and what the user does with it: the selection, the hover, the mode with
// its draft, the document with its name, stored in the browser's library of parts. No component talks to the kernel
// or the library; every request goes through an action here.
import {
  type AutosaveStorage,
  type BusyState,
  changedPart,
  changesDocument,
  type ClientEvent,
  documentKind,
  type EarlierFiles,
  type ExchangeTimes,
  isUnlocated,
  KernelClient,
  replacedDocument,
  type RequestLogEntry,
  type RequestOptions,
  type RequestOutcome,
  type SessionLossCause,
  type Transport,
} from '@purrametric/kernel-client';
import {
  type AssemblyInterferenceView,
  type AssemblyRequest,
  type BasePlaneView,
  type BomRowView,
  type BomStructureView,
  type CapturedName,
  type CapturedObject,
  type CopyLossView,
  type CurveImageKind,
  type DebugInspection,
  type DimensionCandidate,
  type DimensionPick,
  type DriverView,
  type EvaluationView,
  type FeatureEdit,
  type FeatureParameter,
  type FeatureView,
  type FrameView,
  composeView,
  EMPTY_VIEWS,
  type InterferenceOptionsView,
  type InterferenceRegionView,
  type LightestNetView,
  type MateKindCode,
  type MateReferenceView,
  type MeshQualityView,
  type ModelView,
  type ModelViews,
  type NameId,
  type NumberKindView,
  type ElementSection,
  type ElementSizeView,
  type OptimizationProgress,
  type OccurrenceSolidView,
  type OccurrenceView,
  type PartView,
  type PlaneDefinition,
  type SnapPointView,
  type ReplyBody,
  type RequestBody,
  type RequestError,
  type Revived,
  type SketchView,
  type SubdElement,
  type SubdExport,
  type SubdFindingsView,
  type SubdKinds,
  type SubdOp,
  type SubdSelectQuery,
  type SubdSoftSelection,
  sendsMeshOf,
  type UnwrapStageView,
  type VariableView,
  viewChanges,
} from '@purrametric/protocol';
import { createStore, type StoreApi } from 'zustand/vanilla';

import {
  assemblyChange,
  type AssemblyDocument,
  type AssemblyPage,
  composeAssembly,
  occurrenceAt,
  placedOf,
  withPlaced,
} from './assembly';

import {
  type DraftHistory,
  type DraftMove,
  draftAfter,
  draftBefore,
  EMPTY_DRAFT_HISTORY,
  stepRecorder,
  withStep,
} from './draft-history';
import { documentLabel, labelledDocument, type PartDocument, partName, UNNAMED } from './document';
import {
  type IndexField,
  type IndexScope,
  type SpecNumbers,
  withExpression,
  withNumbers,
  withoutIndex,
} from './drivers';
import type { Font, FontLibrary } from './fonts';
import {
  type DraftPick,
  type DraftPicks,
  type CageStep,
  type FeatureDraft,
  isDecided,
  solvedDraft,
  type Mode,
  MODEL_MODE,
  type PreviewMode,
  type PreviewState,
  type Spec,
} from './mode';
import { addNames, EMPTY_NAMES, type NameTable, toggled } from './names';
import { type Held, type HeldMode, heldIds, heldNames, renamedHeld, type SpecNames } from './held';
import type { Notice, NoticeMessage } from './notices';
import type { PartLibrary, StoredPart, StoreResult } from './part-library';
import { type Neighbour, neighbourAt, outsideObjects } from './outside';
import { shownAnswer, sketchHolds } from './selectors';
import type { Op, SketchOpResult, SketchPosition } from './sketch-batch';
import { studyInputs, StudyVisibility } from './optimization';
import { dragQuality, fineQuality } from './mesh-quality';
import { isTopologyOf, sketchProfile } from './views';
import { keptFlat, type OpenFlat } from './surface-sketch';
import {
  ALL_KINDS,
  applySubdView,
  deviationsAfter,
  EMPTY_SUBD,
  heldSelection,
  holdsElement,
  keptAfter,
  selectionOf,
  type SubdDisplay,
  type SubdState,
  type SubdToolChoice,
  type SubdValue,
  toggledElement,
  withElements,
} from './subd';

/** The replace tag of previews: a newer preview, or the end of the preview, supersedes one still waiting. */
export const PREVIEW_TAG = 'preview';

/**
 * The replace tag of previews of the open sketch: a newer preview, or the end of the preview, supersedes one still
 * waiting.
 */
export const SKETCH_PREVIEW_TAG = 'sketchPreview';

/**
 * The replace tag of previews of the open cage: a newer preview, or the end of the preview, supersedes one still
 * waiting, so that a drag sends the newest position only.
 */
export const SUBD_PREVIEW_TAG = 'subdPreview';

/** The role, in its name, of what a sketch takes an object of the model as: the image of an edge or a vertex. */
const IMAGE_ROLE = 'Projected';

/** The replace tag of questions about the points to snap to: only the newest question waiting is sent. */
const SNAP_POINTS_TAG = 'snapPoints';

/** The tag of the questions for a stage of Unwrap and Wrap: one asked while another waits replaces it. */
const UNWRAP_STAGE_TAG = 'unwrapStage';

/** The tag of the evaluations of a table of variables being edited: only the newest waiting table is sent. */
const EVALUATE_VARIABLES_TAG = 'evaluateVariables';

/**
 * The prefix of the replace tags of evaluations, one tag per kind: only the newest waiting question of a kind needs
 * answering (e.g. the newest density or body selection of the mass properties), while questions of different kinds
 * (the measure and the curvature map shown together) do not replace each other.
 */
const EVALUATION_TAG = 'evaluate.';

/** The replace tag of drag steps in the sketch: only the newest pointer position waiting is sent. */
export const DRAG_TAG = 'drag';

/** The replace tag of refreshes of the views at a finer quality: only the newest waiting is sent. */
export const REFRESH_TAG = 'refresh';

/**
 * How long the size of a pixel must rest before the views are asked for at a finer quality, in milliseconds: a zoom
 * gesture (the wheel, a pinch, a transition of the camera) crosses several steps of the ladder of chords within a
 * fraction of a second, and each step would be a tessellation of every face of the main view and the base view; a
 * fifth of a second is longer than the pause between two notches of a wheel and short enough that the finer meshes
 * arrive as the eye settles on the zoomed view.
 */
export const REFRESH_DELAY_MS = 200;

/** Where the store stands with the kernel. */
export type Connection =
  | { readonly status: 'connecting' }
  | { readonly status: 'ready'; readonly build: string; readonly basePlanes: readonly Revived<BasePlaneView>[] }
  | { readonly status: 'incompatible'; readonly kernelVersion: number }
  | { readonly status: 'unreachable' };

/** The part captured for a bug report (see `AppActions.captureBug`). */
export interface BugCapture {
  /** The applied part. */
  readonly part: string;
  /** The part with what the user tries, or none if the user tries nothing or the draft could not be applied. */
  readonly attempted: string | null;
  /** Why the draft could not be applied to the part, if it could not. */
  readonly refused: Revived<RequestError> | null;
  /** The text of every name the draft refers to, for developers. */
  readonly names: readonly Revived<CapturedName>[];
  /** The objects asked about, with what the kernel knows of them. */
  readonly objects: readonly Revived<CapturedObject>[];
}

/** The state of the application. */
export interface AppState {
  readonly connection: Connection;
  /** Whether a running request can be cancelled. */
  readonly canCancel: boolean;
  /** What the kernel is working on, if anything. */
  readonly busy: BusyState | null;
  /**
   * Since when the kernel of the earlier application locates a file the user opened, in milliseconds of the store's
   * clock; none while it locates none.
   */
  readonly locating: number | null;
  /** The part as last applied, or none before the kernel sent one. */
  readonly part: Revived<PartView> | null;
  /**
   * The autosaved part, in the kernel's file format, that did not open when the session last opened it, so that the
   * session began with an empty part instead; none if it opened. For developers, e.g. in a bug report.
   */
  readonly unopened: string | null;
  /** The user's document, a part or an assembly: its name, and whether the library holds it. */
  readonly document: PartDocument;
  /**
   * The number of the part the session holds: it counts up whenever another part takes its place (a new or an opened
   * part, an empty one instead of a kept part that did not open, a part of the assembly edited in context, or the
   * assembly again when that ends), so that a name kept beside the number (a sketch on the clipboard) belongs to the
   * part as long as the number stays.
   */
  readonly partNumber: number;
  /**
   * The number of the document the session holds: it counts up whenever a document takes the place of what was held (a
   * new or an opened one, the kept one when the application starts, an empty one instead of a kept one that did not
   * open), and stays while the session that holds it is replaced. A flow that awaited tells by it whether the document
   * it worked on is still held.
   */
  readonly documentNumber: number;
  /**
   * The assembly the session holds, none while it holds a part. While a part of it is edited in context, `part` and
   * the views are that part's, in the frame of the occurrence it is edited from, the frame the assembly's poses are in.
   */
  readonly assembly: AssemblyDocument | null;
  readonly views: ModelViews;
  /**
   * Counts the changes of the views but for those of the quality of their meshes alone: views with the same number show
   * the same objects in the same shape.
   */
  readonly viewsShape: number;
  /** Bodies hidden for display in this document session. The input to modeling commands stays complete. */
  readonly hiddenBodies: ReadonlySet<NameId>;
  /** Where a running optimization cuts its elements for display; none shows their number alone. */
  readonly elementSection: ElementSection | null;
  readonly names: NameTable;
  /** The selected objects. In the model: Bodies, Faces, Edges, Vertices, regions, features; in a sketch: its objects. */
  readonly selection: readonly NameId[];
  /** The object under the pointer, or none. */
  readonly hover: NameId | null;
  /** Whether hover comes from a reference field, whose source geometry must be visible through the result. */
  readonly hoverReference: boolean;
  readonly mode: Mode;
  /** The open sketch, while the mode is `sketch`. */
  readonly sketch: Revived<SketchView> | null;
  /**
   * How many changes of the history of the open sketch (an edit, the end of a drag, an undo, a redo) or of its being open
   * wait for their answer: while there are any, `sketch` is not yet what the user will see.
   */
  readonly sketchChanges: number;
  /** The open cage with its surface and the state of its mode, while the mode is `subd`. */
  readonly subd: SubdState | null;
  /**
   * The flat of the open Surface Sketch, kept from the reply that opened it (the kernel sends its laid Faces only then);
   * none without an open sketch that lies on Faces.
   */
  readonly flat: OpenFlat | null;
  /**
   * The components around the part edited in context that the open sketch knows the objects of, in the order it met
   * them (see `AppActions.meetNeighbour`); empty without an open sketch and outside an edit in context.
   */
  readonly neighbours: readonly Neighbour[];
  /** The steps of the open page of a feature, which its undo goes back over; empty without one. */
  readonly draftHistory: DraftHistory;
  /**
   * What the curves outside the open sketch become in it, by their names, as the kernel said with the points to snap to
   * (see `AppActions.snapPoints`); without a curve the sketch cannot take or sees as a point. Empty without an open
   * sketch, before the first answer and in a Surface Sketch.
   */
  readonly curveImages: ReadonlyMap<NameId, Revived<CurveImageKind>>;
  /** Messages for the user, oldest first. */
  readonly notices: readonly Notice[];
  readonly requestLog: readonly RequestLogEntry[];
  /** What the kernel told about the object the inspector of the debug tools shows, or none. */
  readonly inspection: Inspected | null;
  /** The evaluations of the model as last asked of the kernel, by kind, with their answers once they are there. */
  readonly evaluations: Evaluations;
  /** The fonts texts can be set in: those of the application, then those the user loaded. */
  readonly fonts: readonly Font[];
}

/**
 * The questions about the model that the Evaluate tools ask the kernel, each answered by a reply of the same type: mass
 * properties, the measure of picked objects, the direction of a plane or line, the continuity of edges, curvature
 * combs, the maps of the curvatures and of the normals over the shown meshes, the curvature at a point, which solids
 * interfere, and the region of a pair of them.
 */
export type EvaluationKind =
  | 'massProperties'
  | 'measure'
  | 'direction'
  | 'continuity'
  | 'comb'
  | 'optimizationGuides'
  | 'optimizationMap'
  | 'curvatureMap'
  | 'normalMap'
  | 'curvatureAt'
  | 'interference'
  | 'interferenceRegion'
  | 'xray';

/** The kinds of evaluations, each once. */
export const EVALUATION_KINDS: readonly EvaluationKind[] = [
  'massProperties',
  'measure',
  'direction',
  'continuity',
  'comb',
  'optimizationGuides',
  'optimizationMap',
  'curvatureMap',
  'normalMap',
  'curvatureAt',
  'interference',
  'interferenceRegion',
  'xray',
];

/** The Faces a Surface Sketch can take next, as the kernel finds them (see `AppActions.smoothNeighbours`). */
export type SmoothNeighbours = Omit<Extract<Revived<ReplyBody>, { readonly type: 'smoothNeighbours' }>, 'type'>;

/** What a STEP file holds and is called: the request of `exportStep` without its type. */
export type StepExport = Omit<Extract<Revived<RequestBody>, { readonly type: 'exportStep' }>, 'type'>;

/** What an STL file holds and how accurately: the request of `exportStl` without its type. */
export type StlExport = Omit<Extract<Revived<RequestBody>, { readonly type: 'exportStl' }>, 'type'>;

/** A written STL file: its bytes (a view on the reply of the kernel), its triangles and its deviation in mm. */
export interface StlWritten {
  readonly bytes: Uint8Array<ArrayBuffer>;
  readonly triangles: number;
  readonly deviation: number;
}

/** The request of an evaluation of kind `K`. */
export type EvaluationQuery<K extends EvaluationKind> = Extract<Revived<RequestBody>, { readonly type: K }>;

/** The reply to an evaluation of kind `K`. */
export type EvaluationAnswer<K extends EvaluationKind> = Extract<Revived<ReplyBody>, { readonly type: K }>;

/**
 * An answer of the kernel about the meshes it held, with these meshes: the views are those of the replies before it, which
 * the kernel answers one after the other.
 */
export interface ShownAnswer<K extends EvaluationKind> {
  readonly value: EvaluationAnswer<K>;
  readonly views: ModelViews;
  /** See `AppState.viewsShape`. */
  readonly viewsShape: number;
}

/**
 * An evaluation: what was asked, and how it ended.
 *
 * Invariant: `value` and `error` are both none while `pending`, and not both set afterwards; both none after a
 * request that got no answer (cancelled, or no kernel).
 */
export interface Evaluation<K extends EvaluationKind> {
  readonly query: EvaluationQuery<K>;
  /** Whether the answer is still awaited. */
  readonly pending: boolean;
  /** What the kernel answered, of the part as it was when asked. */
  readonly value: EvaluationAnswer<K> | null;
  /**
   * What to show that must not go blank while an answer is awaited: the answer; while `pending`, and after a request that
   * got none, the one shown for the question before; none after a refusal.
   */
  readonly shown: ShownAnswer<K> | null;
  /** Why the kernel refused, e.g. a body whose integrals do not converge or an object without a direction. */
  readonly error: Revived<RequestError> | null;
}

/** The evaluations by kind; none where nothing is asked. */
export type Evaluations = { readonly [K in EvaluationKind]: Evaluation<K> | null };

/** No evaluation asked. */
export const NO_EVALUATIONS: Evaluations = {
  massProperties: null,
  measure: null,
  direction: null,
  continuity: null,
  comb: null,
  optimizationGuides: null,
  optimizationMap: null,
  curvatureMap: null,
  normalMap: null,
  curvatureAt: null,
  interference: null,
  interferenceRegion: null,
  xray: null,
};

/** An object of the main view and what the kernel knows about it. */
export interface Inspected {
  readonly object: NameId;
  readonly value: Revived<DebugInspection>;
}

/**
 * What came of a request on the open cage. `refused`: the kernel refused it (the cage is as it was), `superseded`: a
 * newer request of the same tag replaced it before it was sent, `failed`: no answer.
 */
export type SubdOpResult =
  | {
      readonly kind: 'ok';
      /** The elements the operations created. */
      readonly created: readonly Revived<SubdElement>[];
      /** The elements the last operation left selected. */
      readonly selection: readonly Revived<SubdElement>[];
      /** The largest distance the operations measured between the surface and the geometry they put it on, if any did. */
      readonly deviation: number | null;
    }
  | { readonly kind: 'refused'; readonly error: Revived<RequestError> }
  | { readonly kind: 'superseded' }
  | { readonly kind: 'failed' };

/** The flows of the application. Every action that talks to the kernel resolves when the kernel answered. */
/** The kernel's answer to an evaluation of a text as a number (see `AppActions.evaluateNumber`). */
export interface Evaluated {
  /** The value as the number stores it, or the error. */
  readonly result: Revived<EvaluationView>;
  /** Whether the text names a variable: a number entered with it follows the variable. */
  readonly namesVariable: boolean;
}

/** The kernel's answer to an evaluation of a table of variables (see `AppActions.evaluateVariables`). */
export interface EvaluatedVariables {
  /** Per row its value or its error. */
  readonly rows: readonly Revived<EvaluationView>[];
  /** Per row its expression with the renames applied. */
  readonly expressions: readonly string[];
}

/** How a change of the table of variables ended (see `AppActions.setVariables`). */
export type VariablesOutcome =
  /** The part has the new table. */
  | { readonly kind: 'applied' }
  /** The kernel refused the table; the part is as it was. */
  | { readonly kind: 'refused'; readonly error: Revived<RequestError> }
  /** No answer came: no kernel, a lost session, or the request was cancelled or replaced. */
  | { readonly kind: 'unavailable' };

export interface AppActions {
  /**
   * Connects to the kernel and opens the autosaved part, or a new one if nothing was saved or the autosaved part does
   * not open (then the user is told, and `unopened` holds it). Calling it again while it runs or after it succeeded
   * returns the same promise; after the kernel was unreachable it tries again, and opens the part again that was open.
   */
  start(): Promise<void>;
  /** Cancels the running request, if the transport can, and the locating of a file of the earlier application. */
  cancel(): void;
  /**
   * The content of a file the user chose as the kernel takes it: a file of the earlier application that is not
   * located is located by the earlier kernel first, which regenerates its part once. None if that kernel did not
   * locate it (the user is told) or the user cancelled. Every other content is returned as it is, also a file of the
   * earlier application where the page has no earlier kernel: this kernel then refuses it.
   */
  takeFile(content: string): Promise<string | null>;
  /** Replaces the document by an empty, unnamed part. */
  newPart(): Promise<void>;
  /** Replaces the document by an empty, unnamed assembly whose root definition the kernel labels `label`. */
  newAssembly(label: string): Promise<void>;
  /**
   * The document in the kernel's file format, the part or the assembly the session holds, or none if the kernel could
   * not write it.
   */
  saveDocument(): Promise<string | null>;
  /**
   * Sends a request of the assembly at the quality of the views, whatever quality it names, and applies its reply.
   * Resolves whether the kernel answered it; a refusal is told the user.
   */
  assemblyRequest(request: Revived<AssemblyRequest>): Promise<boolean>;
  /**
   * Sends a request that places the assembly without a step (a frame of a drag, the preview of a mate) and shows the
   * poses it answers until the next change of the assembly or until the open page closes. A request of the same
   * `purpose` still queued is dropped for it: only the latest pointer position or page matters. Resolves whether the
   * kernel answered it; a refusal is told the user.
   */
  placeRequest(request: Revived<AssemblyRequest>, purpose: 'drag' | 'previewMate'): Promise<boolean>;
  /**
   * The kinds a mate of the root between the references `a` and `b` can have, by the kernel's case tables, and the kind
   * a new mate between them takes first; none if the kernel refused the pair or a later question replaced this one
   * before it was sent. A refusal is not told the user: the caller decides what it means. Changes nothing.
   */
  mateKinds(
    a: Revived<MateReferenceView>,
    b: Revived<MateReferenceView>,
  ): Promise<{ readonly kinds: readonly MateKindCode[]; readonly first: MateKindCode } | null>;
  /**
   * The bill of materials of the assembly in the structure `structure`: its rows, or none if the kernel refused (the
   * user is told why). Changes nothing.
   */
  bom(structure: BomStructureView): Promise<readonly Revived<BomRowView>[] | null>;
  /**
   * Which solids of the occurrences of the assembly at or under the paths of `scope` share volume and, as `options`
   * asks, which touch, at their poses in the root; none in `scope` for every occurrence. The answer, or none if the
   * kernel refused (the user is told why). Changes nothing.
   */
  assemblyInterference(
    scope: readonly (readonly NameId[])[],
    options: InterferenceOptionsView,
  ): Promise<Revived<AssemblyInterferenceView> | null>;
  /**
   * The region two solids of occurrences of the assembly share and where they touch, for the view of their pair: its
   * meshes and polylines in the root's coordinates, or none if the kernel refused (the user is told why). A later call
   * replaces an answer still awaited. Changes nothing.
   */
  assemblyInterferenceRegion(
    a: Revived<OccurrenceSolidView>,
    b: Revived<OccurrenceSolidView>,
  ): Promise<Revived<InterferenceRegionView> | null>;
  /**
   * The definition `definition` of the assembly in the kernel's file format: a part file, or an assembly file with it
   * as the root; none if the kernel refused (e.g. for a mirror image). Changes nothing.
   */
  exportDefinition(definition: number): Promise<string | null>;
  /**
   * Solids of the applied part as a STEP file for other systems, as `request` names them and the file: its text, or
   * none if the kernel refused (the user is told why, e.g. a surface it could not approximate). Changes nothing.
   */
  exportStep(request: StepExport): Promise<string | null>;
  /**
   * Solids of the applied part as an STL file, as `request` names them and asks the accuracy and the form: its bytes,
   * triangles and deviation, or none if the kernel refused (the user is told why, e.g. a deviation finer than the
   * tolerances of the part). Changes nothing.
   */
  exportStl(request: StlExport): Promise<StlWritten | null>;
  /**
   * The part for a bug report: the applied part and the part with what the user tries now (the open sketch as it is,
   * or the draft of the open page applied), both in the kernel's file format, and what the kernel knows about the
   * `objects` the user marked; none if the kernel could not write them. Changes nothing.
   */
  captureBug(objects: readonly NameId[]): Promise<BugCapture | null>;
  /**
   * Replaces the part by the content of a file, which takes `name` (e.g. that of the file), or none; the library does
   * not hold it. A file of the earlier application is located first ([`takeFile`]); if it is not, nothing is opened.
   *
   * # Preconditions
   * `name` is a part name (see `partName`) or none.
   */
  openPart(content: string, name: string | null): Promise<void>;
  /**
   * Replaces the part by the one the library holds under `name`; tells the user if the library could not give it.
   *
   * # Preconditions
   * `name` is a part name.
   */
  openStored(name: string): Promise<void>;
  /**
   * Stores the part in the library under `name`, which becomes the part's name. An entry of that name is replaced if
   * it is the part's own (the part is stored under that name) or if `replace`; any other resolves `taken` and changes
   * nothing. A part stored under another name before keeps that entry as it was. Tells the user that the part was
   * stored, or why not.
   *
   * # Preconditions
   * `name` is a part name.
   *
   * # Errors
   * `failed` if the kernel could not write the part or the library could not store it.
   */
  storePart(name: string, replace: boolean): Promise<StoreResult>;
  /**
   * Renames the part. A part the library holds is renamed there as well, in one step with its entry: an entry of the
   * new name is replaced if `replace`, else the rename resolves `taken` and changes nothing.
   *
   * # Preconditions
   * `name` is a part name.
   *
   * # Errors
   * `failed` if the library could not be written; the user is told.
   */
  rename(name: string, replace: boolean): Promise<'renamed' | 'taken' | 'failed'>;
  /**
   * The entries of the library, the most recently stored first.
   *
   * # Errors
   * None if the library cannot be read; the user is told.
   */
  listStored(): Promise<readonly StoredPart[] | null>;
  /**
   * The content the library holds under `name`, changing nothing: e.g. to insert it into an assembly, or to compare it
   * with what a definition of the assembly was inserted from.
   *
   * # Preconditions
   * `name` is a part name.
   *
   * # Errors
   * None if no part has the name or the library cannot be read; the user is told.
   */
  loadStored(name: string): Promise<string | null>;
  /**
   * Removes the entry `name` from the library; the part, if it was stored under that name, is no longer stored.
   *
   * # Errors
   * False if the library could not be written; the user is told.
   */
  removeStored(name: string): Promise<boolean>;
  /** Applies a change of the feature list. Resolves whether the kernel applied it. */
  edit(edit: Revived<FeatureEdit>): Promise<boolean>;
  /**
   * Applies changes of the feature list in order as one step of the history. Resolves whether the kernel applied them:
   * all or none. Sends nothing and resolves false for no change.
   */
  editAll(edits: readonly Revived<FeatureEdit>[]): Promise<boolean>;
  undo(): Promise<void>;
  redo(): Promise<void>;
  /**
   * Asks the kernel what it knows about a face, an edge or a vertex of the main view, for the inspector of the debug
   * tools, and keeps the answer in `inspection`. Anything else, or none, ends the inspection without a
   * request. A later call replaces an answer still awaited.
   */
  inspect(object: NameId | null): Promise<void>;
  /**
   * Asks the kernel an evaluation of kind `kind` and keeps it in `evaluations`: pending at once, with its answer or
   * the kernel's refusal when it is there. None ends the evaluation of that kind without a request. A later call of the
   * same kind replaces an answer still awaited; kinds do not affect each other. A refusal is kept for whoever shows the
   * evaluation and not reported as a notice.
   *
   * # Preconditions
   * `query.type` is `kind`.
   */
  evaluate<K extends EvaluationKind>(kind: K, query: EvaluationQuery<K> | null): Promise<void>;
  /** Replaces the selection. */
  select(names: readonly NameId[]): void;
  /** Adds an object to the selection, or removes it if it is selected. */
  toggleSelected(name: NameId): void;
  /** Hide or show the given Bodies in the viewport until shown again or another document is opened. */
  setBodiesHidden(bodies: readonly NameId[], hidden: boolean): void;
  /** Sets hover without a kernel request; reference fields request visible source geometry even behind the model. */
  setHover(name: NameId | null, reference?: boolean): void;
  /**
   * Tells that the user did something, whatever it is (a click, a key, a turn of the wheel): what is sent from then on
   * may be a request the kernel ended on before (see `KernelClient.acted`).
   *
   * # Preconditions
   * Called for every action of the user, before what the action does, and for nothing else.
   */
  userActed(): void;
  /**
   * What the application holds by name now, with the nodes of the names (see `held`), or what it is about to bring back
   * while a session opens the part again.
   */
  held(): Held;
  /**
   * Brings back what the application held in a session that ended (after a reload of the page): the kernel gives the
   * numbers of its names in this session, then the sketch or the page of the draft opens again and the selection is
   * set. Resolves when it is back, or when the kernel refused the names.
   *
   * # Preconditions
   * The application has started and is in the model.
   */
  restore(held: Held): Promise<void>;
  /**
   * Opens the page of a feature with a draft that awaits the fields `awaiting` (none if not given); previews it if
   * `preview` is set and it awaits no field. The draft holds `expressions` for numbers of `spec`; without them the
   * drivers of the feature `target` (none for a new feature). With `picks` the kernel makes its parameters of these
   * objects (see `FeatureDraft.picks`); `spec` stands until it did.
   */
  beginFeature(
    spec: Spec,
    target: NameId | null,
    preview: boolean,
    awaiting?: readonly string[],
    previewMode?: PreviewMode,
    expressions?: readonly Revived<DriverView>[],
    picks?: readonly DraftPick[],
  ): void;
  /** Runs the open study to its final preview. A changed input cancels the loop. */
  runOptimization(): Promise<void>;
  /** Stops the active step and drops its intermediate results, leaving the page open. */
  stopOptimization(): void;
  /** Where the next steps of an optimization cut its elements for display; none shows their number alone. */
  setElementSection(section: ElementSection | null): void;
  /**
   * Sets the expression of the number `number` of the draft to `text`, or removes it with none, and previews the
   * draft as it is previewable. The kernel evaluates it with the preview and the edit.
   */
  setExpression(number: Revived<FeatureParameter>, text: string | null): void;
  /**
   * Removes the expressions of the numbers of the set, the control or the entry at `index` of the draft (addressed by
   * `field`, within `scope`, e.g. the set of a control) and moves those of the later ones down by one, as a removal of
   * that set, control or entry renumbers their numbers; previews nothing. The page changes the parameters right after,
   * which previews the draft.
   */
  removeNumbers(field: IndexField, index: number, scope?: IndexScope): void;
  /**
   * The value of `text` as a number of the kind `kind` under the variables of the part, as the number stores it, or
   * the error at its place, and whether the text names a variable. None if the kernel did not answer.
   */
  evaluateNumber(text: string, kind: NumberKindView): Promise<Evaluated | null>;
  /**
   * The values or errors of the rows of a table of variables being edited, with the renames `renames` (old name, new
   * name) applied to its expressions, and the expressions so renamed. Only the newest waiting table is sent; none if
   * the kernel did not answer or a newer table replaced it.
   */
  evaluateVariables(
    variables: readonly Revived<VariableView>[],
    renames: readonly (readonly [string, string])[],
  ): Promise<EvaluatedVariables | null>;
  /**
   * Replaces the table of variables of the part, with the renames `renames` (the name in the table of the part, the
   * name in `variables`), as one step of the history; the part regenerates from the first feature that changed.
   * Resolves `applied`, or the refusal of the kernel (which the caller shows), or `unavailable`.
   */
  setVariables(
    variables: readonly Revived<VariableView>[],
    renames: readonly (readonly [string, string])[],
  ): Promise<VariablesOutcome>;
  /** Shows the input of the open page in place of its preview while `compared`, and the preview again after. */
  setCompared(compared: boolean): void;
  /**
   * The net with the fewest control points that stays within `tolerance` mm of the face at the index `face` of the
   * Freeform of the open page, with its direction, corners and conditions; none if none of those the kernel tries does,
   * without the page of a Freeform, and where the kernel refuses to build one, which it reports. Changes nothing.
   *
   * # Preconditions
   * `tolerance` is above 0.
   */
  lightestFreeform(face: number, tolerance: number): Promise<Revived<LightestNetView> | null>;
  /** Changes the display mode of the current edit. None drops queued previews locally and sends no request. */
  setPreviewMode(mode: PreviewMode): void;
  /**
   * Changes the draft of the open page, the fields it awaits if `awaiting` is given and the picked objects if `picks` is
   * given (none for a page whose fields the user fills one by one); previews it if `preview` is set and it is decided
   * (see `isDecided`), else ends the preview. While the kernel has not answered what it makes of the picks, the preview
   * shown stays.
   */
  updateDraft(spec: Spec, preview: boolean, awaiting?: readonly string[], picks?: DraftPicks | null): void;
  /**
   * Changes the draft as `updateDraft` does, but the change stands only if the kernel previews it: if the kernel refuses
   * the preview, the draft returns to the parameters of the last preview it showed (if there was one), and the refusal
   * stays as the error of the page. For parameters the UI cannot check, e.g. Faces of a Surface Sketch that must lie
   * flat together: the page keeps those it had.
   */
  tryDraft(spec: Spec, preview: boolean, awaiting?: readonly string[]): void;
  /**
   * Puts `spec` in the place of the parameters of the open page where both give the same result, e.g. the sum the kernel
   * reported in the place of its summands: the preview shown stays, and it is no step of the page.
   *
   * # Preconditions
   * The kernel reported with the preview shown that `spec` gives the same result as the parameters of the draft.
   */
  settleDraft(spec: Spec): void;
  /** Takes the last change of the open page back and previews it; nothing without one. */
  undoDraft(): void;
  /** Makes the change of the open page taken back last again and previews it; nothing without one. */
  redoDraft(): void;
  /**
   * Applies the draft and closes the page; a new sketch, planar or 3D, opens for editing. Resolves whether it was
   * applied. A call for the same page before the kernel has answered the one before applies nothing more and resolves
   * as that one, so that the two clicks of a double click make one feature.
   * Passing `setup` explicitly saves only the current optimization inputs, even after a failed solve.
   *
   * # Errors
   * Resolves false without a request while the draft awaits a field, and when the kernel refused the draft.
   */
  commitFeature(save?: 'setup'): Promise<boolean>;
  /** Closes the page without applying the draft. */
  cancelFeature(): Promise<void>;
  /**
   * Opens a page of the assembly. `steps` counts the steps of the history made for the page before it opens (e.g. the
   * exploded view whose steps it adds), by default none; every change made while it is open adds one.
   *
   * # Preconditions
   * The session holds an assembly that is not edited in context, and the mode is the model or a page of the assembly.
   */
  openAssemblyPage(page: AssemblyPage, steps?: number): void;
  /**
   * Puts another state of the open page of the assembly in its place.
   *
   * # Preconditions
   * A page of the assembly is open.
   */
  setAssemblyPage(page: AssemblyPage): void;
  /**
   * Closes the open page of the assembly, if one is open: the mode returns to the model, and the assembly shows its own
   * poses again in place of a preview's. What was changed on it stays.
   */
  closeAssemblyPage(): void;
  /** Closes the open page of the assembly, if one is open, and takes the steps back that were made for it and on it. */
  cancelAssemblyPage(): Promise<void>;
  /** Opens the sketch of a sketch feature for editing. */
  openSketch(feature: NameId): Promise<boolean>;
  /** Applies a batch of operations to the open sketch, as one step of its history. */
  editSketch(ops: readonly Op[]): Promise<SketchOpResult>;
  /**
   * Shows the open sketch with a batch of operations applied, without a step in its history, until `endSketchPreview`,
   * another preview, an edit, a drag, an undo or a redo; only the newest waiting preview is sent. A refusal is not
   * told to the user: it is the answer to show where the batch is chosen.
   */
  previewSketch(ops: readonly Op[]): Promise<SketchOpResult>;
  /** Shows the open sketch as its history has it again, after a preview. */
  endSketchPreview(): Promise<SketchOpResult>;
  /**
   * The dimensions one or two objects of the open sketch allow, each picked on its turn of the flat of a Surface
   * Sketch, measured by the kernel, in the order it offers them; none if the kernel refused or did not answer.
   */
  dimensionCandidates(picks: readonly Revived<DimensionPick>[]): Promise<readonly Revived<DimensionCandidate>[] | null>;
  /**
   * The tangent chain of an edge or a curve of a sketch, as the kernel finds it: the object and the edges (curves) that
   * continue it tangentially, in the order of the chain; while a sketch is open among its curves, otherwise in the
   * state the main view shows. None if the kernel refused or did not answer.
   */
  tangentChain(object: NameId): Promise<readonly NameId[] | null>;
  /**
   * The Faces a Surface Sketch on the Faces `faces` can take next, as the kernel finds them in the input of the sketch
   * `feature` (none for a new one, whose Faces lie in the applied part): those joined to them along a smooth Edge, and
   * every Face joined to them through smooth Edges, nearest first. None if the kernel refused or did not answer.
   */
  smoothNeighbours(feature: NameId | null, faces: readonly NameId[]): Promise<SmoothNeighbours | null>;
  /**
   * What a copy of the sketch `source` would not keep of it as it is, linked (`link`) or not, as the kernel finds it
   * where a new feature goes (at the rollback marker): the list the user confirms before the copy is made, empty if a
   * copy keeps everything. None if the kernel refused (e.g. the source is not there) or did not answer.
   */
  copyLosses(source: NameId, link: boolean): Promise<readonly Revived<CopyLossView>[] | null>;
  /**
   * The ways to make a construction plane of the objects `picks`, the one meant first in front, in the input of the
   * plane `feature` (none for a new one), at `distance` in millimetres or `angle` in radians where a way leaves it free;
   * empty if they make no plane together or the kernel refused them. None if it did not answer: a later question
   * replaced this one, or the session ended. Changes nothing.
   */
  planeWays(
    feature: NameId | null,
    picks: readonly DraftPick[],
    distance: number,
    angle: number,
  ): Promise<readonly Revived<PlaneDefinition>[] | null>;
  /**
   * The Faces of the open Surface Sketch at the stage `stage` (from 0 on the Faces to 1 in the flat) of the movement
   * Unwrap and Wrap show, as the kernel bends them. None if the kernel refused, did not answer, or a later stage asked
   * replaced the question before it was sent.
   */
  unwrapStage(stage: number): Promise<Revived<UnwrapStageView> | null>;
  /**
   * Has the open sketch know the objects of the component at `path` around the part edited in context (see
   * `AppState.neighbours`), so that it can take them. Asks the kernel once per component while the sketch is open.
   * Resolves whether the sketch knows them; a refusal is not reported, as the component then only offers nothing.
   */
  meetNeighbour(path: readonly NameId[]): Promise<boolean>;
  /**
   * The points of the open sketch, of the model before it and of the edges of the components around it knows (see
   * `AppState.neighbours`) that the pointer snaps to, as the sketch's history has them now, with the tangent points and
   * feet from where a line starts. The answer also says what the curves outside the sketch become in it, which
   * `AppState.curveImages` keeps. None if the kernel did not answer; a refusal is not reported, as the pointer then only
   * snaps to less.
   */
  snapPoints(anchor: SketchPosition | null): Promise<readonly Revived<SnapPointView>[] | null>;
  /**
   * Pulls a point of the open sketch towards a position, without a step in the history; only the newest waiting
   * position is sent. In a 3D sketch `sight` is the direction in which the position is seen: where the constraints keep
   * the point off the position, it goes to that line of sight. None in every other sketch.
   */
  dragPoint(point: NameId, target: SketchPosition, sight: SketchPosition | null): Promise<SketchOpResult>;
  /**
   * Drags an entity of the open sketch from where it was grabbed towards a position, as `dragPoint` does for a point:
   * a line moves with the pointer, a circle or an arc takes the radius out to it, or moves with it where its radius is
   * held.
   */
  dragEntity(
    entity: NameId,
    grab: SketchPosition,
    target: SketchPosition,
    sight: SketchPosition | null,
  ): Promise<SketchOpResult>;
  /**
   * Ends a drag: the sketch as dragged, with a batch of operations applied to it, becomes one step of the history. The
   * operations are what letting go means, e.g. the relation with what a point was dropped on. If the kernel refuses them,
   * the user is told why and the drag alone becomes the step.
   */
  endDrag(ops: readonly Op[]): Promise<SketchOpResult>;
  undoSketch(): Promise<void>;
  redoSketch(): Promise<void>;
  /** Closes the open sketch; its feature takes the edited sketch, and the sketch's profile as a whole is selected. */
  finishSketch(): Promise<void>;
  /** Closes the open sketch and drops its changes. */
  cancelSketch(): Promise<void>;
  /**
   * Inserts a `Subd` feature with an empty cage and opens its cage. The cage is a draft: cancelling it removes the
   * feature again. Resolves whether the cage opened.
   */
  createSubd(): Promise<boolean>;
  /** Opens a native cage for editing. Set `thickness` for the thickness cage of an optimization. */
  openSubd(feature: NameId, thickness?: boolean): Promise<boolean>;
  /**
   * Applies a batch of operations to the open cage, all or none, as one step of its history; the elements the batch
   * leaves selected become the selection.
   */
  editSubd(ops: readonly Revived<SubdOp>[]): Promise<SubdOpResult>;
  /**
   * Applies a batch of operations to the cage as it was before the last step of its history and puts the result in the
   * place of that step, e.g. the last drag with the length typed instead; the selection becomes what the last one leaves
   * selected. A refusal is kept as for `editSubd` and leaves the step as it is.
   */
  replaceSubdEdit(ops: readonly Revived<SubdOp>[]): Promise<SubdOpResult>;
  /**
   * Shows the open cage with a batch of operations applied, without a step in its history, until `endSubdPreview`,
   * another preview, an edit, an undo or a redo; only the newest waiting preview is sent. A refusal is kept as the
   * refusal of the cage (`SubdState.refusal`), not told as a notice.
   */
  previewSubd(ops: readonly Revived<SubdOp>[]): Promise<SubdOpResult>;
  /** Shows the open cage as its history has it again, after a preview. */
  endSubdPreview(): Promise<SubdOpResult>;
  /** The elements a selection query finds in the cage as shown; none if the kernel refused or did not answer. */
  selectSubd(query: Revived<SubdSelectQuery>): Promise<readonly Revived<SubdElement>[] | null>;
  /**
   * The frame of the surface at a selection of the open cage as shown: where the manipulator of the spaces Selection and
   * Normal stands and which way its axes point (see `RequestBody.subdFrame`); none if the kernel refused it.
   */
  subdFrame(elements: readonly Revived<SubdElement>[]): Promise<Revived<FrameView> | null>;
  /**
   * The share of its motion each vertex takes in a Transform of some elements with a soft selection, by the number of the
   * vertex; vertices that stay are not in it (see `RequestBody.subdInfluence`); none if the kernel refused it.
   */
  subdInfluence(
    elements: readonly Revived<SubdElement>[],
    soft: Revived<SubdSoftSelection>,
  ): Promise<ReadonlyMap<number, number> | null>;
  /** Removes the match at a position of `SubdState.matches` as one step of the history of the cage. */
  removeSubdMatch(index: number): Promise<SubdOpResult>;
  undoSubd(): Promise<void>;
  redoSubd(): Promise<void>;
  /**
   * What Check finds in the cage as shown, with the elements; none if the kernel refused or did not answer. The answer
   * is kept as `SubdState.checked` until the cage changes.
   */
  checkSubd(): Promise<Revived<SubdFindingsView> | null>;
  /** The cage or the mesh of its surface as the text of an OBJ file; none if the kernel refused. */
  exportSubdMesh(what: SubdExport): Promise<string | null>;
  /**
   * Closes the open cage; its feature takes the edited cage and the part regenerates. If the page changed the option of
   * the feature, the feature takes it in a step of its own after that.
   */
  finishSubd(): Promise<void>;
  /** Closes the open cage and drops its changes; a draft feature goes with it. */
  cancelSubd(): Promise<void>;
  /** Replaces the selection of the open cage. */
  setSubdSelection(elements: readonly Revived<SubdElement>[]): void;
  /** Adds the elements to the selection of the open cage. */
  addSubdSelection(elements: readonly Revived<SubdElement>[]): void;
  /** Adds an element to the selection of the open cage, or removes it if it is selected. */
  toggleSubdSelected(element: Revived<SubdElement>): void;
  /** Chooses the kinds of elements a click and a rectangle select. */
  setSubdKinds(kinds: SubdKinds): void;
  /** Chooses what of the cage and its surface is shown. */
  setSubdDisplay(display: SubdDisplay): void;
  /** Chooses the tool of the open cage with the values of its parameters, or none; a tool chosen is armed. */
  setSubdTool(tool: SubdToolChoice | null): void;
  /** Sets values of the parameters of the tool of the open cage; the others keep theirs. */
  setSubdValues(values: Readonly<Record<string, SubdValue>>): void;
  /** Sets the elements drawn as hovered, those of the cage the pointer is over or an error names. */
  setSubdHover(elements: readonly Revived<SubdElement>[]): void;
  /** Shows the shape of the open cage before its last change, or the cage as it is again (see `shownSubd`). */
  lookBackSubd(looking: boolean): void;
  /** Chooses the option of the feature that Finish gives it. */
  setSubdFaces(faces: SubdState['facesOption']): void;
  /**
   * Tells the size of one CSS pixel on the model in millimetres, from the camera of the viewer, whenever it changes.
   * The views are asked for at half a pixel, on a ladder of powers of two (see `fineQuality`). Once the size rested
   * for `REFRESH_DELAY_MS`, the views are asked for again if they need a finer quality than they were last asked at
   * (a zoom in), and a preview shown is asked for again with them; a coarser one (a zoom out) keeps the meshes shown,
   * which are fine enough, and the requests that follow keep asking for their quality, so that the kernel goes on
   * tessellating from them. A new or opened part takes the quality of the view.
   *
   * # Preconditions
   * `pixel` is positive and finite.
   */
  setPixelSize(pixel: number): void;
  /**
   * Tells whether the surfaces are judged by lines laid over them now (contour lines, zebra stripes), which show errors
   * of the meshes far below a pixel. While they are, the views and the previews are asked for finer (see
   * `JUDGED_REFINEMENT`), the views at once as after a zoom in; the finer meshes shown stay when it ends.
   */
  setJudging(judging: boolean): void;
  /**
   * Tells whether the user drags a value of the open page now, e.g. at the knob of a mark. While dragging, previews are
   * coarse (see `dragQuality`), so that they follow the pointer; when the drag ends, the draft is previewed once more
   * at the quality of the views, if it was previewed coarse.
   */
  setDragging(dragging: boolean): void;
  /**
   * Gives the kernel a font the user loaded, which texts can be set in from then on, and keeps it for the next sessions.
   * Resolves whether the kernel took it; the user was told why not.
   */
  addFont(font: Font): Promise<boolean>;
  /**
   * Tells the user something the UI found out itself, e.g. that a file could not be read; the same message is told
   * once while it is shown.
   */
  notify(level: Notice['level'], message: NoticeMessage): void;
  /** Removes a notice. */
  dismissNotice(id: number): void;
}

/** The store with its flows. */
export interface App {
  readonly store: StoreApi<AppState>;
  readonly actions: AppActions;
}

/** What the store needs from its environment. */
export interface AppDependencies {
  readonly transport: Transport;
  /** Tells the times of the exchanges of `transport` on the network, on the clock `now`; left out where it has none. */
  readonly observeExchanges?: (report: (times: ExchangeTimes) => void) => void;
  readonly storage: AutosaveStorage | null;
  /** Where the user's parts are stored by name. */
  readonly library: PartLibrary;
  /** The fonts of the texts of the parts. */
  readonly fonts: FontLibrary;
  /** A monotonic clock in milliseconds, e.g. `performance.now`. */
  readonly now: () => number;
  /** The names in the parameters of features, to keep and restore a draft across sessions. */
  readonly specNames: SpecNames;
  /** The numbers the parameters of features have, to keep the expressions of a draft to those. */
  readonly specNumbers: SpecNumbers;
  /** What locates the files of the earlier application; none where the page has no kernel of that application. */
  readonly earlier: EarlierFiles | null;
}

/** Nothing known about what the curves outside the open sketch become in it. */
export const NO_CURVE_IMAGES: AppState['curveImages'] = new Map();

const INITIAL_STATE: AppState = {
  connection: { status: 'connecting' },
  canCancel: false,
  busy: null,
  locating: null,
  part: null,
  views: EMPTY_VIEWS,
  viewsShape: 0,
  hiddenBodies: new Set(),
  elementSection: { side: 'shortest', position: 0.5 },
  names: EMPTY_NAMES,
  selection: [],
  hover: null,
  hoverReference: false,
  mode: MODEL_MODE,
  sketch: null,
  neighbours: [],
  draftHistory: EMPTY_DRAFT_HISTORY,
  curveImages: NO_CURVE_IMAGES,
  sketchChanges: 0,
  subd: null,
  flat: null,
  notices: [],
  requestLog: [],
  inspection: null,
  evaluations: NO_EVALUATIONS,
  unopened: null,
  document: UNNAMED,
  partNumber: 0,
  documentNumber: 0,
  assembly: null,
  fonts: [],
};

/** Whether a reply answers an evaluation of kind `kind`: replies of evaluations have the type of their request. */
function isAnswerOf<K extends EvaluationKind>(kind: K, body: Revived<ReplyBody>): body is EvaluationAnswer<K> {
  return body.type === kind;
}

/**
 * Checks that a name is a part name.
 *
 * # Preconditions
 * `name` is a part name, else this is a bug of the caller.
 */
function assertPartName(name: string): void {
  if (partName(name) !== name) {
    throw new Error(`"${name}" is no part name: it is empty or has white space around it`);
  }
}

/**
 * The mode as it is held by name: a draft by its parameters; a page of the assembly as the model, as the kernel holds
 * nothing of it.
 */
function heldMode(mode: Mode): HeldMode {
  switch (mode.kind) {
    case 'editFeature':
      return {
        kind: 'editFeature',
        spec: mode.draft.spec,
        target: mode.draft.target,
        awaiting: mode.draft.awaiting,
        preview: mode.draft.previewable,
        previewMode: mode.draft.previewMode,
        expressions: mode.draft.expressions,
        ...(mode.draft.preview.status === 'lost' && { previewLost: true }),
        ...(mode.draft.picks && { picks: mode.draft.picks.objects }),
      };
    case 'assembly':
      return { kind: 'model' };
    case 'model':
    case 'sketch':
    case 'subd':
      return mode;
  }
}

/** The requests a page makes of its draft: where a session ended on one, the preview of the draft would end the next. */
const DRAFT_REQUESTS: ReadonlySet<RequestBody['type']> = new Set(['preview', 'edit']);

/**
 * What was held, `held`, as it comes back after a session that ended for `cause` on a request of the kind `endedOn`:
 * the page of a feature without its preview where that is what ended the session, or what the user cancelled.
 */
function afterLoss(held: Held, cause: SessionLossCause, endedOn: RequestBody['type'] | null): Held {
  const onDraft = endedOn !== null && DRAFT_REQUESTS.has(endedOn);
  return held.mode.kind === 'editFeature' && (onDraft || cause === 'cancelled')
    ? { ...held, mode: { ...held.mode, previewLost: true } }
    : held;
}

/** Whether the kernel holds or computes the preview of a draft, which then is to be ended or asked for again. */
function isPreviewed(preview: PreviewState): boolean {
  return preview.status !== 'none' && preview.status !== 'lost';
}

/** `request` asking its meshes at `quality`, if it asks any; the kernel's default for none. */
function withQuality(
  request: Revived<AssemblyRequest>,
  quality: Revived<MeshQualityView> | null,
): Revived<AssemblyRequest> {
  return 'quality' in request ? { ...request, quality } : request;
}

/**
 * Whether the kernel refused `body` because the content to open is none it reads: what the application asks for with
 * a document is right by itself, so that only the content can be wrong.
 */
function isUnreadContent(body: Revived<RequestBody>, error: Revived<RequestError>): boolean {
  return (
    error.type === 'badRequest' &&
    (body.type === 'openPart' || (body.type === 'assembly' && body.request.type === 'openAssembly'))
  );
}

/**
 * Creates the store and its kernel client.
 *
 * # Preconditions
 * The transport is not used by anything else.
 */
export function createApp(dependencies: AppDependencies): App {
  const store = createStore<AppState>()(() => INITIAL_STATE);
  let nextNotice = 1;
  /** How many files the earlier kernel locates now: the state says since when while it locates any. */
  let located = 0;
  /** Counts the drafts, so that the answer to the preview of an older draft is not shown on a newer page. */
  let draftNumber = 0;
  /**
   * What the page of the number `page` (see `featurePageNumber`) sends to the kernel now, or none (see
   * `commitFeature`).
   */
  let committing: { readonly page: number; readonly applied: Promise<boolean> } | null = null;
  let featurePageNumber = 0;
  /** The size of a CSS pixel on the model in mm, as the UI last told it; none before the viewer measured one. */
  let pixel: number | null = null;
  /**
   * The quality the views were last asked at, at rest; none for the kernel's default, which the views have until the
   * size of a pixel is known.
   */
  let shown: MeshQualityView | null = null;
  /** Whether the surfaces are judged by lines over them (see `AppActions.setJudging`). */
  let judging = false;
  /** Whether the user drags a value of the open page (see `AppActions.setDragging`). */
  let dragging = false;
  /** Which changes of the open page begin a step of its history. */
  const recorder = stepRecorder();
  /** Whether the preview asked for last was coarse, so that the end of the drag asks for it at rest. */
  let previewedCoarse = false;
  /** The pending refresh of the views once the size of a pixel rested, if one is pending. */
  let refreshTimer: ReturnType<typeof setTimeout> | null = null;
  /** The last start, so that starting twice (e.g. by a component mounted twice) connects once. */
  let lastStart: Promise<void> | null = null;
  /** Whether the last start still runs. */
  let starts = false;
  /** Counts the part as another one in `AppState.partNumber`. */
  const nextPart = () => store.setState({ partNumber: store.getState().partNumber + 1 });
  const studyVisibility = new StudyVisibility();
  /** Replaces the document and shows its Bodies with optimized results in front of their inputs. */
  const takeDocument = (document: PartDocument) => {
    nextPart();
    store.setState(({ documentNumber, part }) => ({
      document,
      documentNumber: documentNumber + 1,
      hiddenBodies: studyVisibility.reset(part),
    }));
  };
  /** The flows of the library that change the document, one after the other, each on the document the last left. */
  let libraryTurn: Promise<unknown> = Promise.resolve();

  /**
   * Tells the user something, unless the same is told already: a burst of the same failure (e.g. requests in quick
   * succession that the kernel refuses alike) shows once while it is shown.
   */
  const notify = (level: Notice['level'], message: NoticeMessage) => {
    const told = JSON.stringify(message);
    if (store.getState().notices.some((n) => n.level === level && JSON.stringify(n.message) === told)) {
      return;
    }
    const notice: Notice = { id: nextNotice++, level, message };
    store.setState((state) => ({ notices: [...state.notices, notice] }));
  };

  /** Applies the changes of the views; with `finer` they are the same objects in other meshes. */
  const applyViews = (views: readonly Revived<ModelView>[], finer: boolean) => {
    if (views.length === 0) {
      return;
    }
    const { views: before, viewsShape } = store.getState();
    const next = { ...before };
    for (const view of views) {
      next[view.kind] = composeView(next[view.kind], view);
    }
    store.setState({ views: next, viewsShape: finer ? viewsShape : viewsShape + 1 });
  };

  /** Counts the evaluations by kind, so that the answer to an earlier one does not replace a later one. */
  const evaluationCounts = new Map<EvaluationKind, number>();

  /** Drops everything of the dead session: names and views are invalid in the new one. */
  const resetSession = () => {
    // Answers still running belong to the dead session.
    for (const kind of EVALUATION_KINDS) {
      evaluationCounts.set(kind, (evaluationCounts.get(kind) ?? 0) + 1);
    }
    store.setState({
      names: EMPTY_NAMES,
      views: EMPTY_VIEWS,
      viewsShape: store.getState().viewsShape + 1,
      hiddenBodies: studyVisibility.reset(null),
      selection: [],
      hover: null,
      hoverReference: false,
      mode: MODEL_MODE,
      sketch: null,
      neighbours: [],
      curveImages: NO_CURVE_IMAGES,
      subd: null,
      flat: null,
      part: null,
      assembly: null,
      inspection: null,
      evaluations: NO_EVALUATIONS,
    });
  };

  /**
   * Takes the assembly a reply carries, if any (see `assemblyChange`), onto the one held, or onto none where the
   * request replaced the document; the poses of a drag or a preview (see `placedOf`) onto the one held, those of a
   * preview only while the page of a mate is still open. A part that replaces the document drops the assembly.
   * Outside an edit in context no part is open: an assembly reply drops the part and its views. The mode returns to the
   * model when an edit in context begins or ends, since the selection and the pages belong to what was shown.
   */
  const applyAssembly = (request: Revived<RequestBody> | null, body: Revived<ReplyBody>) => {
    const replaced = request === null ? 'assembly' : replacedDocument(request);
    const change = assemblyChange(body);
    const placed = placedOf(body);
    if (placed !== null) {
      const { assembly: current, mode } = store.getState();
      const preview = request?.type === 'assembly' && request.request.type === 'previewMate';
      const onMatePage = mode.kind === 'assembly' && mode.page.kind === 'mate';
      if (current !== null && (!preview || onMatePage)) {
        store.setState({ assembly: withPlaced(current, placed) });
      }
      return;
    }
    if (change === null) {
      if (replaced === 'part') {
        store.setState({ assembly: null });
      }
      return;
    }
    const held = replaced === null ? store.getState().assembly : null;
    const assembly = composeAssembly(held, change);
    const edited = (held?.view.editing ?? null) !== null;
    store.setState({ assembly });
    if (body.type === 'assembly' && store.getState().part !== null) {
      store.setState((state) => ({
        part: null,
        views: EMPTY_VIEWS,
        viewsShape: state.viewsShape + 1,
        hiddenBodies: studyVisibility.reset(null),
      }));
    } else if (body.type === 'part') {
      store.setState({ part: body.part });
    }
    if (edited !== (change.view.editing !== null)) {
      nextPart();
      toModel();
    }
  };

  /** Takes the applied part of a reply to a request of the type `request`, if the request changed it. */
  const applyPartBody = (request: RequestBody['type'], body: Revived<ReplyBody>) => {
    const part = changedPart(request, body);
    if (part !== null) {
      store.setState((state) => ({ part, hiddenBodies: studyVisibility.changed(part, state.hiddenBodies) }));
    }
  };

  /** What the application holds by name now. */
  const heldNow = (): Held => {
    const { mode, selection, names } = store.getState();
    const held: HeldMode = heldMode(mode);
    return heldNames(held, selection, names, dependencies.specNames);
  };

  /**
   * What is to be brought back once a session holds the part, none while the store holds what is open: what was held
   * when a session was lost, or in an earlier page (see `AppActions.restore`), until this session numbered its names.
   */
  let returning: Held | null = null;

  /** Counts the sessions that were lost, so that a flow notices that the names it holds are of one that is gone. */
  let losses = 0;

  /** The connection to a new session that does not hold the part yet, none outside a restart. */
  let restarted: Connection | null = null;

  const onClientEvent = (event: ClientEvent) => {
    switch (event.type) {
      case 'names':
        store.setState((state) => ({ names: addNames(state.names, event.nodes) }));
        break;
      case 'busy':
        store.setState({ busy: event.busy });
        break;
      case 'connected': {
        const ready: Connection = { status: 'ready', build: event.build, basePlanes: event.basePlanes };
        if (returning !== null && store.getState().part === null && store.getState().assembly === null) {
          // Ready once the part is back: until then the application would look as if it held none.
          restarted = ready;
        } else {
          store.setState({ connection: ready });
        }
        break;
      }
      case 'incompatible':
        store.setState({ connection: { status: 'incompatible', kernelVersion: event.kernelVersion } });
        break;
      case 'unreachable':
        store.setState({ connection: { status: 'unreachable' } });
        notify('error', { kind: 'unreachable' });
        break;
      case 'sessionLost':
        // What was held when the part was last open, where the session that restores it is lost as well.
        losses += 1;
        returning = afterLoss(returning ?? heldNow(), event.cause, event.endedOn);
        store.setState({ connection: { status: 'connecting' } });
        resetSession();
        notify('error', { kind: 'sessionLost', cause: event.cause });
        break;
      case 'stopped':
        notify('info', { kind: 'stopped' });
        break;
      case 'restored': {
        shown = event.quality;
        applyViewsOf(event.body);
        applyPartBody(event.request, event.body);
        if (event.request === 'assembly') {
          applyAssembly(null, event.body);
        } else {
          store.setState({ assembly: null });
        }
        if (restarted !== null) {
          store.setState({ connection: restarted });
          restarted = null;
        }
        const held = returning;
        // The kept part opened again after a loss is the part it was; an empty part instead of one that did not open is
        // not, nor is the first one of the application.
        const document = labelledDocument(event.label);
        if (event.unopened !== null || held === null) {
          takeDocument(document);
        }
        store.setState({ unopened: event.unopened, document });
        if (event.unopened !== null) {
          notify('error', { kind: 'autosaveUnopened' });
          // What was held is of a part the session does not hold.
          returning = null;
        } else if (held !== null) {
          void actions.restore(held);
        }
        // Opened before the size of a pixel was known, the views are at the kernel's default, and are asked for again.
        // Where the client chose the default although it is known, the kernel died on finer meshes: then only the next
        // change of the view asks for them.
        if (event.quality !== null || viewQuality() === null) {
          scheduleRefresh();
        }
        break;
      }
      case 'log':
        store.setState({ requestLog: event.entries });
        break;
    }
  };

  const applyViewsOf = (body: Revived<ReplyBody>, finer = false) => {
    applyViews(viewChanges(body), finer);
  };

  /** The quality of the views of a new or opened part: that of the view, or the kernel's default without one. */
  const viewQuality = (): MeshQualityView | null => (pixel === null ? null : fineQuality(pixel, judging));

  const client = new KernelClient(
    dependencies.transport,
    dependencies.storage,
    onClientEvent,
    dependencies.now,
    viewQuality,
    () => store.getState().fonts,
  );
  dependencies.observeExchanges?.((times) => {
    client.timed(times);
  });
  store.setState({ canCancel: client.canCancel, document: labelledDocument(client.label) });

  /** Gives the part another document, kept with it in the autosave. */
  const setDocument = (document: PartDocument) => {
    store.setState({ document });
    client.relabel(documentLabel(document));
  };

  /** Runs a flow of the library once those before it ended. */
  const inTurn = <T>(flow: () => Promise<T>): Promise<T> => {
    const run = libraryTurn.then(flow);
    // A flow that throws is a bug that rejects its own caller; the flows after it still run.
    libraryTurn = run.catch(() => undefined);
    return run;
  };

  /**
   * Asks again about the inspected object after a reply that can change what the kernel tells about it, once per
   * reply: one whose request changed the part (its fields can have changed, or it is gone), or one whose main view
   * sends a mesh in which it occurs (`sendsMeshOf`), e.g. a refresh at a finer quality, since the inspection shows the
   * mesh the main view holds. Views of other kinds (preview, base) do not count: the inspection is of the main view.
   * A change of the main view that sends only other faces does not ask again.
   */
  const followInspection = (request: RequestBody['type'], body: Revived<ReplyBody>) => {
    const inspected = store.getState().inspection;
    if (inspected === null) {
      return;
    }
    if (
      changedPart(request, body) !== null ||
      viewChanges(body).some((view) => view.kind === 'Main' && sendsMeshOf(view, inspected.object))
    ) {
      void inspect(inspected.object);
    }
  };

  /** Counts the inspections, so that the answer to an earlier one does not replace a later one. */
  let inspections = 0;

  /** See `AppActions.inspect`. */
  const inspect = async (object: NameId | null): Promise<void> => {
    inspections += 1;
    const asked = inspections;
    if (object === null || !isTopologyOf(store.getState().views.Main, object)) {
      store.setState({ inspection: null });
      return;
    }
    const outcome = await send({ type: 'inspect', object });
    if (asked === inspections) {
      const value = outcome.kind === 'ok' && outcome.body.type === 'inspection' ? outcome.body.inspection : null;
      store.setState({ inspection: value === null ? null : { object, value } });
    }
  };

  /** Keeps an evaluation of kind `kind`; the generic setter keeps `Evaluations` sound for every kind. */
  const keepEvaluation = <K extends EvaluationKind>(kind: K, evaluation: Evaluation<K> | null): void => {
    store.setState((state) => ({ evaluations: { ...state.evaluations, [kind]: evaluation } }));
  };

  /** See `AppActions.evaluate`. */
  const evaluate = async <K extends EvaluationKind>(kind: K, query: EvaluationQuery<K> | null): Promise<void> => {
    const asked = (evaluationCounts.get(kind) ?? 0) + 1;
    evaluationCounts.set(kind, asked);
    const tag = `${EVALUATION_TAG}${kind}`;
    if (query === null) {
      client.discardPending(tag);
      keepEvaluation(kind, null);
      return;
    }
    const before = store.getState().evaluations[kind]?.shown ?? null;
    keepEvaluation(kind, { query, pending: true, value: null, shown: before, error: null });
    const outcome = await send(query, { replace: tag }, false);
    if (asked === evaluationCounts.get(kind)) {
      const value = outcome.kind === 'ok' && isAnswerOf(kind, outcome.body) ? outcome.body : null;
      const error = outcome.kind === 'failed' ? outcome.error : null;
      const { views, viewsShape } = store.getState();
      const answered = value === null ? null : { value, views, viewsShape };
      keepEvaluation(kind, {
        query,
        pending: false,
        value,
        shown: error === null ? (answered ?? before) : null,
        error,
      });
    }
  };

  /**
   * Tells the user where the translation of a file of the earlier application ended, of a reply that opened or
   * inserted such a file: one notice per part whose translation stopped. A translation that took every feature is
   * told by nothing.
   */
  const reportTranslation = (reply: Revived<ReplyBody>) => {
    if (reply.type !== 'part' && reply.type !== 'assembly') {
      return;
    }
    for (const stop of reply.translated?.stops ?? []) {
      notify('error', { kind: 'translationStopped', stop });
    }
  };

  /**
   * The notice of a request the kernel refused. The image of an object of the model that only the refused batch took
   * into the open sketch is named by that object: it is what the user chose, and the image is nowhere.
   */
  const refusalNotice = (error: Revived<RequestError>): NoticeMessage => {
    const { sketch, names } = store.getState();
    const chosen = (name: NameId): NameId => {
      const node = names.get(name);
      const [source, further] = node?.type === 'created' && node.role === IMAGE_ROLE ? node.sources : [];
      const isImageAlone = sketch !== null && !sketchHolds(sketch, name) && further === undefined;
      return isImageAlone && source !== undefined ? source : name;
    };
    const isUnmade = (name: NameId) => {
      const node = names.get(name);
      return (
        node?.type === 'numbered' &&
        node.kind === 'Constraint' &&
        sketch?.constraints.every((constraint) => constraint.name !== name) === true
      );
    };
    if (error.type !== 'sketch') {
      return { kind: 'requestFailed', error, unmade: [] };
    }
    const objects = error.error.objects.map(chosen);
    return {
      kind: 'requestFailed',
      error: { ...error, error: { ...error.error, objects } },
      unmade: objects.filter(isUnmade),
    };
  };

  /** The answer to the last change of the assembly, which a Cancel waits for so that it counts it. */
  let lastAssemblyChange: Promise<boolean> = Promise.resolve(true);

  /**
   * Sends a request and applies the views of its reply, whatever the caller does with it: the kernel's next view is
   * a change against this one. Reports an unanswered request to the user, a refused one unless `reportRefusal` is
   * false, and where the translation of a file of the earlier application ended. With `finer` the request asks for what
   * is shown in other meshes.
   */
  const send = async (
    body: Revived<RequestBody>,
    options: RequestOptions = {},
    reportRefusal = true,
    finer = false,
  ): Promise<RequestOutcome> => {
    const outcome = await client.request(body, options);
    if (outcome.kind === 'ok') {
      applyViewsOf(outcome.body, finer);
      applyAssembly(body, outcome.body);
      followInspection(body.type, outcome.body);
      reportTranslation(outcome.body);
    } else if (outcome.kind === 'failed' && reportRefusal) {
      notify('error', isUnreadContent(body, outcome.error) ? { kind: 'notOpened' } : refusalNotice(outcome.error));
    } else if (outcome.kind === 'unavailable') {
      notify('error', { kind: 'unavailable' });
    }
    return outcome;
  };

  /** Sends a request that changes the applied part and takes the part of its reply. */
  const sendPartChange = async (body: Revived<RequestBody>, options: RequestOptions = {}): Promise<boolean> => {
    const before = store.getState().part;
    const outcome = await send(body, options);
    if (outcome.kind !== 'ok') {
      return false;
    }
    applyPartBody(body.type, outcome.body);
    reportNewFailures(before, store.getState().part);
    return true;
  };

  /** Tells the user about features that failed in the regeneration and had not failed before. */
  const reportNewFailures = (before: Revived<PartView> | null, after: Revived<PartView> | null) => {
    const failedBefore = new Set(
      before?.features.filter((feature) => feature.status.type === 'failed').map((feature) => feature.name),
    );
    for (const feature of after?.features ?? []) {
      if (feature.status.type === 'failed' && !failedBefore.has(feature.name)) {
        notify('error', { kind: 'featureFailed', error: feature.status.error });
      }
    }
  };

  /**
   * Takes the open sketch as the kernel sent it. Where its history changed, what the sketch and the model before it no
   * longer hold, e.g. a deleted relation, is neither selected nor hovered any more.
   */
  const setSketch = (sketch: Revived<SketchView>) => {
    store.setState(({ sketch: before, selection, hover, views, assembly, neighbours }) => {
      if (before === null || before.revision === sketch.revision || (selection.length === 0 && hover === null)) {
        return { sketch };
      }
      const objects = [sketch.points, sketch.entities, sketch.constraints, sketch.derivations].flat();
      const names = new Set(objects.map(({ name }) => name));
      const outside = outsideObjects({ views, assembly, neighbours });
      const held = (name: NameId) => names.has(name) || outside.has(name);
      return {
        sketch,
        selection: selection.every(held) ? selection : selection.filter(held),
        hover: hover !== null && held(hover) ? hover : null,
      };
    });
  };

  /** Sends a request on the open sketch and takes the sketch of its reply. */
  const sketchRequest = async (
    body: Revived<RequestBody>,
    options: RequestOptions = {},
    reportRefusal = true,
  ): Promise<SketchOpResult> => {
    const outcome = await send(body, options, reportRefusal);
    if (outcome.kind === 'superseded') {
      return { kind: 'superseded' };
    }
    if (outcome.kind === 'failed') {
      return { kind: 'refused', error: outcome.error };
    }
    if (outcome.kind !== 'ok' || outcome.body.type !== 'sketch') {
      return { kind: 'failed' };
    }
    setSketch(outcome.body.sketch);
    return { kind: 'ok', sketch: outcome.body.sketch };
  };

  /** Counts `by` more changes of the open sketch that wait for their answer. */
  const countSketchChanges = (by: number) => {
    store.setState(({ sketchChanges }) => ({ sketchChanges: sketchChanges + by }));
  };

  /**
   * Does `change`, whose requests change the history of the open sketch or close it, counted as one change until it is
   * done.
   */
  const sketchChange = async <T>(change: () => Promise<T>): Promise<T> => {
    countSketchChanges(1);
    try {
      return await change();
    } finally {
      countSketchChanges(-1);
    }
  };

  /** Returns to the model: no sketch, no page, nothing selected or hovered. */
  const toModel = () => {
    store.setState({
      mode: MODEL_MODE,
      sketch: null,
      neighbours: [],
      draftHistory: EMPTY_DRAFT_HISTORY,
      curveImages: NO_CURVE_IMAGES,
      subd: null,
      flat: null,
      selection: [],
      hover: null,
      hoverReference: false,
    });
  };

  /**
   * Replaces the document by `content`, a part or an assembly by its format, which becomes `document`, and tells the
   * user it opened.
   */
  const openContent = async (content: string, document: PartDocument) => {
    const quality = viewQuality();
    const body: Revived<RequestBody> =
      documentKind(content) === 'assembly'
        ? { type: 'assembly', request: { type: 'openAssembly', content, quality } }
        : { type: 'openPart', content, quality };
    if (await sendPartChange(body, { label: documentLabel(document) })) {
      shown = quality;
      takeDocument(document);
      toModel();
      notify('info', { kind: 'opened' });
    }
  };

  /**
   * Closes the open sketch with `finishSketch` or `cancelSketch`. The kernel answers both with `sketchClosed` or
   * refuses them, so a reply that is not a failure closes the sketch.
   */
  const closeSketch = async (body: Revived<RequestBody>) => {
    if (await sendPartChange(body)) {
      toModel();
    }
  };

  /**
   * Closes the open sketch with `finishSketch` and selects the profile of the sketch as a whole as the main view shows
   * it, so that the next feature takes it as its profile, as a closed sketch stays selected in common modellers. The
   * sketch's view comes with the reply, before the model is shown. A 3D sketch selects nothing: its curves may be a path
   * as well as a profile, and a path that crosses itself encloses a region that nobody drew as one.
   */
  const finishSketch = async () => {
    const { mode } = store.getState();
    const feature = mode.kind === 'sketch' ? mode.feature : null;
    if (!(await sendPartChange({ type: 'finishSketch', quality: shown }))) {
      return;
    }
    toModel();
    const closed = store.getState().part?.features.find(({ name }) => name === feature);
    if (feature !== null && closed?.spec.type !== 'spatialSketch') {
      store.setState((state) => ({ selection: sketchProfile(state.views.Main, feature) }));
    }
  };

  /** The components the open sketch was asked to know, by their paths, with the answers; emptied with every sketch. */
  const meetings = new Map<string, Promise<boolean>>();

  /** Asks the kernel for the names the open sketch of `feature` knows the objects of `occurrence` by. */
  const meet = async (occurrence: Revived<OccurrenceView>, feature: NameId): Promise<boolean> => {
    const outcome = await send({ type: 'sketchSurroundings', path: [...occurrence.path] }, {}, false);
    if (outcome.kind !== 'ok' || outcome.body.type !== 'sketchSurroundings') {
      return false;
    }
    const known = new Map(outcome.body.objects.map(({ object, known: name }) => [object, name]));
    // The components do not move while the sketch is open, so that the answer holds as long as it is.
    if (store.getState().sketch?.feature !== feature) {
      return false;
    }
    store.setState(({ neighbours }) => ({ neighbours: [...neighbours, { occurrence, known }] }));
    return true;
  };

  const openSketch = async (feature: NameId): Promise<boolean> => {
    const outcome = await send({ type: 'openSketch', feature, quality: shown });
    if (outcome.kind !== 'ok' || outcome.body.type !== 'sketch') {
      return false;
    }
    meetings.clear();
    store.setState({
      mode: { kind: 'sketch', feature },
      sketch: outcome.body.sketch,
      neighbours: [],
      curveImages: NO_CURVE_IMAGES,
      flat: keptFlat(outcome.body.sketch),
      selection: [],
      hover: null,
      hoverReference: false,
    });
    return true;
  };

  /** The open cage, if the mode is `subd`. */
  const openCage = (): SubdState | null => store.getState().subd;

  /** How many previews of the open cage were asked for: the one answered last is the newest if its number is this. */
  let subdPreviewsAsked = 0;

  /** Changes the state of the open cage; nothing if no cage is open. */
  const changeCage = (change: (open: SubdState) => Partial<SubdState>) => {
    store.setState((state) => (state.subd === null ? {} : { subd: { ...state.subd, ...change(state.subd) } }));
  };

  /**
   * Takes the cage of a reply of the open cage: the difference of its view is applied to what is held, the selection
   * keeps what the cage still has (or becomes what the tool left selected, with `adoptSelection`), and the history
   * flags, findings and the error of the view are those of the view.
   */
  const applySubdReply = (
    body: Extract<Revived<ReplyBody>, { readonly type: 'subd' }>,
    adoptSelection: boolean,
    request: string,
  ) => {
    const { subd: view } = body;
    changeCage((open) => {
      const held = applySubdView(open.held, view);
      const kept = adoptSelection ? selectionOf(body.selection) : open.selection;
      return {
        held,
        selection: view.previewing ? kept : heldSelection(kept, held.cage),
        tool: adoptSelection && open.tool !== null ? { ...open.tool, armed: false } : open.tool,
        density: view.density,
        canUndo: view.canUndo,
        canRedo: view.canRedo,
        previewing: view.previewing,
        findings: view.findings,
        error: view.error,
        matches: view.matches,
        ...deviationsAfter(request, body.deviation, open),
        ...keptAfter(request, held, open),
        refusal: null,
        checked: view.previewing ? open.checked : null,
        hovered: open.hovered.filter((element) => holdsElement(held.cage, element)),
      };
    });
  };

  /**
   * Sends a request on the open cage and takes the cage of its reply. A refusal of the cage (an operation that fails, an
   * element it does not have) or of the geometry of the model a tool takes is kept as the refusal of the cage for its
   * page; any other failure is told as a notice.
   */
  const subdRequest = async (
    body: Revived<RequestBody>,
    options: RequestOptions = {},
    adoptSelection = false,
  ): Promise<SubdOpResult> => {
    const outcome = await send(body, options, false);
    if (outcome.kind === 'superseded') {
      return { kind: 'superseded' };
    }
    if (outcome.kind === 'failed') {
      const { error } = outcome;
      if (error.type === 'subd' || error.type === 'refused') {
        changeCage(() => ({ refusal: error }));
      } else {
        notify('error', refusalNotice(error));
      }
      return { kind: 'refused', error };
    }
    if (outcome.kind !== 'ok' || outcome.body.type !== 'subd') {
      return { kind: 'failed' };
    }
    applySubdReply(outcome.body, adoptSelection, body.type);
    return {
      kind: 'ok',
      created: outcome.body.created,
      selection: outcome.body.selection,
      deviation: outcome.body.deviation,
    };
  };

  const openSubd = async (feature: NameId, thickness = false): Promise<boolean> => {
    const target = { feature, ...(thickness && { thickness: true as const }) };
    const outcome = await send({ type: 'openSubd', ...target, quality: shown });
    if (outcome.kind !== 'ok' || outcome.body.type !== 'subd') {
      return false;
    }
    const { subd: view } = outcome.body;
    const { part, hiddenBodies } = store.getState();
    const spec = part?.features.find((candidate) => candidate.name === feature)?.spec;
    const held = applySubdView(EMPTY_SUBD, view);
    store.setState({
      mode: { kind: 'subd', ...target },
      subd: {
        feature,
        ...(spec?.type === 'optimizeTopology' && {
          baseHidden: new Set([...hiddenBodies, ...studyInputs(spec.study)]),
        }),
        held,
        kept: held,
        before: null,
        lookingBack: false,
        density: view.density,
        selection: new Map(),
        kinds: ALL_KINDS,
        display: 'both',
        tool: null,
        canUndo: view.canUndo,
        canRedo: view.canRedo,
        previewing: view.previewing,
        findings: view.findings,
        error: view.error,
        matches: view.matches,
        deviation: null,
        keptDeviation: null,
        refusal: null,
        checked: null,
        hovered: [],
        facesOption: spec?.type === 'subd' ? spec.faces : 'merged',
      },
      selection: [],
      hover: null,
      hoverReference: false,
    });
    return true;
  };

  /** Closes the open cage with `finishSubd` or `cancelSubd`: a reply that is not a failure closes it. */
  const closeSubd = async (body: Revived<RequestBody>): Promise<boolean> => {
    if (!(await sendPartChange(body))) {
      return false;
    }
    toModel();
    return true;
  };

  /**
   * Finishes the cage; if the page changed the option of the feature, the feature takes it in a step of the history of
   * its own, as a change of the part is refused while a cage is open.
   */
  const finishSubd = async () => {
    const open = openCage();
    if (open === null || !(await closeSubd({ type: 'finishSubd', quality: shown }))) {
      return;
    }
    const spec = store.getState().part?.features.find((feature) => feature.name === open.feature)?.spec;
    if (spec?.type === 'subd' && spec.faces !== open.facesOption) {
      await sendPartChange({
        type: 'edit',
        edit: { type: 'replace', feature: open.feature, spec: { ...spec, faces: open.facesOption }, expressions: [] },
        quality: shown,
      });
    }
  };

  /** The current draft, if a page is open. */
  const currentDraft = (): FeatureDraft | null => {
    const { mode } = store.getState();
    return mode.kind === 'editFeature' ? mode.draft : null;
  };

  const setDraft = (draft: FeatureDraft) => {
    store.setState({ mode: { kind: 'editFeature', draft } });
  };

  /** Notes in the history of the page that `draft` changes to the parameters `spec`, if that begins a step. */
  const recordStep = (draft: FeatureDraft, spec: Spec) => {
    if (recorder.begins(draft.spec, spec, dependencies.now(), dragging)) {
      store.setState((state) => ({ draftHistory: withStep(state.draftHistory, draft) }));
    }
  };

  /** Shows the draft `move` leads to, with its history, and previews it; nothing for none. */
  const goTo = (move: DraftMove | null) => {
    if (move === null) {
      return;
    }
    recorder.rest();
    store.setState({ draftHistory: move.history });
    setDraft(move.draft);
    void preview(move.draft, move.draft.previewable);
  };

  /**
   * Changes the draft of the open page and previews it; with `decided`, the kernel decides whether the change stands
   * (see `tryDraft`).
   */
  const changeDraft = (
    spec: Spec,
    wanted: boolean,
    awaiting: readonly string[] | undefined,
    picks: DraftPicks | null | undefined,
    decided: boolean,
  ) => {
    const draft = currentDraft();
    if (!draft) {
      return;
    }
    // The answer to picks belongs to the step of the picks.
    if (!(draft.picks && draft.picks.offered === null)) {
      recordStep(draft, spec);
    }
    const expressions = withNumbers(draft.expressions, dependencies.specNumbers(spec));
    const next: FeatureDraft = {
      ...draft,
      spec,
      expressions,
      previewable: wanted,
      awaiting: awaiting ?? draft.awaiting,
      ...(picks !== undefined && { picks }),
    };
    setDraft(next);
    if (next.picks && next.picks.offered === null) {
      // The answer to the picks changes the draft again and previews it then.
      return;
    }
    void preview(next, wanted, decided);
  };

  /** Ends the preview of `draft` in the kernel if it has one. Leaves the draft as it is. */
  const endPreview = async (draft: FeatureDraft) => {
    if (isPreviewed(draft.preview)) {
      await send({ type: 'endPreview' }, { replace: PREVIEW_TAG });
    }
  };

  /** Reads an existing feature's original input without constructing a preview. Later draft edits do not invalidate it. */
  const readFeatureInput = async (target: NameId, page: number) => {
    const outcome = await send(
      { type: 'featureInput', feature: target, quality: shown },
      { replace: 'featureInput' },
      false,
    );
    const draft = currentDraft();
    if (page !== featurePageNumber || draft?.target !== target) return;
    if (outcome.kind === 'ok' && outcome.body.type === 'views') {
      setDraft({ ...draft, reference: 'Base' });
    }
  };

  /**
   * Requests the preview of the current draft, or ends the preview. With `decided`, a refusal returns the draft to the
   * parameters of the last preview shown (see `tryDraft`). With `refreshed` it is asked for again at another quality of
   * the meshes.
   */
  const preview = async (draft: FeatureDraft, wanted: boolean, decided = false, refreshed = false) => {
    if (refreshed && draft.preview.status === 'pending' && draft.preview.optimization) return;
    const number = ++draftNumber;
    const finer = refreshed && draft.preview.status === 'shown' && draft.accepted === draft.spec;
    if (draft.previewMode === 'none') {
      client.discardPending(PREVIEW_TAG);
      client.giveUp(PREVIEW_TAG);
      if (draft.preview.status !== 'none') {
        setDraft({ ...draft, preview: { status: 'none' } });
      }
      return;
    }
    if (!wanted || !isDecided(draft)) {
      if (draft.preview.status !== 'none') {
        setDraft({ ...draft, preview: { status: 'none' } });
      }
      client.giveUp(PREVIEW_TAG);
      await endPreview(draft);
      return;
    }
    const incremental = draft.spec.type === 'optimizeTopology' && !finer;
    const history: Revived<OptimizationProgress>[] = [];
    // Preserve the first fit and a bounded sample of later control nets. A finer redraw keeps the same run.
    const cageSteps: CageStep[] = [];
    const MAX_CAGE_STEPS = 16;
    const started = dependencies.now();
    const previous = shownAnswer(draft.preview);
    setDraft({
      ...draft,
      preview: {
        status: 'pending',
        previous,
        ...(incremental && {
          optimization: { history: [], elapsed: 0, mesh: null, elements: null, stage: null, net: null },
        }),
      },
    });
    previewedCoarse = dragging && pixel !== null;
    const quality = dragging && pixel !== null ? dragQuality(pixel, judging) : shown;
    const edit = draftEdit(draft);
    // Every step shows the elements in the section chosen by then.
    const request = (): Parameters<typeof send>[0] =>
      incremental
        ? { type: 'advanceOptimization', edit, quality, section: store.getState().elementSection }
        : { type: 'preview', edit, quality };
    let elements: readonly Revived<ElementSizeView>[] | null = null;
    let outcome = await send(request(), { replace: PREVIEW_TAG }, false, finer);
    while (outcome.kind === 'ok' && outcome.body.type === 'optimizationProgress') {
      const current = currentDraft();
      if (number !== draftNumber || current === null) return;
      const elapsed = dependencies.now() - started;
      const { progress, mesh, stage, net } = outcome.body;
      // The fit has no elements of its own. The number in the last layout stays readable.
      elements = outcome.body.elements ?? elements;
      if (net) {
        const last = cageSteps.at(-1);
        // Keep the latest positions when successive attempts end at the same stage and point count.
        if (last && last.stage === stage && last.net.points.length === net.points.length) cageSteps.pop();
        if (cageSteps.length >= MAX_CAGE_STEPS) {
          const retained = cageSteps.filter((_, i) => i % 2 === 0);
          cageSteps.splice(0, cageSteps.length, ...retained);
        }
        cageSteps.push({ stage, net });
      }
      // The fit can yield several control nets between two equilibria.
      if (history.at(-1)?.iteration !== progress.iteration) history.push(progress);
      setDraft({
        ...current,
        preview: {
          status: 'pending',
          previous,
          optimization: { history: [...history], elapsed, mesh, elements, stage, net },
        },
      });
      // One request advances a solve or a fitting step. Only its reply decides whether to continue.
      // oxlint-disable-next-line no-await-in-loop
      outcome = await send(request(), { replace: PREVIEW_TAG }, false);
    }
    const current = currentDraft();
    if (number !== draftNumber || !current) {
      return;
    }
    // The parameters a refused or stopped preview leaves the page with: those of the last preview shown where the
    // input was decided, else those typed.
    const kept = decided && current.accepted !== null ? current.accepted : current.spec;
    if (outcome.kind === 'ok' && outcome.body.type === 'previewed') {
      const {
        part,
        parameters,
        connectors,
        instances,
        pieces,
        seedParameters,
        fillet,
        curve,
        freeform,
        freeformEdges,
        manipulator,
        changedObjects,
        views,
      } = outcome.body;
      setDraft({
        ...current,
        reference: views.some((view) => view.kind === 'Base') ? 'Base' : current.reference,
        accepted: current.spec,
        preview: {
          status: 'shown',
          feature: previewedFeature(current, part),
          ...(cageSteps.length > 0 && { cageSteps }),
          ...(finer && previous?.status === 'shown' && previous.cageSteps && { cageSteps: previous.cageSteps }),
          parameters,
          connectors,
          instances,
          pieces,
          seedParameters,
          fillet,
          curve,
          freeform,
          freeformEdges,
          manipulator,
          changedObjects,
        },
      });
    } else if (outcome.kind === 'failed') {
      const freeformEdges = keptFreeformEdges(current);
      setDraft({
        ...current,
        spec: kept,
        preview: { status: 'refused', error: outcome.error, ...(freeformEdges && { freeformEdges }) },
      });
    } else if (outcome.kind === 'withheld' || outcome.kind === 'unavailable') {
      setDraft({ ...current, spec: kept, preview: { status: 'lost' } });
    } else if (outcome.kind === 'cancelled') {
      // The kernel stopped the preview in place: it still shows the answer before, or none.
      const before =
        current.preview.status === 'pending' ? (current.preview.previous ?? { status: 'none' }) : current.preview;
      setDraft({ ...current, spec: kept, preview: before });
    }
  };

  /**
   * Asks for the views at the quality of the view if they need a finer one than they were last asked at, or if they
   * are at the kernel's default, which is not derived from the view; and for the preview shown, unless a value is
   * being dragged (its end asks for the preview). Nothing before a session holds a part or the size of a pixel is
   * known: the part is opened at the quality of the view then.
   */
  const refresh = async () => {
    refreshTimer = null;
    if (pixel === null || store.getState().part === null) {
      return;
    }
    const quality = fineQuality(pixel, judging);
    if (shown !== null && quality.chord >= shown.chord) {
      return;
    }
    const before = shown;
    shown = quality;
    const views = send({ type: 'refresh', quality }, { replace: REFRESH_TAG }, true, true);
    const draft = currentDraft();
    if (draft !== null && isPreviewed(draft.preview) && !dragging) {
      void preview(draft, true, false, true);
    }
    // A refresh stopped or not sent leaves the views at the quality before, so that the next refresh asks again; unless
    // something announced another quality meanwhile.
    const { kind } = await views;
    if ((kind === 'cancelled' || kind === 'withheld') && shown === quality) {
      shown = before;
    }
  };

  /** Asks for a refresh once the size of a pixel rests for `REFRESH_DELAY_MS`; a change before that starts over. */
  const scheduleRefresh = () => {
    if (refreshTimer !== null) {
      clearTimeout(refreshTimer);
    }
    refreshTimer = setTimeout(() => void refresh(), REFRESH_DELAY_MS);
  };

  /**
   * Connects and opens the autosaved part, or a new one; the part arrives as the client's `restored`. Where a part was
   * open when the kernel could not be reached any more, it is opened again.
   */
  const connect = async () => {
    const { part, assembly } = store.getState();
    store.setState({ connection: { status: 'connecting' } });
    if (part !== null || assembly !== null) {
      await client.reconnect();
      return;
    }
    // The kept part may have texts, so the session gets the fonts first. They are read before the connection is ready:
    // what the user sends then comes after the kept part, which would replace a part they opened before it.
    store.setState({ fonts: await dependencies.fonts.list() });
    const outcome = await client.connect();
    if (outcome.kind !== 'ok') {
      return;
    }
    await client.openKept();
    reportNewFailures(null, store.getState().part);
  };

  /** Applies the draft and closes its page (see `AppActions.commitFeature`). */
  const commitDraft = async (save?: 'setup'): Promise<boolean> => {
    const draft = currentDraft();
    if (!draft || !isDecided(draft)) {
      return false;
    }
    if (save === 'setup') {
      if (draft.spec.type !== 'optimizeTopology' || draft.preview.status === 'pending') return false;
    } else if (draft.spec.type === 'optimizeTopology' && !solvedDraft(draft)) return false;
    draftNumber++;
    // A session that ends takes the page with it, and the names the draft holds are its; the page comes back on its own.
    const session = losses;
    await endPreview(draft);
    if (session !== losses) {
      return false;
    }
    const applied = await sendPartChange({ type: 'edit', edit: draftEdit(draft, save), quality: shown });
    if (!applied) {
      if (session === losses) {
        setDraft({ ...draft, preview: { status: 'none' } });
      }
      return false;
    }
    toModel();
    const { part } = store.getState();
    const created = draft.target === null && part !== null ? insertedFeature(part) : null;
    const sketch = ['sketch', 'spatialSketch', 'surfaceSketch'].includes(draft.spec.type);
    if (sketch && created !== null) {
      await openSketch(created.name);
    }
    return true;
  };

  const actions: AppActions = {
    start() {
      // A start that ended holds as long as the kernel can be reached.
      if (lastStart === null || (!starts && store.getState().connection.status === 'unreachable')) {
        starts = true;
        lastStart = connect().finally(() => {
          starts = false;
        });
      }
      return lastStart;
    },

    cancel() {
      dependencies.earlier?.cancel();
      client.cancel();
    },

    async takeFile(content) {
      const { earlier } = dependencies;
      if (earlier === null || !isUnlocated(content)) {
        return content;
      }
      located += 1;
      store.setState((state) => ({ locating: state.locating ?? dependencies.now() }));
      const outcome = await earlier.locate(content);
      located -= 1;
      if (located === 0) {
        store.setState({ locating: null });
      }
      switch (outcome.kind) {
        case 'located':
          return outcome.content;
        case 'cancelled':
          return null;
        case 'refused':
        case 'failed':
          notify('error', { kind: 'notLocated', cause: outcome.kind, detail: outcome.detail });
          return null;
      }
    },

    async newPart() {
      const quality = viewQuality();
      if (await sendPartChange({ type: 'newPart', quality }, { label: documentLabel(UNNAMED) })) {
        shown = quality;
        takeDocument(UNNAMED);
        toModel();
      }
    },

    async newAssembly(label) {
      const quality = viewQuality();
      const body: Revived<RequestBody> = { type: 'assembly', request: { type: 'newAssembly', label, quality } };
      if (await sendPartChange(body, { label: documentLabel(UNNAMED) })) {
        shown = quality;
        takeDocument(UNNAMED);
        toModel();
      }
    },

    async saveDocument() {
      if (store.getState().assembly === null) {
        const outcome = await send({ type: 'savePart' });
        return outcome.kind === 'ok' && outcome.body.type === 'partFile' ? outcome.body.content : null;
      }
      const outcome = await send({ type: 'assembly', request: { type: 'saveAssembly' } });
      return outcome.kind === 'ok' && outcome.body.type === 'assemblyFile' ? outcome.body.content : null;
    },

    async assemblyRequest(request) {
      const body = { type: 'assembly', request: withQuality(request, shown) } as const;
      const changed = send(body).then((outcome) => {
        const { mode } = store.getState();
        if (outcome.kind === 'ok' && mode.kind === 'assembly' && changesDocument(body, outcome.body)) {
          store.setState({ mode: { ...mode, steps: mode.steps + 1 } });
        }
        return outcome.kind === 'ok';
      });
      lastAssemblyChange = changed;
      return changed;
    },

    async placeRequest(request, purpose) {
      const outcome = await send({ type: 'assembly', request }, { replace: purpose });
      return outcome.kind === 'ok';
    },

    async mateKinds(a, b) {
      const outcome = await send(
        { type: 'assembly', request: { type: 'mateKinds', a, b } },
        { replace: 'mateKinds' },
        false,
      );
      return outcome.kind === 'ok' && outcome.body.type === 'mateKinds' ? outcome.body : null;
    },

    async bom(structure) {
      const outcome = await send({ type: 'assembly', request: { type: 'bom', structure } });
      return outcome.kind === 'ok' && outcome.body.type === 'bom' ? outcome.body.rows : null;
    },

    async assemblyInterference(scope, options) {
      const request = { type: 'interference', scope: scope.map((path) => [...path]), options } as const;
      const outcome = await send({ type: 'assembly', request });
      return outcome.kind === 'ok' && outcome.body.type === 'assemblyInterference' ? outcome.body.interference : null;
    },

    async assemblyInterferenceRegion(a, b) {
      const request = { type: 'interferenceRegion', a, b, quality: null } as const;
      const outcome = await send({ type: 'assembly', request }, { replace: 'interferenceRegion' });
      return outcome.kind === 'ok' && outcome.body.type === 'interferenceRegion' ? outcome.body.region : null;
    },

    async exportDefinition(definition) {
      const outcome = await send({ type: 'assembly', request: { type: 'exportDefinition', definition } });
      return outcome.kind === 'ok' && outcome.body.type === 'definitionFile' ? outcome.body.content : null;
    },

    async exportStep(request) {
      const outcome = await send({ type: 'exportStep', ...request });
      return outcome.kind === 'ok' && outcome.body.type === 'stepFile' ? outcome.body.content : null;
    },

    async exportStl(request) {
      const outcome = await send({ type: 'exportStl', ...request });
      if (outcome.kind !== 'ok' || outcome.body.type !== 'stlFile') {
        return null;
      }
      const { content, triangles, deviation } = outcome.body;
      return { bytes: content, triangles, deviation };
    },

    async captureBug(objects) {
      const { mode } = store.getState();
      const edit = mode.kind === 'editFeature' ? draftEdit(mode.draft) : null;
      const outcome = await send({ type: 'captureBug', edit, objects: [...objects] });
      if (outcome.kind !== 'ok' || outcome.body.type !== 'bugCapture') {
        return null;
      }
      const { part, attempted, refused, names, objects: captured } = outcome.body;
      return { part, attempted, refused, names, objects: captured };
    },

    openPart(content, name) {
      if (name !== null) {
        assertPartName(name);
      }
      const open = async () => {
        const taken = await actions.takeFile(content);
        if (taken !== null) {
          await openContent(taken, { name, stored: false });
        }
      };
      return open();
    },

    openStored(name) {
      assertPartName(name);
      return inTurn(async () => {
        const content = await actions.loadStored(name);
        if (content !== null) {
          await openContent(content, { name, stored: true });
        }
      });
    },

    storePart(name, replace) {
      assertPartName(name);
      return inTurn(async (): Promise<StoreResult> => {
        const { document, documentNumber } = store.getState();
        const own = document.stored && document.name === name;
        const content = await actions.saveDocument();
        if (content === null) {
          return 'failed';
        }
        const result = await dependencies.library.store(name, content, replace || own);
        switch (result) {
          case 'taken':
            return result;
          case 'failed':
            notify('error', { kind: 'libraryFailed', operation: 'write' });
            return result;
          case 'stored':
            if (store.getState().documentNumber === documentNumber) {
              setDocument({ name, stored: true });
            }
            notify('info', { kind: 'stored', name });
            return result;
        }
      });
    },

    rename(name, replace) {
      assertPartName(name);
      return inTurn(async () => {
        const { document, documentNumber } = store.getState();
        if (document.name === name) {
          return 'renamed';
        }
        if (!document.stored || document.name === null) {
          setDocument({ name, stored: false });
          return 'renamed';
        }
        const result = await dependencies.library.rename(document.name, name, replace);
        switch (result) {
          case 'taken':
            return result;
          case 'failed':
            notify('error', { kind: 'libraryFailed', operation: 'write' });
            return result;
          case 'renamed':
          case 'missing':
            // A part whose entry is gone (e.g. removed in another tab) is no longer stored.
            if (store.getState().documentNumber === documentNumber) {
              setDocument({ name, stored: result === 'renamed' });
            }
            return 'renamed';
        }
      });
    },

    async listStored() {
      const entries = await dependencies.library.list();
      if (entries === null) {
        notify('error', { kind: 'libraryFailed', operation: 'read' });
      }
      return entries;
    },

    async loadStored(name) {
      assertPartName(name);
      const content = await dependencies.library.load(name);
      if (content === null) {
        notify('error', { kind: 'libraryFailed', operation: 'read' });
      }
      return content;
    },

    removeStored(name) {
      assertPartName(name);
      return inTurn(async () => {
        if (!(await dependencies.library.remove(name))) {
          notify('error', { kind: 'libraryFailed', operation: 'write' });
          return false;
        }
        const { document } = store.getState();
        if (document.stored && document.name === name) {
          setDocument({ name, stored: false });
        }
        return true;
      });
    },

    edit(edit) {
      return sendPartChange({ type: 'edit', edit, quality: shown });
    },

    async editAll(edits) {
      const [first, ...others] = edits;
      if (first === undefined) {
        return false;
      }
      return actions.edit(others.length === 0 ? first : { type: 'several', edits: [first, ...others] });
    },

    async undo() {
      await sendPartChange({ type: 'undo', quality: shown });
    },

    async redo() {
      await sendPartChange({ type: 'redo', quality: shown });
    },

    inspect,

    evaluate,

    select(names) {
      store.setState({ selection: names });
    },

    toggleSelected(name) {
      store.setState((state) => ({ selection: toggled(state.selection, name) }));
    },

    setBodiesHidden(bodies, hidden) {
      studyVisibility.manual(bodies);
      const hiddenBodies = new Set(store.getState().hiddenBodies);
      for (const body of bodies) {
        if (hidden) hiddenBodies.add(body);
        else hiddenBodies.delete(body);
      }
      store.setState({ hiddenBodies, selection: [], hover: null, hoverReference: false });
    },

    setHover(name, reference = false) {
      const hoverReference = name !== null && reference;
      if (store.getState().hover !== name || store.getState().hoverReference !== hoverReference) {
        store.setState({ hover: name, hoverReference });
      }
    },

    beginFeature(spec, target, wanted, awaiting = [], previewMode = 'ghost', expressions, picks) {
      const drivers =
        target === null ? [] : (store.getState().part?.features.find((f) => f.name === target)?.drivers ?? []);
      const draft: FeatureDraft = {
        target,
        spec,
        awaiting,
        previewable: wanted,
        previewMode,
        reference: 'Main',
        preview: { status: 'none' },
        accepted: null,
        expressions: expressions ?? drivers,
        // Without objects there is nothing to ask the kernel: the parameters given stand.
        ...(picks && { picks: { objects: picks, offered: picks.length === 0 ? [] : null } }),
      };
      const page = ++featurePageNumber;
      recorder.rest();
      setDraft(draft);
      store.setState({ selection: [], hover: null, hoverReference: false, draftHistory: EMPTY_DRAFT_HISTORY });
      if (target !== null) void readFeatureInput(target, page);
      void preview(draft, wanted);
    },

    async runOptimization() {
      const draft = currentDraft();
      if (draft?.spec.type !== 'optimizeTopology' || draft.preview.status === 'pending') return;
      await preview(draft, true);
    },

    stopOptimization() {
      const draft = currentDraft();
      if (draft?.spec.type === 'optimizeTopology' && draft.preview.status === 'pending') void preview(draft, false);
    },

    setElementSection(elementSection) {
      store.setState({ elementSection });
    },

    setPreviewMode(previewMode) {
      const draft = currentDraft();
      if (draft === null || draft.previewMode === previewMode) {
        return;
      }
      const next = { ...draft, previewMode };
      setDraft(next);
      if (previewMode === 'none' || draft.previewMode === 'none') {
        void preview(next, next.previewable);
      }
    },

    setCompared(compared) {
      const draft = currentDraft();
      if (draft !== null && (draft.compared ?? false) !== compared) {
        setDraft({ ...draft, compared });
      }
    },

    async lightestFreeform(face, tolerance) {
      const draft = currentDraft();
      if (draft === null || draft.spec.type !== 'freeform') {
        return null;
      }
      const outcome = await send({ type: 'lightestFreeform', edit: draftEdit(draft), face, tolerance });
      return outcome.kind === 'ok' && outcome.body.type === 'lightestFreeform' ? outcome.body.net : null;
    },

    updateDraft(spec, wanted, awaiting, picks) {
      changeDraft(spec, wanted, awaiting, picks, false);
    },

    tryDraft(spec, wanted, awaiting) {
      changeDraft(spec, wanted, awaiting, undefined, true);
    },

    settleDraft(spec) {
      const draft = currentDraft();
      if (draft !== null) {
        recorder.rest();
        setDraft({ ...draft, spec, accepted: spec });
      }
    },

    undoDraft() {
      const draft = currentDraft();
      goTo(draft === null ? null : draftBefore(store.getState().draftHistory, draft));
    },

    redoDraft() {
      const draft = currentDraft();
      goTo(draft === null ? null : draftAfter(store.getState().draftHistory, draft));
    },

    setExpression(number, text) {
      const draft = currentDraft();
      if (draft === null) {
        return;
      }
      recordStep(draft, draft.spec);
      const next = { ...draft, expressions: withExpression(draft.expressions, number, text) };
      setDraft(next);
      void preview(next, next.previewable);
    },

    removeNumbers(field, index, scope = {}) {
      const draft = currentDraft();
      if (draft !== null) {
        setDraft({ ...draft, expressions: withoutIndex(draft.expressions, field, index, scope) });
      }
    },

    async evaluateNumber(text, kind) {
      const outcome = await send({ type: 'evaluate', text, kind }, {}, false);
      return outcome.kind === 'ok' && outcome.body.type === 'evaluated'
        ? { result: outcome.body.result, namesVariable: outcome.body.namesVariable }
        : null;
    },

    async evaluateVariables(variables, renames) {
      const outcome = await send(
        { type: 'evaluateVariables', variables: [...variables], renames: renames.map(([old, now]) => [old, now]) },
        { replace: EVALUATE_VARIABLES_TAG },
        false,
      );
      return outcome.kind === 'ok' && outcome.body.type === 'variablesEvaluated'
        ? { rows: outcome.body.rows, expressions: outcome.body.expressions }
        : null;
    },

    async setVariables(variables, renames) {
      const before = store.getState().part;
      const body: Revived<RequestBody> = {
        type: 'edit',
        edit: { type: 'setVariables', variables: [...variables], renames: renames.map(([old, now]) => [old, now]) },
        quality: shown,
      };
      const outcome = await send(body, {}, false);
      switch (outcome.kind) {
        case 'ok':
          applyPartBody(body.type, outcome.body);
          reportNewFailures(before, store.getState().part);
          return { kind: 'applied' };
        case 'failed':
          return { kind: 'refused', error: outcome.error };
        case 'cancelled':
        case 'lost':
        case 'withheld':
        case 'superseded':
        case 'unavailable':
          return { kind: 'unavailable' };
      }
    },

    held: () => returning ?? heldNow(),

    userActed() {
      client.acted();
    },

    async restore(held) {
      returning = held;
      const ids = heldIds(held, dependencies.specNames);
      let renamed = held;
      if (ids.length > 0) {
        const outcome = await send({ type: 'resync', nodes: [...held.nodes], names: ids });
        if (outcome.kind === 'lost' || outcome.kind === 'cancelled' || outcome.kind === 'unavailable') {
          // No session numbered them: they are brought back in the next one.
          return;
        }
        // The kernel numbers every name asked for, in order; anything else counts as refused.
        if (outcome.kind !== 'ok' || outcome.body.type !== 'resynced' || outcome.body.names.length !== ids.length) {
          returning = null;
          return;
        }
        const { names } = outcome.body;
        const now = new Map(ids.map((id, i) => [id, names[i]]));
        renamed = renamedHeld(
          held,
          (id) => {
            const next = now.get(id);
            if (next === undefined) {
              throw new Error(`the name ${id} is held, so it was asked for and numbered`);
            }
            return next;
          },
          dependencies.specNames,
        );
      }
      returning = null;
      if (store.getState().mode.kind !== 'model') {
        return;
      }
      const { mode } = renamed;
      if (mode.kind === 'sketch') {
        await openSketch(mode.feature);
      } else if (mode.kind === 'subd') {
        await openSubd(mode.feature, mode.thickness);
      } else if (mode.kind === 'editFeature') {
        const { spec, target, preview: wanted, awaiting, previewMode, expressions, picks, previewLost } = mode;
        if (previewLost === true) {
          // Known also where another page of the browser saw the session end.
          client.withhold('preview');
        }
        actions.beginFeature(spec, target, wanted, awaiting, previewMode, expressions, picks);
      }
      store.setState({ selection: renamed.selection });
    },

    commitFeature(save) {
      if (committing?.page !== featurePageNumber) {
        const sent = { page: featurePageNumber, applied: commitDraft(save) };
        committing = sent;
        const done = () => {
          if (committing === sent) {
            committing = null;
          }
        };
        sent.applied.then(done, done);
      }
      return committing.applied;
    },

    openAssemblyPage(page, steps = 0) {
      const { assembly, mode } = store.getState();
      if (assembly === null || assembly.view.editing !== null || (mode.kind !== 'model' && mode.kind !== 'assembly')) {
        throw new Error('a page of the assembly opens on an assembly that is the model, from the model or a page');
      }
      store.setState({ mode: { kind: 'assembly', page, steps } });
    },

    setAssemblyPage(page) {
      const { mode } = store.getState();
      if (mode.kind !== 'assembly') {
        throw new Error('only an open page of the assembly takes another state');
      }
      store.setState({ mode: { ...mode, page } });
    },

    closeAssemblyPage() {
      const { mode, assembly } = store.getState();
      if (mode.kind === 'assembly') {
        store.setState({ mode: MODEL_MODE, assembly: assembly === null ? null : withPlaced(assembly, null) });
      }
    },

    async cancelAssemblyPage() {
      // A change the kernel has not answered yet (a component just let go) belongs to the page as well.
      await lastAssemblyChange;
      const { mode } = store.getState();
      const steps = mode.kind === 'assembly' ? mode.steps : 0;
      actions.closeAssemblyPage();
      // The kernel answers in the order asked, so nothing the user does next comes in between.
      await Promise.all(Array.from({ length: steps }, () => actions.undo()));
    },

    async cancelFeature() {
      const draft = currentDraft();
      if (!draft) {
        return;
      }
      draftNumber++;
      toModel();
      client.giveUp(PREVIEW_TAG);
      await endPreview(draft);
    },

    openSketch,

    editSketch(ops) {
      return sketchChange(() => sketchRequest({ type: 'editSketch', ops }));
    },

    async createSubd() {
      const applied = await sendPartChange({
        type: 'edit',
        edit: { type: 'insert', spec: { type: 'subd', faces: 'merged' }, expressions: [] },
        quality: shown,
      });
      const { part } = store.getState();
      const created = applied && part !== null ? insertedFeature(part) : null;
      return created === null ? false : openSubd(created.name);
    },

    openSubd,

    editSubd(ops) {
      return subdRequest({ type: 'editSubd', ops: [...ops], quality: shown }, {}, true);
    },

    replaceSubdEdit(ops) {
      return subdRequest({ type: 'replaceSubdEdit', ops: [...ops], quality: shown }, {}, true);
    },

    async previewSubd(ops) {
      const asked = ++subdPreviewsAsked;
      const result = await subdRequest({ type: 'previewSubd', ops: [...ops] }, { replace: SUBD_PREVIEW_TAG });
      // The values are refused, so there is no preview of them; the kernel still holds the one before, which would stay
      // shown beside the reason of the refusal. Unless a newer preview was asked meanwhile, whose answer replaces it.
      if (result.kind === 'refused' && asked === subdPreviewsAsked && openCage()?.previewing === true) {
        const refusal = openCage()?.refusal ?? null;
        const ended = await subdRequest({ type: 'endSubdPreview' }, { replace: SUBD_PREVIEW_TAG });
        if (ended.kind === 'ok') {
          changeCage(() => ({ refusal }));
        }
      }
      return result;
    },

    endSubdPreview() {
      return subdRequest({ type: 'endSubdPreview' }, { replace: SUBD_PREVIEW_TAG });
    },

    async subdFrame(elements) {
      const outcome = await send({ type: 'subdFrame', elements: [...elements] }, {}, false);
      return outcome.kind === 'ok' && outcome.body.type === 'subdFrame' ? outcome.body.frame : null;
    },

    async subdInfluence(elements, soft) {
      const outcome = await send({ type: 'subdInfluence', elements: [...elements], soft }, {}, false);
      if (outcome.kind !== 'ok' || outcome.body.type !== 'subdInfluence') {
        return null;
      }
      const { numbers, weights } = outcome.body;
      return new Map(Array.from(numbers, (number, i) => [number, weights[i] ?? 0]));
    },

    removeSubdMatch(index) {
      return subdRequest({ type: 'removeSubdMatch', index, quality: shown });
    },

    async selectSubd(query) {
      const outcome = await send({ type: 'selectSubd', query }, {}, false);
      return outcome.kind === 'ok' && outcome.body.type === 'subdSelection' ? outcome.body.elements : null;
    },

    async undoSubd() {
      await subdRequest({ type: 'undoSubd', quality: shown });
    },

    async redoSubd() {
      await subdRequest({ type: 'redoSubd', quality: shown });
    },

    async checkSubd() {
      const outcome = await send({ type: 'checkSubd' }, {}, false);
      const findings = outcome.kind === 'ok' && outcome.body.type === 'subdFindings' ? outcome.body.findings : null;
      changeCage(() => ({ checked: findings }));
      return findings;
    },

    async exportSubdMesh(what) {
      const outcome = await send({ type: 'exportSubdMesh', what });
      return outcome.kind === 'ok' && outcome.body.type === 'subdMesh' ? outcome.body.content : null;
    },

    finishSubd,

    async cancelSubd() {
      await closeSubd({ type: 'cancelSubd', quality: shown });
    },

    setSubdSelection(elements) {
      changeCage((open) => selectionChange(open, selectionOf(elements)));
    },

    addSubdSelection(elements) {
      changeCage((open) => selectionChange(open, withElements(open.selection, elements)));
    },

    toggleSubdSelected(element) {
      changeCage((open) => selectionChange(open, toggledElement(open.selection, element)));
    },

    setSubdKinds(kinds) {
      changeCage(() => ({ kinds }));
    },

    setSubdDisplay(display) {
      changeCage(() => ({ display }));
    },

    setSubdTool(tool) {
      changeCage(() => ({ tool: tool === null ? null : { ...tool, armed: true } }));
    },

    setSubdValues(values) {
      changeCage((open) =>
        open.tool === null ? {} : { tool: { ...open.tool, values: { ...open.tool.values, ...values }, armed: true } },
      );
    },

    lookBackSubd(looking) {
      changeCage((open) => (open.lookingBack === looking ? {} : { lookingBack: looking }));
    },

    setSubdHover(elements) {
      changeCage((open) => ({
        hovered: elements.filter((element) => holdsElement(open.held.cage, element)),
      }));
    },

    setSubdFaces(facesOption) {
      changeCage(() => ({ facesOption }));
    },

    async addFont(font) {
      const outcome = await send({ type: 'addFont', name: font.name, data: font.data });
      if (outcome.kind !== 'ok') {
        return false;
      }
      if (store.getState().fonts.every(({ name }) => name !== font.name)) {
        store.setState((state) => ({ fonts: [...state.fonts, font] }));
        if (!(await dependencies.fonts.keep(font))) {
          notify('error', { kind: 'fontNotKept' });
        }
      }
      return true;
    },

    previewSketch(ops) {
      return sketchRequest({ type: 'previewSketch', ops }, { replace: SKETCH_PREVIEW_TAG }, false);
    },

    endSketchPreview() {
      return sketchRequest({ type: 'endSketchPreview' }, { replace: SKETCH_PREVIEW_TAG });
    },

    async dimensionCandidates(picks) {
      const outcome = await send({ type: 'dimensionCandidates', picks: [...picks] });
      return outcome.kind === 'ok' && outcome.body.type === 'dimensionCandidates' ? outcome.body.candidates : null;
    },

    async tangentChain(object) {
      const outcome = await send({ type: 'tangentChain', view: 'Main', object });
      return outcome.kind === 'ok' && outcome.body.type === 'tangentChain' ? outcome.body.objects : null;
    },

    async smoothNeighbours(feature, faces) {
      const outcome = await send({ type: 'smoothNeighbours', feature, faces: [...faces] });
      return outcome.kind === 'ok' && outcome.body.type === 'smoothNeighbours'
        ? { adjacent: outcome.body.adjacent, reachable: outcome.body.reachable }
        : null;
    },

    async copyLosses(source, link) {
      const outcome = await send({ type: 'sketchCopyLosses', source, link });
      return outcome.kind === 'ok' && outcome.body.type === 'sketchCopyLosses' ? outcome.body.losses : null;
    },

    async planeWays(feature, picks, distance, angle) {
      const outcome = await send(
        { type: 'planeWays', feature, picks: [...picks], distance, angle },
        { replace: 'planeWays' },
        false,
      );
      switch (outcome.kind) {
        case 'ok':
          return outcome.body.type === 'planeWays' ? outcome.body.ways : null;
        case 'failed':
        case 'cancelled':
          return [];
        case 'lost':
        case 'withheld':
        case 'superseded':
        case 'unavailable':
          return null;
      }
    },

    async unwrapStage(stage) {
      const outcome = await send({ type: 'unwrapStage', stage }, { replace: UNWRAP_STAGE_TAG }, false);
      return outcome.kind === 'ok' && outcome.body.type === 'unwrapStage' ? outcome.body.stage : null;
    },

    meetNeighbour(path) {
      const { sketch, assembly, neighbours } = store.getState();
      const occurrence = assembly === null ? null : occurrenceAt(assembly.view, path);
      if (sketch === null || occurrence === null) {
        return Promise.resolve(false);
      }
      if (neighbourAt(neighbours, path) !== null) {
        return Promise.resolve(true);
      }
      const key = path.join();
      const asked = meetings.get(key) ?? meet(occurrence, sketch.feature);
      meetings.set(key, asked);
      return asked;
    },

    async snapPoints(anchor) {
      const feature = store.getState().sketch?.feature;
      const outcome = await send(
        {
          type: 'snapPoints',
          anchor: anchor && [anchor[0], anchor[1], anchor[2]],
          around: store.getState().neighbours.map(({ occurrence }) => occurrence.path.slice()),
        },
        { replace: SNAP_POINTS_TAG },
        false,
      );
      if (outcome.kind !== 'ok' || outcome.body.type !== 'snapPoints') {
        return null;
      }
      const { points, images } = outcome.body;
      // An answer that comes after the sketch closed, or for another one, tells nothing about the open one.
      if (store.getState().sketch?.feature === feature) {
        store.setState({ curveImages: new Map(images.map(({ curve, image }) => [curve, image])) });
      }
      return points;
    },

    dragPoint(point, target, sight) {
      // A position the solver cannot reach while dragging is no error to report: the sketch stays as last solved.
      return sketchRequest(
        { type: 'dragSketch', point, target: [...target], sight: sight && [...sight] },
        { replace: DRAG_TAG },
        false,
      );
    },

    dragEntity(entity, grab, target, sight) {
      // As for a point: a position the solver cannot reach while dragging is no error to report.
      return sketchRequest(
        { type: 'dragSketchEntity', entity, grab: [...grab], target: [...target], sight: sight && [...sight] },
        { replace: DRAG_TAG },
        false,
      );
    },

    endDrag(ops) {
      return sketchChange(async () => {
        const ended = await sketchRequest({ type: 'endDrag', ops });
        // The operations were refused, which leaves the drag in progress.
        return ended.kind === 'refused' && ops.length > 0 ? sketchRequest({ type: 'endDrag', ops: [] }) : ended;
      });
    },

    async undoSketch() {
      await sketchChange(() => sketchRequest({ type: 'undoSketch' }));
    },

    async redoSketch() {
      await sketchChange(() => sketchRequest({ type: 'redoSketch' }));
    },

    finishSketch: () => sketchChange(finishSketch),

    cancelSketch: () => sketchChange(() => closeSketch({ type: 'cancelSketch' })),

    notify,

    setPixelSize(size) {
      if (!(size > 0 && Number.isFinite(size))) {
        throw new Error(`the size of a pixel is positive and finite, got ${size}`);
      }
      if (size === pixel) {
        return;
      }
      pixel = size;
      scheduleRefresh();
    },

    setJudging(now) {
      if (now === judging) {
        return;
      }
      judging = now;
      scheduleRefresh();
    },

    setDragging(now) {
      if (now === dragging) {
        return;
      }
      dragging = now;
      recorder.rest();
      const draft = currentDraft();
      if (!now && previewedCoarse && draft !== null && isPreviewed(draft.preview)) {
        void preview(draft, true);
      }
    },

    dismissNotice(id) {
      store.setState((state) => ({ notices: state.notices.filter((notice) => notice.id !== id) }));
    },
  };

  return { store, actions };
}

/** The change of the state of the cage that a selection chosen by the user makes: the tool is shown on it. */
function selectionChange(open: SubdState, chosen: SubdState['selection']): Partial<SubdState> {
  return {
    selection: heldSelection(chosen, open.held.cage),
    tool: open.tool === null ? null : { ...open.tool, armed: open.tool.armed || open.tool.selective },
  };
}

/** The edit that applies a draft, with the expressions of its numbers. */
export function draftEdit(
  draft: Pick<FeatureDraft, 'spec' | 'target' | 'expressions'>,
  save?: 'setup',
): Revived<FeatureEdit> {
  const expressions = [...draft.expressions];
  // Editing a stored setup always runs the current inputs on Run. Only an explicit setup save defers regeneration.
  const deferred = save === 'setup';
  const spec =
    draft.spec.type === 'optimizeTopology' && draft.spec.study.deferred !== deferred
      ? { ...draft.spec, study: { ...draft.spec.study, deferred } }
      : draft.spec;
  return draft.target === null
    ? { type: 'insert', spec, expressions }
    : { type: 'replace', feature: draft.target, spec, expressions };
}

/**
 * The edges of the faces of a Freeform that the last answer to the preview of `draft` gave, for an answer without them:
 * only while the faces are the ones that answer was for (see `FeatureDraft.accepted`), none otherwise.
 */
function keptFreeformEdges({ preview, spec, accepted }: FeatureDraft) {
  const same =
    spec.type === 'freeform' &&
    accepted?.type === 'freeform' &&
    spec.faces.length === accepted.faces.length &&
    spec.faces.every((face, at) => face === accepted.faces[at]);
  return same ? shownAnswer(preview)?.freeformEdges : undefined;
}

/**
 * The previewed feature in the part of a preview: the feature with the draft's target name, or, for a new feature,
 * the one inserted (see `insertedFeature`).
 */
function previewedFeature(draft: FeatureDraft, part: Revived<PartView>): Revived<FeatureView> | null {
  if (draft.target !== null) {
    return part.features.find((feature) => feature.name === draft.target) ?? null;
  }
  return insertedFeature(part);
}

/**
 * The feature an insert made, in the part the kernel answered the insert with (applied or previewed): the kernel
 * inserts a new feature at the rollback marker and moves the marker behind it, so it is the feature just before the
 * marker. The kernel decides this, not the UI: the position the marker had when the page opened does not count.
 *
 * # Preconditions
 * `part` is the kernel's answer to an insert.
 */
function insertedFeature(part: Revived<PartView>): Revived<FeatureView> | null {
  return part.features[part.rollback - 1] ?? null;
}
