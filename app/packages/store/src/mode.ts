// What the user is doing: looking at the model, editing a sketch, or editing a feature's parameters on its page.
import type { AssemblyPage } from './assembly';
import type {
  DriverView,
  FeatureSpec,
  FeatureView,
  CurvePreviewView,
  FilletPreviewView,
  FrameView,
  FreeformEdgeChoiceView,
  FreeformView,
  InstanceMarkerView,
  SeedParameterView,
  LoftConnectorsView,
  NameId,
  ElementSizeView,
  OptimizationProgress,
  OptimizationStage,
  OptimizationNet,
  RegionMeshView,
  ParameterView,
  PlanePick,
  RequestError,
  Revived,
  TrimPieceView,
  ViewKind,
} from '@purrametric/protocol';

/** The parameters of a feature as the store holds them: deeply readonly, as received from the kernel. */
export type Spec = Revived<FeatureSpec>;

/** How a draft is displayed; scoped to the open edit and never part of the model. */
export type PreviewMode = 'none' | 'ghost' | 'full';

/** One fitting snapshot for comparison against the finished surface during this edit. */
export interface CageStep {
  readonly stage: OptimizationStage;
  readonly net: Revived<OptimizationNet>;
}

/** The kernel's answer to the preview of a draft. */
export type PreviewAnswer =
  /**
   * The kernel previewed the draft; `feature` is the previewed feature with its status, if the part lists it,
   * `parameters` its lengths and angles with where they lie in the model, for the marks the user drags, and
   * `connectors` those of a loft with the outlines of its sections, for the handles the user drags along them, and
   * `instances` the markers of the instances of a pattern, for the user to pick the instances to skip, and
   * `pieces` those the surface bodies of a mutual trim cut each other into, for the user to pick them, absent for none, and
   * `seedParameters` the numbers of the seed features of a pattern of features, for the user to pick those to vary, and
   * `fillet` the control places of a fillet with courses, with the radius at each, and `curve` what a curve feature
   * reports for its page, with the direction of a projection, and `freeform` the nets of the faces a Freeform rebuilds,
   * for the control points the user picks and drags, none where it fails, and `freeformEdges` the edges of those faces
   * with their conditions, also where it fails, absent for none, and `manipulator` the frame at which the handles of a
   * feature with a motion stand (a move of faces), none for a feature without one.
   */
  | {
      readonly status: 'shown';
      /** Sparse progress history for the latest run. Surface meshes are released after each step. */
      readonly cageSteps?: readonly CageStep[];
      /** Changed faces and construction planes, as reported by the kernel. */
      readonly changedObjects: readonly NameId[];
      readonly feature: Revived<FeatureView> | null;
      readonly parameters: readonly Revived<ParameterView>[];
      readonly connectors: Revived<LoftConnectorsView> | null;
      readonly instances: readonly Revived<InstanceMarkerView>[];
      readonly pieces?: readonly Revived<TrimPieceView>[];
      readonly seedParameters: readonly Revived<SeedParameterView>[];
      readonly fillet: Revived<FilletPreviewView> | null;
      readonly curve: Revived<CurvePreviewView> | null;
      readonly freeform: Revived<FreeformView> | null;
      readonly freeformEdges?: readonly Revived<FreeformEdgeChoiceView>[];
      readonly manipulator: Revived<FrameView> | null;
    }
  /**
   * The kernel refused the preview as a whole, e.g. as unsupported. `freeformEdges` are those of its last answer for
   * the same faces, absent for none: the refusal says nothing of them, and the page still needs them to change what was
   * refused.
   */
  | {
      readonly status: 'refused';
      readonly error: Revived<RequestError>;
      readonly freeformEdges?: readonly Revived<FreeformEdgeChoiceView>[];
    };

/** The state of the preview of a draft. */
export type PreviewState =
  /** No preview is shown (the draft is incomplete, or the feature kind has none). */
  | { readonly status: 'none' }
  /**
   * The kernel's session ended on the preview of these parameters, so that it is not asked for again on its own; the
   * next change of the draft asks for its preview.
   */
  | { readonly status: 'lost' }
  /**
   * A preview is requested. `previous` is the answer to the page's previous request, if one came and no preview was
   * ended since: it stays in view until the new answer replaces it, so that the view does not fall back to the
   * applied part in between.
   */
  | {
      readonly status: 'pending';
      readonly previous: PreviewAnswer | null;
      /** Completed equilibria of a manually started study and elapsed wall time in ms. */
      readonly optimization?: {
        readonly history: readonly Revived<OptimizationProgress>[];
        readonly stage: OptimizationStage | null;
        /** Only the current fitting attempt is retained. */
        readonly net: Revived<OptimizationNet> | null;
        readonly elapsed: number;
        /** The elements of the last density step by size, from the largest. */
        readonly elements: readonly Revived<ElementSizeView>[] | null;
        /** Only the latest surface is held, never one per step. */
        readonly mesh: Revived<RegionMeshView> | null;
      };
    }
  | PreviewAnswer;

/** An object picked for a draft without saying which part it plays: a base plane, the origin, or an object by name. */
export type DraftPick = Revived<PlanePick>;

/**
 * The objects picked for a draft in any order, and what the kernel makes of them.
 *
 * Invariant: `offered` answers for exactly `objects`; a change of the objects empties it until the kernel answers.
 */
export interface DraftPicks {
  /** The objects in the order they were picked, each once. */
  readonly objects: readonly DraftPick[];
  /**
   * The parameters the kernel makes of the objects, those meant first in front; empty if it makes none of them, none
   * until it answered.
   */
  readonly offered: readonly Spec[] | null;
}

/** A feature being edited on its page. */
export interface FeatureDraft {
  /**
   * The objects picked for the draft where the kernel makes the parameters of them (see `DraftPicks`); none where the
   * user says which object fills which field, as on most pages.
   */
  readonly picks?: DraftPicks | null;
  /** The feature edited, or none for a new feature. */
  readonly target: NameId | null;
  /** The parameters as the page shows them. */
  readonly spec: Spec;
  /**
   * The selection fields of the page that wait for an object: the user chose to fill them, but the parameters cannot
   * hold that choice before an object is picked (e.g. an end of an extrusion up to a vertex not picked yet). While a
   * field is awaited, the draft is neither previewed nor applied.
   */
  readonly awaiting: readonly string[];
  /** Whether the feature module can preview these parameters, independent of the chosen display mode. */
  readonly previewable: boolean;
  readonly previewMode: PreviewMode;
  /**
   * Whether the 3D view shows the input of the feature for a moment in place of the preview, which stays: while the user
   * holds the button that compares them. Absent for no.
   */
  readonly compared?: boolean;
  /** The visible original input used for drawing and picking; Main until the kernel supplies Base. */
  readonly reference: ViewKind;
  readonly preview: PreviewState;
  /**
   * The parameters of the last preview the kernel showed, none before the first: a change the kernel decides (see
   * `tryDraft` of the store) returns to them when the kernel refuses it.
   */
  readonly accepted: Spec | null;
  /**
   * The expressions of numbers of the parameters, one per number: the texts the user typed that are more than a plain
   * number, and the expressions the edited feature follows. The kernel sets each number to the value of its expression
   * with the preview and the edit, which take precedence over the value in `spec`.
   */
  readonly expressions: readonly Revived<DriverView>[];
}

/**
 * Whether the parameters of `draft` are what its page shows, so that they can be previewed and applied: it awaits no
 * field, and the kernel made them of the picked objects, if any are picked.
 *
 * # Preconditions
 * None.
 */
export function isDecided(draft: FeatureDraft): boolean {
  const { awaiting, picks } = draft;
  const made = !picks || picks.objects.length === 0 || (picks.offered !== null && picks.offered.length > 0);
  return awaiting.length === 0 && made;
}

/**
 * The mode of the application. In `sketch` and `subd` the store holds the open sketch (`AppState.sketch`) or the open
 * cage (`AppState.subd`) that the mode edits; in `assembly` a page of the assembly is open (see `AssemblyPage`), and
 * `steps` counts the steps of the history made for it and on it, which its Cancel takes back.
 */
export type Mode =
  | { readonly kind: 'model' }
  | { readonly kind: 'sketch'; readonly feature: NameId }
  | { readonly kind: 'subd'; readonly feature: NameId; readonly thickness?: true }
  | { readonly kind: 'editFeature'; readonly draft: FeatureDraft }
  | { readonly kind: 'assembly'; readonly page: AssemblyPage; readonly steps: number };

/** The mode at the start and after leaving a sketch or a page. */
export const MODEL_MODE: Mode = { kind: 'model' };

/** A successful preview of exactly the current parameters, available to confirm. */
export function solvedDraft(draft: FeatureDraft): boolean {
  return (
    draft.preview.status === 'shown' && draft.preview.feature?.status.type === 'ok' && draft.accepted === draft.spec
  );
}
