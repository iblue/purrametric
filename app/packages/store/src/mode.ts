// What the user is doing: looking at the model, editing a sketch, or editing a feature's parameters on its page.
import type { FeatureSpec, FeatureView, NameId, RequestError, Revived } from '@purrametric/protocol';

/** The parameters of a feature as the store holds them: deeply readonly, as received from the kernel. */
export type Spec = Revived<FeatureSpec>;

/** The state of the preview of a draft. */
export type PreviewState =
  /** No preview is shown (the draft is incomplete, or the feature kind has none). */
  | { readonly status: 'none' }
  /** A preview is requested. */
  | { readonly status: 'pending' }
  /** The kernel previewed the draft; `feature` is the previewed feature with its status, if the part lists it. */
  | { readonly status: 'shown'; readonly feature: Revived<FeatureView> | null }
  /** The kernel refused the preview as a whole, e.g. as unsupported. */
  | { readonly status: 'refused'; readonly error: Revived<RequestError> };

/** A feature being edited on its page. */
export interface FeatureDraft {
  /** The feature edited, or none for a new feature. */
  readonly target: NameId | null;
  /** Where a new feature is inserted: the rollback marker when the page opened. */
  readonly insertAt: number;
  /** The parameters as the page shows them. */
  readonly spec: Spec;
  readonly preview: PreviewState;
}

/** The mode of the application. */
export type Mode =
  | { readonly kind: 'model' }
  | { readonly kind: 'sketch'; readonly feature: NameId }
  | { readonly kind: 'editFeature'; readonly draft: FeatureDraft };

/** The mode at the start and after leaving a sketch or a page. */
export const MODEL_MODE: Mode = { kind: 'model' };
