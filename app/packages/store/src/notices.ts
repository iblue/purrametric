// Messages for the user as data: the store says what happened, the UI chooses the words.
import type { SessionLossCause } from '@purrametric/kernel-client';
import type { ErrorView, NameId, RequestError, Revived, TranslationStopView } from '@purrametric/protocol';

/** What a notice reports. */
export type NoticeMessage =
  /**
   * The kernel refused a request. `unmade` are the constraints the error names that the open sketch does not hold: those
   * the refused batch would have made, which the user finds nowhere; none for a request to anything else.
   */
  | { readonly kind: 'requestFailed'; readonly error: Revived<RequestError>; readonly unmade: readonly NameId[] }
  /** A feature failed in the regeneration after an edit. */
  | { readonly kind: 'featureFailed'; readonly error: Revived<ErrorView> }
  /** The kernel's session ended; the part is restored from the last autosave. */
  | { readonly kind: 'sessionLost'; readonly cause: SessionLossCause }
  /** The page took back the last drag or press of a tool, whose result the kernel could not build. */
  | { readonly kind: 'moveTakenBack'; readonly error: Revived<ErrorView> }
  /** The kernel stopped a request the user cancelled; the part is as it was before the request. */
  | { readonly kind: 'stopped' }
  /** The autosaved part did not open, so the session began with an empty part; the autosave stays until it changes. */
  | { readonly kind: 'autosaveUnopened' }
  /** The kernel cannot be reached. */
  | { readonly kind: 'unreachable' }
  /** A request could not be answered (no kernel, or a broken reply). */
  | { readonly kind: 'unavailable' }
  /** A part or an assembly was opened, from a file or from the library. */
  | { readonly kind: 'opened' }
  /**
   * The translation of a file of the earlier application ended at one of the features of the file, or of a part
   * embedded in it: the document holds what the features before it became, and none of those behind it.
   */
  | { readonly kind: 'translationStopped'; readonly stop: Revived<TranslationStopView> }
  /** The part was stored in the library under `name`. */
  | { readonly kind: 'stored'; readonly name: string }
  /** The STL file `file` was written with `triangles` triangles, at most `deviation` mm from the model. */
  | { readonly kind: 'stlWritten'; readonly file: string; readonly triangles: number; readonly deviation: number }
  /** The library of parts could not be read or written, e.g. because the browser's storage is full or disabled. */
  | { readonly kind: 'libraryFailed'; readonly operation: 'read' | 'write' }
  /** What was to be opened is neither a part nor an assembly, or not in a form the kernel reads. */
  | { readonly kind: 'notOpened' }
  /** The file the user chose could not be read. */
  | { readonly kind: 'fileUnreadable' }
  /** The file `file` could not be written where the user chose to save it. */
  | { readonly kind: 'fileUnwritable'; readonly file: string }
  /**
   * A file of the earlier application was not located, so it does not open: the earlier kernel does not take the
   * file (`refused`), or that kernel could not be loaded or stopped while it worked (`failed`). `detail` is the reason
   * as the earlier kernel or the browser gives it, a text for developers.
   */
  | { readonly kind: 'notLocated'; readonly cause: 'refused' | 'failed'; readonly detail: string }
  /** The font file the user chose is larger than the kernel takes. */
  | { readonly kind: 'fontTooLarge' }
  /** A font the user loaded could not be kept beyond this session. */
  | { readonly kind: 'fontNotKept' };

/** A message for the user. */
export interface Notice {
  /** Unique within the store's lifetime. */
  readonly id: number;
  readonly level: 'error' | 'info';
  readonly message: NoticeMessage;
}
