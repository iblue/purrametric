// The client side of the kernel: one request at a time, a queue behind it, replace tags so that a newer preview
// supersedes one still waiting, cancelling, the request log, the handshake, and the recovery of the part after the
// kernel's session died.
//
// Recovery: after every request that changed the document the session holds, a part or an assembly, or the sketch or
// the cage open in it, the client asks the kernel for it in its file format (`savePart`, or `saveAssembly` for an
// assembly) and keeps the content, in memory and in an `AutosaveStorage`, together with the application's label of the
// document (e.g. the name the user gave it), so that a label read back is always that of its content. A document the
// user opens or starts is kept from its reply on, before its first autosave. A new session opens the kept document, by
// the format of its content: the first one when the application starts, and every later one. In this module "the part"
// is the document the session holds, whichever kind it is. When the session dies (a panic of the kernel, a cancelled
// request that ended it, or a kernel that no longer knows the session), the client starts a new session, opens the kept
// part in it and tells its listener first that the old session is gone: names (`NameId`s) and views of the old session
// are invalid, and the new session sends them again. A kept part that does not open (e.g. written by another version of
// the kernel) gives way to an empty part, but stays kept until the part changes, so that a developer can still take it
// from the storage.
//
// No loop of restarts: a request that ended a session is never sent again on its own. What the application sends without
// the user doing anything (e.g. the preview of the page that opens again with the part) is the same in every session, so
// the client withholds the kind of request a session ended on until the user acts (`acted`), and after
// `LOSSES_BEFORE_SILENCE` sessions lost without that everything but what brings back what was open (`RETURNING`). The
// client's own requests are not repeated either: the kept part that killed the kernel is opened with coarser meshes,
// then not at all (`Opening`), and a font that killed it is left out.
import {
  type AssemblyRequest,
  type BasePlaneView,
  decodeEnvelope,
  EnvelopeError,
  type MeshQualityView,
  type NameNode,
  type PartView,
  PROTOCOL_VERSION,
  type Reply,
  type ReplyBody,
  type RequestBody,
  type RequestError,
  type Revived,
} from '@purrametric/protocol';

import type { AutosaveStorage } from './autosave';
import { type Deferred, deferred } from './deferred';
import type { ExchangeTimes } from './exchange-times';
import { RequestLog, type RequestLogEntry, type RequestPurpose, type RequestStatus } from './request-log';
import { isCancellable, type Transport, TransportError } from './transport';

/** The replace tag of the client's own `savePart` requests: a newer autosave supersedes one still waiting. */
export const AUTOSAVE_TAG = 'autosave';

/** How a request ended. */
export type RequestOutcome =
  /** The kernel carried it out. */
  | { readonly kind: 'ok'; readonly body: Revived<ReplyBody> }
  /** The kernel refused it as a whole; nothing changed. */
  | { readonly kind: 'failed'; readonly error: Revived<RequestError> }
  /** A newer request with the same replace tag took its place before it was sent. */
  | { readonly kind: 'superseded' }
  /**
   * It was cancelled: stopped while it ran (by the kernel in place, or with the session), given up while it ran
   * because it only computes what is shown (`cancel`, `giveUp`), or dropped while it waited because the session ended
   * with the running one.
   */
  | { readonly kind: 'cancelled' }
  /** The kernel's session died before it was answered; the client restores the part in a new session. */
  | { readonly kind: 'lost' }
  /**
   * It was not sent: a session ended on a request of its kind, or too many sessions ended, and the user did nothing
   * since (see `KernelClient.acted`).
   */
  | { readonly kind: 'withheld' }
  /** No kernel can answer: none reachable, an incompatible one, or a reply that broke the protocol. */
  | { readonly kind: 'unavailable' };

/** What the client is busy with: the request that runs, or the first that waits behind one given up (`cancel`). */
export interface BusyState {
  readonly type: RequestBody['type'];
  /** When it was sent, or queued behind the one given up, in milliseconds of the client's clock. */
  readonly since: number;
  /** Whether `cancel` can stop it: the transport can, and it is a request of the user. */
  readonly cancellable: boolean;
}

/** Why a session ended. */
export type SessionLossCause =
  /** The kernel died (a panic). */
  | 'crashed'
  /** A cancelled request ended it. */
  | 'cancelled'
  /** The kernel no longer knows it, e.g. because the native kernel restarted. */
  | 'expired'
  /** The kernel could not be reached for a while, so that a reply got lost (see `KernelClient.reconnect`). */
  | 'disconnected';

/** What the client reports to its listener, in the order it happens. */
export type ClientEvent =
  /** Name nodes the session has not sent before; every reply's nodes, before the reply is delivered. */
  | { readonly type: 'names'; readonly nodes: readonly Revived<NameNode>[] }
  /** A request started or waits behind one given up, or nothing is waited for any more (`busy` null). */
  | { readonly type: 'busy'; readonly busy: BusyState | null }
  /** A session answered the handshake. */
  | { readonly type: 'connected'; readonly build: string; readonly basePlanes: readonly Revived<BasePlaneView>[] }
  /** The kernel speaks another version of the protocol; the client refuses every request. */
  | { readonly type: 'incompatible'; readonly kernelVersion: number }
  /** The kernel could not be reached. */
  | { readonly type: 'unreachable'; readonly detail: string }
  /**
   * The session died; every `NameId` and view of it is invalid. The client restores the part next. `endedOn` is the kind
   * of the request the session ended on, as far as the client knows: the one that got no answer, or none where the
   * session ended by itself.
   */
  | { readonly type: 'sessionLost'; readonly cause: SessionLossCause; readonly endedOn: RequestBody['type'] | null }
  /**
   * `cancel` ended the running request, which resolved `cancelled`: the kernel stopped it, or the client gave it up
   * because it only computes what is shown. The session lives on, unchanged by it, and the waiting requests run on.
   */
  | { readonly type: 'stopped' }
  /**
   * The session holds the kept part: the reply of opening it (`openPart`, or `assembly` opening an assembly), or of a
   * new part (`newPart`) if nothing was kept or the kept part did not open. `unopened` is the kept part that did not
   * open (the kernel refused it or died on it), or none. `label` is the application's label of the part the session
   * holds now: that of the kept part if it opened, none for an empty part. `quality` is the quality of the meshes the
   * views of the reply were asked at: that of the views, or the kernel's default (none) where the kernel died on it.
   */
  | {
      readonly type: 'restored';
      readonly request: 'openPart' | 'newPart' | 'assembly';
      readonly body: Revived<ReplyBody>;
      readonly unopened: string | null;
      readonly label: string | null;
      readonly quality: Revived<MeshQualityView> | null;
    }
  /** The request log changed. */
  | { readonly type: 'log'; readonly entries: readonly RequestLogEntry[] };

/** Receives the client's events. */
export type ClientListener = (event: ClientEvent) => void;

/** A request in the queue or running. Invariant: `settled` is set exactly when `done` was resolved or rejected. */
interface Job {
  readonly id: number;
  readonly body: Revived<RequestBody>;
  readonly tag: string | null;
  readonly purpose: RequestPurpose;
  /** The label of the part a request that replaces the part makes (see `RequestOptions.label`). */
  readonly label: string | null;
  readonly done: Deferred<RequestOutcome>;
  settled: boolean;
}

/**
 * What a request is for, which decides whether `cancel` drops it while it waits:
 *
 * - `display`: it only computes what a view or a panel shows (a preview, the views at another quality, the input of a
 *   feature page, an answer of an evaluation or a query). It leaves what the session holds as the UI knows it, and
 *   whoever sent it keeps showing what it showed when it resolves `cancelled`. A newer one of its kind would replace it
 *   anyway.
 * - `command`: it changes what the session holds (the part, the open sketch or cage, the preview shown, the fonts, the
 *   numbering of names), or it makes what the user asked for (a file, a bug report). Dropping it would leave the
 *   session out of step with the UI, or the user without what they asked for.
 */
export type RequestRole = 'display' | 'command';

/** The role of every request; a new kind of request is assigned one here before it compiles. */
export const REQUEST_ROLES: Readonly<Record<RequestBody['type'], RequestRole>> = {
  preview: 'display',
  advanceOptimization: 'display',
  optimizationMap: 'display',
  optimizationGuides: 'display',
  featureInput: 'display',
  refresh: 'display',
  previewSketch: 'display',
  previewSubd: 'display',
  inspect: 'display',
  measure: 'display',
  massProperties: 'display',
  curvatureAt: 'display',
  xray: 'display',
  curvatureMap: 'display',
  normalMap: 'display',
  comb: 'display',
  continuity: 'display',
  interference: 'display',
  interferenceRegion: 'display',
  direction: 'display',
  evaluate: 'display',
  evaluateVariables: 'display',
  dimensionCandidates: 'display',
  tangentChain: 'display',
  smoothNeighbours: 'display',
  sketchCopyLosses: 'display',
  planeWays: 'display',
  snapPoints: 'display',
  sketchSurroundings: 'display',
  unwrapStage: 'display',
  subdFrame: 'display',
  lightestFreeform: 'display',
  subdInfluence: 'display',
  selectSubd: 'display',
  checkSubd: 'display',
  hello: 'command',
  addFont: 'command',
  resync: 'command',
  newPart: 'command',
  openPart: 'command',
  savePart: 'command',
  // Some requests of an assembly change it; the kind does not tell them apart.
  assembly: 'command',
  edit: 'command',
  undo: 'command',
  redo: 'command',
  endPreview: 'command',
  openSketch: 'command',
  editSketch: 'command',
  undoSketch: 'command',
  redoSketch: 'command',
  finishSketch: 'command',
  cancelSketch: 'command',
  // A drag moves the open sketch, and `endDrag` makes a step of the history of what it moved to.
  dragSketch: 'command',
  dragSketchEntity: 'command',
  endDrag: 'command',
  endSketchPreview: 'command',
  openSubd: 'command',
  editSubd: 'command',
  replaceSubdEdit: 'command',
  undoSubd: 'command',
  redoSubd: 'command',
  finishSubd: 'command',
  cancelSubd: 'command',
  endSubdPreview: 'command',
  removeSubdMatch: 'command',
  exportStep: 'command',
  exportStl: 'command',
  exportSubdMesh: 'command',
  captureBug: 'command',
};

/**
 * The requests whose successful reply carries the changed part. A preview's reply carries a part as well, which shows
 * the draft and is not applied.
 */
const PART_CHANGES: ReadonlySet<RequestBody['type']> = new Set([
  'newPart',
  'openPart',
  'edit',
  'undo',
  'redo',
  'finishSketch',
  'cancelSketch',
  'finishSubd',
  'cancelSubd',
]);

/**
 * The part a successful reply carries when its request changed the part: the part to apply and to autosave. None for
 * a request that changes no part (e.g. a preview, whose part shows the draft) and for a reply without a part (a sketch
 * or a cage closed without a change).
 *
 * # Preconditions
 * `reply` answers a request of the type `request`.
 */
export function changedPart(request: RequestBody['type'], reply: Revived<ReplyBody>): Revived<PartView> | null {
  if (!PART_CHANGES.has(request)) {
    return null;
  }
  return reply.type === 'part' || reply.type === 'sketchClosed' || reply.type === 'subdClosed' ? reply.part : null;
}

/**
 * The requests that change the open sketch or the open cage, or drop its changes. The kernel writes the part with the
 * open sketch or cage as it is, so that each of them changes what is saved, although the applied part stays as it is.
 */
const OPEN_CHANGES: ReadonlySet<RequestBody['type']> = new Set([
  'editSketch',
  'undoSketch',
  'redoSketch',
  'endDrag',
  'cancelSketch',
  'editSubd',
  'replaceSubdEdit',
  'undoSubd',
  'redoSubd',
  'removeSubdMatch',
  'cancelSubd',
]);

/** The requests of an assembly that change its document; the others write it, count it or change what is shown. */
const ASSEMBLY_CHANGES: ReadonlySet<AssemblyRequest['type']> = new Set([
  'newAssembly',
  'openAssembly',
  'insertComponent',
  'newComponent',
  'makeIndependent',
  'setComponent',
  'deleteComponents',
  'replaceDefinition',
  'moveComponent',
  'addComponentPattern',
  'editComponentPattern',
  'addComponentMirror',
  'editComponentMirror',
  'deleteAssemblyObject',
  'addExplodedView',
  'editExplodeStep',
  'addInContextPlane',
  'updateInContext',
  'updateFromLibrary',
  'addMate',
  'editMate',
  'deleteMates',
  'suppressMate',
  'endDrag',
]);

/**
 * Whether a successful reply changed the document the session holds, which the client then autosaves: a request
 * that changed the part (`changedPart`) or its open sketch or cage, an assembly request that changes the assembly, or
 * an undo or redo answered by the assembly.
 *
 * # Preconditions
 * `reply` answers `request`.
 */
export function changesDocument(request: Revived<RequestBody>, reply: Revived<ReplyBody>): boolean {
  if (changedPart(request.type, reply) !== null || OPEN_CHANGES.has(request.type)) {
    return true;
  }
  if (request.type === 'assembly') {
    return ASSEMBLY_CHANGES.has(request.request.type);
  }
  return (request.type === 'undo' || request.type === 'redo') && reply.type === 'assembly';
}

/** The kinds of documents a session holds, each told by the `format` of its file. */
export type DocumentKind = 'part' | 'assembly';

/** The `format` of an assembly file of the kernel. */
export const ASSEMBLY_FORMAT = 'purrametric-assembly';

/** The `format` of a part or assembly file of the earlier application, which the kernel translates. */
export const EARLIER_FORMAT = 'formwerk-part';

/** The `kind` of a located assembly file of the earlier application; a part file has another. */
const EARLIER_ASSEMBLY_KIND = 'assembly';

/**
 * The kind of the document in a file the kernel opens: an assembly if the `format` of a file of the kernel says so,
 * or the `kind` of a located file of the earlier application (the earlier kernel writes it when it locates the
 * file); else a part. The kernel refuses what is neither when it is opened.
 *
 * # Preconditions
 * None.
 *
 * # Cost
 * Parses the content, O(its length).
 */
export function documentKind(content: string): DocumentKind {
  try {
    const parsed: unknown = JSON.parse(content);
    if (typeof parsed !== 'object' || parsed === null || !('format' in parsed)) {
      return 'part';
    }
    const earlierAssembly =
      parsed.format === EARLIER_FORMAT && 'kind' in parsed && parsed.kind === EARLIER_ASSEMBLY_KIND;
    return parsed.format === ASSEMBLY_FORMAT || earlierAssembly ? 'assembly' : 'part';
  } catch {
    return 'part';
  }
}

/**
 * Whether `content` is a file of the earlier application that its kernel has not located: one without the marker
 * `located` the earlier kernel writes. The kernel translates located files only.
 *
 * # Preconditions
 * None.
 *
 * # Cost
 * Parses the content, O(its length).
 */
export function isUnlocated(content: string): boolean {
  try {
    const parsed: unknown = JSON.parse(content);
    if (typeof parsed !== 'object' || parsed === null || !('format' in parsed) || parsed.format !== EARLIER_FORMAT) {
      return false;
    }
    return !('located' in parsed) || typeof parsed.located !== 'object' || parsed.located === null;
  } catch {
    return false;
  }
}

/**
 * The kind of document a request makes the session hold, if it replaces the document: `openPart` and `newPart` a
 * part, `newAssembly` and `openAssembly` an assembly; none for any other request.
 *
 * # Preconditions
 * None.
 */
export function replacedDocument(body: Revived<RequestBody>): DocumentKind | null {
  if (body.type === 'openPart' || body.type === 'newPart') {
    return 'part';
  }
  if (body.type === 'assembly') {
    return body.request.type === 'newAssembly' || body.request.type === 'openAssembly' ? 'assembly' : null;
  }
  return null;
}

/** The request that opens `content`, a file of the kernel, as the document the session holds. */
function openRequest(content: string, quality: Revived<MeshQualityView> | null): Revived<RequestBody> {
  return documentKind(content) === 'assembly'
    ? { type: 'assembly', request: { type: 'openAssembly', content, quality } }
    : { type: 'openPart', content, quality };
}

/**
 * The content a request that replaces the document opens, none for a new one.
 *
 * # Preconditions
 * `replacedDocument(body)` is not none.
 */
function openedContent(body: Revived<RequestBody>): string | null {
  if (body.type === 'openPart') {
    return body.content;
  }
  return body.type === 'assembly' && body.request.type === 'openAssembly' ? body.request.content : null;
}

/**
 * The quality of the meshes a request of the client that opens the kept part or an empty one asks the views at.
 *
 * # Preconditions
 * `body` is a request `#restore` of the client makes.
 */
function openedQuality(body: Revived<RequestBody>): Revived<MeshQualityView> | null {
  if (body.type === 'openPart' || body.type === 'newPart') {
    return body.quality;
  }
  if (body.type === 'assembly' && body.request.type === 'openAssembly') {
    return body.request.quality;
  }
  throw new Error('the client restores by opening the kept part or a new one');
}

/** What a session is given before the kept part is opened in it. */
interface RestoreSession {
  /** Whether the session is new and begins with the handshake. */
  readonly handshake: boolean;
  /** Whether the session was given no fonts yet. */
  readonly fonts: boolean;
}

/** A font for the texts of the parts. */
export interface FontFile {
  /** The name texts refer to the font by. */
  readonly name: string;
  /** The bytes of its file (TrueType), in Base64. */
  readonly data: string;
}

/**
 * How many sessions may end without the user doing anything before the client sends nothing more on its own but what
 * brings back what was open: the first on the request the user made, the second on something the application asked for
 * after the restart. A third would mean that what the application asks for on its own keeps ending sessions.
 */
const LOSSES_BEFORE_SILENCE = 2;

/**
 * The requests that bring back what was open when a session ended. They are sent however many sessions ended, but as
 * every other one no more once a session ended on one of their kind, so that they can end one session each at most.
 */
const RETURNING: ReadonlySet<RequestBody['type']> = new Set(['resync', 'openSketch', 'openSubd']);

/**
 * How many times in a row the reply to opening the kept part may stay away, with a kernel that answered the handshake
 * before, until the part counts as one the kernel dies on: once can be the network.
 */
const UNANSWERED_OPENINGS = 2;

/**
 * How the kept content is opened the next time a session needs it:
 *
 * - `asked`: with the meshes the views ask for.
 * - `coarse`: with the kernel's default meshes, as the kernel died on finer ones.
 * - `never`: not at all, as the kernel died on it or refused it; an empty part is opened in its place.
 */
type Opening = 'asked' | 'coarse' | 'never';

/** The kind of a request, which the client withholds after a session ended on it; that of an assembly by what it asks. */
function requestKind(body: Revived<RequestBody>): string {
  return body.type === 'assembly' ? `${body.type}/${body.request.type}` : body.type;
}

/** How the requests of a session end that ended for `cause`. */
function lossOutcome(cause: SessionLossCause): { readonly kind: 'cancelled' | 'lost' } {
  return { kind: cause === 'cancelled' ? 'cancelled' : 'lost' };
}

/** Options of a request. */
export interface RequestOptions {
  /** A queued request with the same tag is superseded by this one, which takes its place in the queue. */
  readonly replace?: string;
  /**
   * For a request that replaces the part (see `replacedDocument`): the application's label of the part it makes,
   * which the client keeps with it from its reply on (see `KernelClient.relabel`); none if not given.
   */
  readonly label?: string | null;
}

/**
 * The client of one kernel.
 *
 * Invariants: at most one job runs (`#running`); `#queue` holds the jobs in the order they are sent; a request is
 * numbered once, when it is queued, and the reply must carry its number. A job that was given up is settled and still
 * runs until its reply arrives, as the kernel takes the requests of a session one after the other.
 */
export class KernelClient {
  readonly #transport: Transport;
  readonly #storage: AutosaveStorage | null;
  readonly #listener: ClientListener;
  readonly #now: () => number;
  readonly #restoreQuality: () => Revived<MeshQualityView> | null;
  readonly #fonts: () => readonly FontFile[];
  readonly #log = new RequestLog();
  #queue: Job[] = [];
  #running: Job | null = null;
  #nextId = 1;
  /** Set once a kernel answered the handshake with another protocol version; every request is refused then. */
  #incompatible = false;
  /**
   * The kept part's content: the last autosave, or the part the user opened since; none for a new part not autosaved
   * yet. It may lag behind the session's part by the changes whose autosave is still to come.
   */
  #autosave: string | null;
  /** The application's label of the session's part, stored with the next autosave (see `relabel`). */
  #label: string | null;
  /**
   * Whether the kept content is a part that did not open, so that the session holds an empty part instead: it stays
   * kept until the part changes, and no label of the empty part is stored with it.
   */
  #keptUnopened = false;
  /** The kind of document the session holds, which decides how it is autosaved. */
  #document: DocumentKind = 'part';
  /**
   * Whether the reply of a request that replaces the part got lost: the session then holds the part of before or the
   * other one, and the label and the kind of document kept here belong to the part of before.
   */
  #unsure = false;
  /** Set while the client opens the kept part in a session: what it opens. */
  #restoring: 'autosave' | 'empty' | null = null;
  /** How the kept content is opened next. Invariant: `asked` for a content no session has opened yet (`#keep`). */
  #opening: Opening = 'asked';
  /** How many times in a row opening the kept content got no reply. */
  #unansweredOpenings = 0;
  /** The kinds of the requests a session ended on since the user last did something (see `requestKind`). */
  readonly #withheld = new Set<string>();
  /** How many sessions ended since the user last did something. */
  #losses = 0;
  /** The files (Base64) of the fonts the kernel died on, which no session is given again. */
  readonly #deadlyFonts = new Set<string>();
  /**
   * The last request the kernel could not be reached for, none once the session answered a later one: the kernel may
   * have died on it.
   */
  #unanswered: Job | null = null;
  /** Resolved once the kept part is open in the session or the client gave up; set exactly while `#restoring` is. */
  #restored: Deferred<void> | null = null;

  /**
   * Creates the client. It sends nothing before `connect`. `restoreQuality` tells the quality of the meshes the views
   * are asked at when the client opens the kept part, whenever it does (none for the kernel's default): the views
   * show what the application looks at then, which the client does not know. `fonts` tells the fonts the client gives
   * every session before it opens the kept part, whose texts need them.
   *
   * # Preconditions
   * `now` is monotonic, e.g. `performance.now`.
   */
  constructor(
    transport: Transport,
    storage: AutosaveStorage | null,
    listener: ClientListener,
    now: () => number,
    restoreQuality: () => Revived<MeshQualityView> | null,
    fonts: () => readonly FontFile[],
  ) {
    this.#transport = transport;
    this.#storage = storage;
    this.#listener = listener;
    this.#now = now;
    this.#restoreQuality = restoreQuality;
    this.#fonts = fonts;
    const kept = storage?.load() ?? null;
    this.#autosave = kept?.content ?? null;
    this.#label = kept?.label ?? null;
  }

  /** The part as last saved, in the kernel's file format, or none. */
  get autosave(): string | null {
    return this.#autosave;
  }

  /**
   * The application's label of the session's part: as stored with the kept part until the session opened it, then as
   * last told (`relabel`, `RequestOptions.label`); none for an empty part that replaced a kept part that did not open.
   */
  get label(): string | null {
    return this.#label;
  }

  /**
   * Gives the session's part a new label, e.g. after the user renamed it. The label is stored with the kept content at
   * once if that is the session's part; if nothing is kept yet (a new part), the client asks for an autosave to store
   * it with; next to a kept part that did not open, it is stored with the next autosave. A storage that refuses it
   * keeps its previous part and label, which belong together; the next autosave stores the label again.
   *
   * # Preconditions
   * `connect` was called.
   *
   * # Cost
   * One write of the kept content, O(its size), or one autosave.
   */
  relabel(label: string | null): void {
    this.#label = label;
    if (this.#storage === null || this.#keptUnopened) {
      return;
    }
    if (this.#autosave === null) {
      void this.#enqueue(this.#saveRequest(), AUTOSAVE_TAG, 'autosave', 'back');
      return;
    }
    this.#storage.save({ content: this.#autosave, label });
  }

  /** Whether the transport can stop a running request. */
  get canCancel(): boolean {
    return isCancellable(this.#transport);
  }

  /** The request log, oldest first. */
  get log(): readonly RequestLogEntry[] {
    return this.#log.entries;
  }

  /**
   * Opens a session: the handshake. Resolves with the outcome of `hello`; on success the listener got `connected`.
   *
   * # Preconditions
   * The session holds no part yet; connecting again after `unreachable` retries. Where it holds one, `reconnect` does.
   *
   * # Errors
   * Resolves `unavailable` if the kernel is unreachable or speaks another protocol version (the listener got
   * `unreachable` or `incompatible`).
   */
  connect(): Promise<RequestOutcome> {
    return this.#enqueue({ type: 'hello', version: PROTOCOL_VERSION }, null, 'handshake', 'front');
  }

  /**
   * Gives the session the fonts and opens the kept part in it: the autosaved part, or an empty part if nothing is kept
   * or the kept part does not open. The listener gets `restored` with the reply. Resolves once the session holds the
   * part, or once the client gave up (the listener got `unreachable`).
   *
   * # Preconditions
   * `connect` succeeded, and the client is not opening the kept part already.
   */
  openKept(): Promise<void> {
    if (this.#restoring !== null) {
      throw new Error('the client opens the kept part already');
    }
    this.#blame(this.#unanswered);
    return this.#restore({ handshake: false, fonts: true });
  }

  /**
   * Tells the client that the user did something (a click, a key, a turn of the wheel): what the application sends from
   * now on can be what the user asks for, also where the kernel died on such a request before. Ignored while the client
   * opens the kept part, as nothing the user does then reaches a session.
   *
   * # Preconditions
   * Called for an action of the user only, never for something the application does by itself: this is what bounds the
   * number of restarts.
   */
  acted(): void {
    if (this.#restoring === null) {
      this.#withheld.clear();
      this.#losses = 0;
    }
  }

  /**
   * Withholds the requests of the kind `type` until the user acts, as after a session that ended on one: for what the
   * application remembers of a session of an earlier page (e.g. a draft whose preview ended it).
   *
   * # Preconditions
   * `type` is not `assembly`, whose requests are told apart by what they ask.
   */
  withhold(type: Exclude<RequestBody['type'], 'assembly'>): void {
    this.#withheld.add(type);
  }

  /**
   * Connects again after the kernel could not be reached while a session held a part. A reply that did not arrive
   * leaves the kernel ahead of what the application shows, so the part is opened again in a new session, and the
   * listener gets `sessionLost` and `restored`. Where the kernel still knows the session of before, its part is saved
   * first, so that a change whose reply or autosave got lost is kept; the history of the part ends with the session.
   * Resolves once the session holds the part, or once the client gave up (the listener got `unreachable`).
   *
   * # Preconditions
   * The listener got `restored` and, since then, `unreachable`; the client is not opening the kept part.
   */
  async reconnect(): Promise<void> {
    // A kernel that may have died on writing the part is not asked for it again.
    if (!this.#unsure && this.#unanswered?.purpose !== 'autosave') {
      const saved = await this.#enqueue(this.#saveRequest(), AUTOSAVE_TAG, 'autosave', 'front');
      if (saved.kind === 'unavailable') {
        return;
      }
      if (saved.kind === 'lost') {
        // The kernel did not know the session any more; the client opens the kept part in a new one already.
        await this.#restored?.promise;
        return;
      }
    }
    this.#transport.renewSession();
    await this.#startOver('disconnected', this.#unanswered);
  }

  /**
   * Queues a request and resolves with its outcome. The body may be deeply readonly, so that values received from
   * the kernel (which are readonly) can be sent back without a copy.
   *
   * # Preconditions
   * `connect` was called. Names in the request belong to the current session (the listener has not reported
   * `sessionLost` since they were received). Only a request that replaces the part (see `replacedDocument`) has a
   * `label`.
   *
   * # Errors
   * Every way a request can end is a `RequestOutcome`; `withheld` without being sent where sessions ended and the user
   * did nothing since (see `acted`). Rejects only with an exception thrown while its reply was
   * handled, i.e. by the listener: a bug above the client, which must not pass for an unavailable kernel.
   */
  request(body: Revived<RequestBody>, options: RequestOptions = {}): Promise<RequestOutcome> {
    if (options.label !== undefined && replacedDocument(body) === null) {
      throw new Error(`a ${body.type} request does not replace the part and takes no label`);
    }
    if (this.#incompatible) {
      return Promise.resolve({ kind: 'unavailable' });
    }
    if (this.#withholds(body)) {
      this.#logEntry(this.#nextId++, body.type, options.replace ?? null, 'user', 'withheld');
      this.#emitLog();
      return Promise.resolve({ kind: 'withheld' });
    }
    return this.#enqueue(body, options.replace ?? null, 'user', 'back', options.label ?? null);
  }

  /** Whether a request of the application is not sent before the user acts (see the module comment). */
  #withholds(body: Revived<RequestBody>): boolean {
    const silent = this.#losses >= LOSSES_BEFORE_SILENCE && !RETURNING.has(body.type);
    return silent || this.#withheld.has(requestKind(body));
  }

  /**
   * Ends what the user waits for: stops the running request of the user, which resolves `cancelled`, and drops the
   * waiting requests that only compute what is shown (`REQUEST_ROLES`), which resolve `cancelled` without being sent;
   * the client sends none of those on its own. Where stopping ends the kernel's session (the worker), every other
   * waiting request belonged to it and resolves `cancelled` as well, and the client restores the part. Where the kernel
   * stops the request in place (the native kernel), the session lives on, the waiting commands run on and the listener
   * gets `stopped`:
   *
   * - at once for a running request that only computes what is shown: it is given up, however long its reply takes. A
   *   preview that ended before the stop arrived is the one the session then holds, until the next `preview` or
   *   `endPreview`; the sender keeps showing what it showed.
   * - with the kernel's reply for a command, which decides whether the session changed; one that ends before the stop
   *   arrives resolves as it ends.
   *
   * The client's own requests (the handshake, restoring the part, the autosave) are neither stopped nor dropped: a
   * stopped one would leave the session without the part or the kept part stale.
   *
   * # Errors
   * Returns false if no request of the user runs or the transport cannot cancel; then nothing is dropped.
   *
   * # Cost
   * O(waiting requests).
   */
  cancel(): boolean {
    const running = this.#running;
    if (running?.purpose !== 'user' || !isCancellable(this.#transport)) {
      return false;
    }
    const kept: Job[] = [];
    const dropped: Job[] = [];
    for (const job of this.#queue) {
      (REQUEST_ROLES[job.body.type] === 'display' ? dropped : kept).push(job);
    }
    this.#queue = kept;
    for (const job of dropped) {
      this.#settle(job, { kind: 'cancelled' }, 'cancelled', 'dropped by cancel');
    }
    if (this.#giveUp(running)) {
      this.#listener({ type: 'stopped' });
    } else {
      this.#transport.cancel();
    }
    return true;
  }

  /**
   * Gives up the running request with `tag`, whose answer nobody waits for any more, e.g. the preview of a page that
   * closes: it resolves `cancelled` at once, and the kernel is asked to stop it, so that the next request does not wait
   * for its end. Other than `cancel` it tells the listener no `stopped`, and the waiting requests stay. Returns whether
   * it did: not where another request runs, where the request is a command, or where stopping would end the session.
   *
   * # Cost
   * O(1).
   */
  giveUp(tag: string): boolean {
    const running = this.#running;
    return running?.tag === tag && this.#giveUp(running);
  }

  /**
   * Settles the running job as cancelled before its reply arrives and asks the kernel to stop it, if it is a request of
   * the user that only computes what is shown and the kernel stops it in place. Returns whether the job is given up,
   * also if it was before.
   */
  #giveUp(running: Job): boolean {
    if (
      running.purpose !== 'user' ||
      REQUEST_ROLES[running.body.type] !== 'display' ||
      !isCancellable(this.#transport) ||
      !this.#transport.stopsInPlace
    ) {
      return false;
    }
    if (!running.settled) {
      this.#settle(running, { kind: 'cancelled' }, 'cancelled', 'given up');
      this.#transport.cancel();
    }
    this.#reportWaiting();
    return true;
  }

  /** Tells the listener what is waited for behind a job that was given up: the first waiting one, or nothing. */
  #reportWaiting(): void {
    const first = this.#queue[0];
    this.#listener({ type: 'busy', busy: first === undefined ? null : this.#busyWith(first) });
  }

  /** The state of the client from now on, busy with `job`. */
  #busyWith(job: Job): BusyState {
    return { type: job.body.type, since: this.#now(), cancellable: this.canCancel && job.purpose === 'user' };
  }

  /**
   * Takes the times an exchange had on the network into the log (`observeExchanges`).
   *
   * # Preconditions
   * They are of the clock the client was made with.
   *
   * # Cost
   * O(LOG_LIMIT).
   */
  timed(times: ExchangeTimes): void {
    this.#log.time(times);
    this.#emitLog();
  }

  /**
   * Drops the waiting request with `tag` without sending anything; it resolves `superseded`. A request already sent
   * keeps running: stopping it would destroy the session. Returns whether a waiting request was removed.
   *
   * # Cost
   * O(waiting requests).
   */
  discardPending(tag: string): boolean {
    const index = this.#queue.findIndex((job) => job.tag === tag);
    const job = this.#queue[index];
    if (job === undefined) {
      return false;
    }
    this.#queue.splice(index, 1);
    this.#settle(job, { kind: 'superseded' }, 'superseded', null);
    this.#emitLog();
    if (index === 0 && this.#running?.settled === true) {
      this.#reportWaiting();
    }
    return true;
  }

  /** Puts a job into the queue, superseding a waiting one with the same tag, and runs it if none runs. */
  #enqueue(
    body: Revived<RequestBody>,
    tag: string | null,
    purpose: RequestPurpose,
    where: 'front' | 'back',
    label: string | null = null,
  ): Promise<RequestOutcome> {
    const outcome = this.#insert(body, tag, purpose, where, label);
    void this.#pump();
    return outcome;
  }

  /** Puts a job into the queue as `#enqueue` does, to run with the next `#pump`. */
  #insert(
    body: Revived<RequestBody>,
    tag: string | null,
    purpose: RequestPurpose,
    where: 'front' | 'back',
    label: string | null = null,
  ): Promise<RequestOutcome> {
    const job: Job = {
      id: this.#nextId++,
      body,
      tag,
      purpose,
      label,
      done: deferred<RequestOutcome>(),
      settled: false,
    };
    this.#logEntry(job.id, body.type, tag, purpose, 'queued');
    const replaced = tag === null ? -1 : this.#queue.findIndex((queued) => queued.tag === tag);
    const superseded = this.#queue[replaced];
    if (superseded) {
      this.#queue[replaced] = job;
      this.#settle(superseded, { kind: 'superseded' }, 'superseded', null);
    } else if (where === 'front') {
      this.#queue.unshift(job);
    } else {
      this.#queue.push(job);
    }
    this.#emitLog();
    if (this.#queue[0] === job && this.#running?.settled === true) {
      this.#reportWaiting();
    }
    return job.done.promise;
  }

  /** Adds a request to the log that is queued or withheld now. */
  #logEntry(
    id: number,
    type: RequestBody['type'],
    tag: string | null,
    purpose: RequestPurpose,
    status: 'queued' | 'withheld',
  ): void {
    this.#log.add({
      id,
      type,
      tag,
      purpose,
      status,
      queuedAt: this.#now(),
      sentAt: null,
      doneAt: null,
      network: null,
      requestBytes: null,
      replyBytes: null,
      detail: null,
    });
  }

  /** Runs the next job if none runs. */
  async #pump(): Promise<void> {
    const job = this.#running ? undefined : this.#queue.shift();
    if (!job) {
      return;
    }
    this.#running = job;
    const busy = this.#busyWith(job);
    this.#listener({ type: 'busy', busy });
    const bytes = new TextEncoder().encode(JSON.stringify({ id: job.id, body: job.body }));
    this.#log.update(job.id, { status: 'running', sentAt: busy.since, requestBytes: bytes.length });
    this.#emitLog();
    // Only the exchange and the decoding are guarded: a transport that brings no reply and a reply that breaks the
    // protocol are outcomes of the request. An exception thrown while the reply is handled (by the listener, which
    // runs synchronously) is a bug above the client and must not pass for an unavailable kernel: it rejects the
    // request, or, if the request was settled already, this pump.
    let answer: { readonly reply: Revived<Reply> } | { readonly error: unknown };
    try {
      const envelope = await this.#transport.exchange(bytes);
      this.#log.update(job.id, { replyBytes: envelope.byteLength });
      answer = { reply: decodeEnvelope<Reply>(envelope) };
    } catch (error) {
      answer = { error };
    }
    try {
      if ('reply' in answer) {
        this.#receive(job, answer.reply);
      } else {
        this.#fail(job, answer.error);
      }
    } catch (bug) {
      if (job.settled) {
        throw bug;
      }
      job.settled = true;
      job.done.reject(bug instanceof Error ? bug : new Error(String(bug)));
    } finally {
      this.#next();
    }
  }

  /** Ends the running job and starts the next one, so that the queue keeps running after a bug of the listener. */
  #next(): void {
    this.#running = null;
    if (this.#queue.length === 0) {
      this.#listener({ type: 'busy', busy: null });
    }
    void this.#pump();
  }

  /** Handles the reply of the running job. */
  #receive(job: Job, reply: Revived<Reply>): void {
    if (reply.id !== job.id) {
      this.#unavailable(job, `reply ${reply.id} to request ${job.id}`);
      return;
    }
    if (reply.names.length > 0) {
      this.#listener({ type: 'names', nodes: reply.names });
    }
    if (reply.result.type === 'failed' && reply.result.error.type === 'protocolVersion') {
      this.#refuseVersion(job, reply.result.error.kernel);
      return;
    }
    if (reply.result.type === 'failed' && reply.result.error.type === 'stopped') {
      if (job.purpose !== 'user') {
        throw new Error(`the client stops only requests of the user, not its ${job.purpose} request`);
      }
      if (!job.settled) {
        this.#settle(job, { kind: 'cancelled' }, 'cancelled', 'stopped by the kernel');
        this.#listener({ type: 'stopped' });
      }
      return;
    }
    if (reply.result.type === 'failed' && reply.result.error.type === 'sessionLost') {
      this.#transport.renewSession();
      this.#lose(job, 'expired', 'the kernel does not know the session');
      return;
    }
    if (job.purpose !== 'handshake') {
      // The session lives, so the request that got no reply did not end it. A handshake can be that of a new one.
      this.#unanswered = null;
    }
    if (reply.result.type === 'failed') {
      this.#settle(job, { kind: 'failed', error: reply.result.error }, 'failed', JSON.stringify(reply.result.error));
      if (job.purpose === 'restore') {
        // The kept content does not open (e.g. written by another version of the kernel): the session lives on and
        // opens an empty part instead.
        this.#opening = 'never';
        void this.#restoreNext(job, { handshake: false, fonts: false });
      }
      return;
    }
    const body = reply.result.body;
    if (body.type === 'hello') {
      this.#handshake(job, body.version, body.build, body.basePlanes);
      return;
    }
    if ((body.type === 'partFile' || body.type === 'assemblyFile') && job.purpose === 'autosave') {
      this.#keep(body.content);
      const stored = this.#storage?.save({ content: body.content, label: this.#label }) ?? true;
      this.#settle(job, { kind: 'ok', body }, 'ok', stored ? null : 'storage refused the autosave');
      return;
    }
    const replaced = replacedDocument(job.body);
    if (replaced !== null) {
      this.#document = replaced;
    }
    if (job.purpose !== 'restore' && replaced !== null) {
      // The session holds another part, which is the kept one from now on: a session lost before its first autosave
      // restores it, and a label stored before then is stored with its content.
      this.#keep(openedContent(job.body));
      this.#label = job.label;
    }
    // Opening the kept part changes nothing worth keeping, and an empty part that replaced a kept part that did not
    // open must not overwrite it.
    if (job.purpose !== 'restore' && changesDocument(job.body, body)) {
      void this.#enqueue(this.#saveRequest(), AUTOSAVE_TAG, 'autosave', 'back');
    }
    if (job.purpose === 'restore') {
      if (job.body.type !== 'openPart' && job.body.type !== 'newPart' && job.body.type !== 'assembly') {
        throw new Error('the client restores by opening the kept part or a new one');
      }
      const unopened = this.#restoring === 'empty' ? this.#autosave : null;
      if (this.#restoring === 'empty') {
        this.#label = null;
        this.#keptUnopened = unopened !== null;
      }
      this.#unansweredOpenings = 0;
      this.#endRestore();
      const quality = openedQuality(job.body);
      this.#listener({ type: 'restored', request: job.body.type, body, unopened, label: this.#label, quality });
    }
    this.#settle(job, { kind: 'ok', body }, 'ok', null);
  }

  /** Takes `content` as the kept part's, none for a new part. */
  #keep(content: string | null): void {
    if (content !== this.#autosave) {
      this.#opening = 'asked';
      this.#unansweredOpenings = 0;
    }
    this.#autosave = content;
    this.#keptUnopened = false;
  }

  /** Compares the versions of the handshake. */
  #handshake(job: Job, version: number, build: string, basePlanes: readonly Revived<BasePlaneView>[]): void {
    if (version !== PROTOCOL_VERSION) {
      this.#refuseVersion(job, version);
      return;
    }
    this.#listener({ type: 'connected', build, basePlanes });
    this.#settle(job, { kind: 'ok', body: { type: 'hello', version, build, basePlanes } }, 'ok', null);
  }

  /**
   * Stops talking to a kernel of protocol version `version`: it answered the handshake with that version, or refused
   * the handshake because it speaks it.
   */
  #refuseVersion(job: Job, version: number): void {
    this.#incompatible = true;
    this.#listener({ type: 'incompatible', kernelVersion: version });
    this.#settle(job, { kind: 'unavailable' }, 'unavailable', `kernel speaks version ${version}`);
    this.#dropQueue({ kind: 'unavailable' }, 'unavailable');
    this.#endRestore();
  }

  /**
   * Handles an exchange that brought no reply, or a reply that is no valid envelope.
   *
   * # Errors
   * Rethrows an error that is neither a `TransportError` nor an `EnvelopeError`: a bug of the transport.
   */
  #fail(job: Job, error: unknown): void {
    if (error instanceof TransportError && error.failure !== 'unreachable') {
      this.#lose(job, error.failure === 'cancelled' ? 'cancelled' : 'crashed', error.detail);
      return;
    }
    if (error instanceof TransportError) {
      this.#unanswered = job;
      this.#unsure ||= job.purpose === 'user' && replacedDocument(job.body) !== null;
      this.#listener({ type: 'unreachable', detail: error.detail });
      this.#unavailable(job, error.detail);
      if (job.purpose === 'handshake' || job.purpose === 'restore') {
        this.#dropQueue({ kind: 'unavailable' }, 'unavailable');
        this.#endRestore();
      }
      return;
    }
    if (error instanceof EnvelopeError) {
      // A reply that is no valid envelope breaks the protocol: a bug on one of the two sides, which no request of
      // this client can repair.
      this.#unavailable(job, error.message);
      if (job.purpose === 'restore') {
        this.#endRestore();
      }
      return;
    }
    // A transport rejects only with a `TransportError`: anything else is a bug of the transport.
    throw error;
  }

  /** The session died with the running job, or before it: then it is the job that got no reply that ended it. */
  #lose(job: Job, cause: SessionLossCause, detail: string): void {
    this.#settle(job, lossOutcome(cause), lossOutcome(cause).kind, detail);
    if (cause !== 'expired') {
      void this.#startOver(cause, job);
      return;
    }
    // A session the kernel does not know can have ended by itself, e.g. with a kernel that was started anew. While the
    // client restores the part, or where one ended before without the user doing anything, it is taken for the job's.
    const suspect = this.#restoring !== null || this.#losses > 0 ? job : null;
    void this.#startOver(cause, this.#unanswered ?? suspect);
  }

  /**
   * Restores the part in a new session after the one before ended on `job`, or by itself for none: everything queued
   * belonged to that one.
   */
  #startOver(cause: SessionLossCause, job: Job | null): Promise<void> {
    this.#dropQueue(lossOutcome(cause), lossOutcome(cause).kind);
    this.#unsure = false;
    this.#losses += 1;
    this.#blame(job);
    this.#listener({ type: 'sessionLost', cause, endedOn: job?.body.type ?? null });
    return this.#restoreNext(job, { handshake: true, fonts: true });
  }

  /**
   * Takes `job` as what ended a session, or may have where the kernel could not be reached, so that it is not sent
   * again on its own: a request of the application is withheld, a font left out, and the kept part opened otherwise.
   * Does nothing for none.
   */
  #blame(job: Job | null): void {
    const certain = job !== this.#unanswered;
    this.#unanswered = null;
    if (job === null) {
      return;
    }
    const { body } = job;
    if (body.type === 'addFont') {
      this.#deadlyFonts.add(body.data);
    }
    if (job.purpose === 'user') {
      this.#withheld.add(requestKind(body));
      if (body.type === 'refresh' && this.#opening === 'asked') {
        // The kernel died on the part's meshes as the views ask for them, which opening the part would compute too.
        this.#opening = 'coarse';
      }
    } else if (job.purpose === 'restore') {
      this.#unansweredOpenings += 1;
      if (openedQuality(body) !== null) {
        this.#opening = 'coarse';
      } else if (certain || this.#unansweredOpenings >= UNANSWERED_OPENINGS) {
        this.#opening = 'never';
      }
    }
  }

  /**
   * Opens the kept part after `job` failed or ended the session, or gives up and reports the kernel unreachable where
   * nothing is left to try: `job` opened an empty part, or it was the handshake of the session that was to open the part.
   */
  #restoreNext(job: Job | null, session: RestoreSession): Promise<void> {
    const opensEmpty = this.#restoring === 'empty' || this.#autosave === null;
    const nothingLeft = job?.purpose === 'handshake' || (job?.purpose === 'restore' && opensEmpty);
    // Not restoring, the job is one that got no reply in a session before, which the new one tries once more.
    if (this.#restoring === null || !nothingLeft) {
      return this.#restore(session);
    }
    const restored = this.#restored?.promise ?? Promise.resolve();
    this.#endRestore();
    this.#listener({
      type: 'unreachable',
      detail: job.purpose === 'handshake' ? 'the kernel fails on the handshake' : 'the kernel fails on an empty part',
    });
    return restored;
  }

  /**
   * Opens the kept part in the session as `#opening` says, after the handshake of a new session and after the fonts,
   * which a session is given once: a new one, and the first one before its first part. Resolves once the part is open or
   * the client gave up.
   */
  #restore({ handshake, fonts }: RestoreSession): Promise<void> {
    const restored = (this.#restored ??= deferred<void>());
    const content = this.#opening === 'never' ? null : this.#autosave;
    this.#restoring = this.#opening === 'never' ? 'empty' : 'autosave';
    const quality = this.#opening === 'coarse' ? null : this.#restoreQuality();
    const body: Revived<RequestBody> = content === null ? { type: 'newPart', quality } : openRequest(content, quality);
    // From the last to the first, as each goes to the front.
    void this.#insert(body, null, 'restore', 'front');
    if (fonts) {
      const given = this.#fonts().filter(({ data }) => !this.#deadlyFonts.has(data));
      for (const { name, data } of given.toReversed()) {
        void this.#insert({ type: 'addFont', name, data }, null, 'fonts', 'front');
      }
    }
    if (handshake) {
      void this.#insert({ type: 'hello', version: PROTOCOL_VERSION }, null, 'handshake', 'front');
    }
    void this.#pump();
    return restored.promise;
  }

  /** The request that writes the document the session holds in the kernel's file format. */
  #saveRequest(): Revived<RequestBody> {
    return this.#document === 'assembly'
      ? { type: 'assembly', request: { type: 'saveAssembly' } }
      : { type: 'savePart' };
  }

  /** The kept part is open, or the client gave up opening it. */
  #endRestore(): void {
    this.#restoring = null;
    this.#restored?.resolve();
    this.#restored = null;
  }

  /** Resolves a job that got no usable reply as `unavailable`. */
  #unavailable(job: Job, detail: string): void {
    this.#settle(job, { kind: 'unavailable' }, 'unavailable', detail);
  }

  /** Settles every waiting job with the same outcome. */
  #dropQueue(outcome: RequestOutcome, status: RequestStatus): void {
    const dropped = this.#queue;
    this.#queue = [];
    for (const job of dropped) {
      this.#settle(job, outcome, status, null);
    }
  }

  /** Resolves a job and records how it ended; one that was given up keeps that end, whatever its reply brings. */
  #settle(job: Job, outcome: RequestOutcome, status: RequestStatus, detail: string | null): void {
    if (job.settled) {
      return;
    }
    this.#log.update(job.id, { status, doneAt: this.#now(), detail });
    this.#emitLog();
    job.settled = true;
    job.done.resolve(outcome);
  }

  #emitLog(): void {
    this.#listener({ type: 'log', entries: this.#log.entries });
  }
}
