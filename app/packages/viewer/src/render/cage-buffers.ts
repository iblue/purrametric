// The GPU's copy of a SubD cage and of its surface: the cage's edges as styled line segments, its vertices as dots with
// a ring per tag, its faces as flat shaded triangles, the surface as a pool of meshes, and the states of the cage's
// elements (their emphasis). A change of the cage or of the surface writes only the records it touches.
import type { CageDisplay, CageElementSet, CageEmphasis, Theme } from '../api';
import { CAGE_IMAGE } from '../cage-flags';
import { check, element } from '../bug';
import { EMPHASIS_FADED, EMPHASIS_HOVER, EMPHASIS_NONE, EMPHASIS_SELECTED } from '../emphasis';
import type { Bounds } from '../math/bounds';
import type { CageDelta, CageModel } from '../scene/cage-model';
import type { SurfacePiece } from '../scene/subd-surface';
import { sameValue } from '../same';
import {
  bodyNumber,
  SLOT_BODY_SHIFT,
  SLOT_FLAG_EMPHASIZED_ONLY,
  SLOT_FLAG_SHEET,
  SLOT_STATE_COMPONENTS,
  SLOT_STATE_FLAGS,
  SLOT_STATE_LOOK,
  SLOT_STATE_THREAD,
} from '../scene/view-geometry';
import {
  CAGE_DOT_RECORDS,
  CAGE_SEGMENT_FLOATS,
  FACE_CORNER_FLOATS,
  writeDotRecords,
  writeEdgeRecord,
  writeFaceCorners,
} from './cage-records';
import type { ShadedFaces } from './face-shading';
import { FloatTableTexture, SegmentBuffer, SlotStateTexture } from './gpu-buffers';
import { SOLID_LOOK_ROW } from './looks';
import { VIEW_COLORS } from './palette';
import { THREAD_RECORD_TEXELS } from './shaders/common';
import { POOL_PLAIN_CORNER_FLOATS, TrianglePool } from './triangle-pool';

/** The corners of a triangle. */
const TRIANGLE_CORNERS = 3;

/** The index of the body that the faces of the cage and the pieces of its surface belong to: they are one. */
const CAGE_BODY = 0;

/** The number of the hole of a thread in the state of a slot that lies on none. */
const NO_THREAD = 0;

/** How much the scratch array grows when it is too small, as a factor on its size. */
const SCRATCH_GROWTH = 2;

/** The floats of a position and of a normal. */
const VECTOR_FLOATS = 3;

/** Faces drawn shaded in a frame, with the box around them. */
export interface ShadedSet {
  readonly faces: ShadedFaces;
  readonly bounds: Bounds;
}

/**
 * Calls `visit(first, count)` for every run of consecutive numbers among `indices`, in ascending order.
 *
 * # Cost
 * O(n log n) for n indices; one copy of them.
 */
function forEachRun(indices: Uint32Array, visit: (first: number, count: number) => void): void {
  if (indices.length === 0) {
    return;
  }
  const sorted = indices.toSorted();
  let first = element(sorted, 0);
  let count = 1;
  for (let i = 1; i < sorted.length; i++) {
    const next = element(sorted, i);
    if (next === first + count) {
      count++;
    } else if (next > first + count) {
      visit(first, count);
      first = next;
      count = 1;
    }
  }
  visit(first, count);
}

/**
 * The cage and its surface on the GPU. Invariants: the records match the model last loaded and the changes applied to
 * it, in the colours of the theme set last; the slots of the cage's elements are the vertices `0 … V − 1`, then the edges, then the faces, in the one slot
 * state texture `states`; the pool of the faces holds the faces by their index.
 */
export class CageBuffers {
  /** The slot states of the cage's vertices, edges and faces. */
  readonly states: SlotStateTexture;
  /** One segment per edge. */
  readonly edges: SegmentBuffer;
  /** [`CAGE_DOT_RECORDS`] zero-length segments per vertex. */
  readonly dots: SegmentBuffer;
  /** The triangles of the cage's faces, flat shaded, slotted by face. */
  readonly faces: TrianglePool;
  /** The meshes of the surface, by the id of the caller. */
  readonly surface: TrianglePool;
  private readonly surfaceStates: SlotStateTexture;
  private readonly threads: FloatTableTexture;
  private readonly faceSet: ShadedFaces;
  private readonly surfaceSet: ShadedFaces;
  private model: CageModel | null = null;
  private shownDisplay: CageDisplay = 'both';
  private emphasis: CageEmphasis | null = null;
  /** The emphasis code of every slot that has one, by slot. */
  private codes = new Map<number, number>();
  /** How many of the slots in `codes` are faces. */
  private emphasizedFaces = 0;
  private surfaceBounds: Bounds | null = null;
  private surfaceOpen: boolean | null = null;
  private surfaceDimmed = false;
  /** Whether the one state of the surface was written for the cage's openness and dimming as they are now. */
  private surfaceStateWritten = false;
  private sets: readonly ShadedSet[] = [];
  private scratch = new Float32Array(0);
  private readonly state = new Uint16Array(SLOT_STATE_COMPONENTS);

  constructor(
    gl: WebGL2RenderingContext,
    /** The theme whose colours the records of the edges and dots carry. */
    private theme: Theme,
  ) {
    this.states = new SlotStateTexture(gl);
    this.edges = new SegmentBuffer(gl, 'styled');
    this.dots = new SegmentBuffer(gl, 'styled');
    this.faces = new TrianglePool(gl, true);
    this.surface = new TrianglePool(gl, false);
    this.surfaceStates = new SlotStateTexture(gl);
    this.threads = new FloatTableTexture(gl, THREAD_RECORD_TEXELS);
    this.faceSet = { faces: this.faces, states: this.states, threads: this.threads, faceBodies: 1 };
    this.surfaceSet = { faces: this.surface, states: this.surfaceStates, threads: this.threads, faceBodies: 1 };
  }

  /** What of the cage is shown. */
  get display(): CageDisplay {
    return this.shownDisplay;
  }

  /** Whether a cage is loaded: its lines and dots are drawn. */
  get hasCage(): boolean {
    return this.model !== null;
  }

  /**
   * The faces drawn shaded in a frame: the cage's faces in the display `box`, else the surface; none without them.
   * The same objects until the cage, the surface or the display change.
   */
  get shaded(): readonly ShadedSet[] {
    return this.sets;
  }

  /**
   * Whether some face of the cage is emphasized and the cage's faces are drawn translucent over the surface: in the
   * displays that do not draw them shaded.
   */
  get fillsFaces(): boolean {
    return this.model !== null && this.shownDisplay !== 'box' && this.faces.count > 0 && this.emphasizedFaces > 0;
  }

  /**
   * Loads a cage, replacing the one before; the display and the emphasis stay.
   *
   * # Cost
   * One upload of the segments of the edges, of the dots and of the corners of the faces, and of the states.
   */
  loadCage(model: CageModel): void {
    this.model = model;
    this.uploadLines(model);
    const sizes = new Uint32Array(model.faceCount);
    for (let f = 0; f < model.faceCount; f++) {
      sizes[f] = (element(model.triangleStart, f + 1) - element(model.triangleStart, f)) * TRIANGLE_CORNERS;
    }
    const corners = new Float32Array(model.triangles.length * FACE_CORNER_FLOATS);
    let at = 0;
    for (let f = 0; f < model.faceCount; f++) {
      writeFaceCorners(model, f, this.faceSlot(f), corners, at * FACE_CORNER_FLOATS);
      at += element(sizes, f);
    }
    this.faces.load(sizes, corners);
    this.resolveEmphasis();
    this.rewriteStates();
    this.refreshSurfaceState();
    this.refreshSets();
  }

  /** Writes and uploads the records of all edges and dots of `model`. */
  private uploadLines(model: CageModel): void {
    const colors = VIEW_COLORS[this.theme];
    const vertexCount = model.vertexCount;
    const edges = new Float32Array(model.edgeCount * CAGE_SEGMENT_FLOATS);
    for (let e = 0; e < model.edgeCount; e++) {
      writeEdgeRecord(model, e, vertexCount + e, colors, edges, e * CAGE_SEGMENT_FLOATS);
    }
    this.edges.upload(edges, model.edgeCount);
    const dotFloats = CAGE_DOT_RECORDS * CAGE_SEGMENT_FLOATS;
    const dots = new Float32Array(vertexCount * dotFloats);
    for (let v = 0; v < vertexCount; v++) {
      writeDotRecords(model, v, v, colors, dots, v * dotFloats);
    }
    this.dots.upload(dots, vertexCount * CAGE_DOT_RECORDS);
  }

  /**
   * Gives the edges and dots the colours of `theme`; the theme they have already changes nothing.
   *
   * # Cost
   * One upload of the segments of the edges and one of the dots of the loaded cage, none without a cage.
   */
  setTheme(theme: Theme): void {
    if (theme === this.theme) {
      return;
    }
    this.theme = theme;
    if (this.model !== null) {
      this.uploadLines(this.model);
    }
  }

  /** Removes the cage; the display and the emphasis stay. */
  clearCage(): void {
    this.model = null;
    this.codes = new Map();
    this.edges.upload(new Float32Array(0), 0);
    this.dots.upload(new Float32Array(0), 0);
    this.faces.clear();
    this.rewriteStates();
    this.refreshSurfaceState();
    this.refreshSets();
  }

  /**
   * Writes what a change of the cage touched, after the model applied it.
   *
   * # Preconditions
   * `delta` is what `CageModel.applyChanges` returned for the loaded model, nothing has changed it since.
   *
   * # Cost
   * One upload per run of consecutive vertices and of consecutive edges, one per face, one of the states.
   */
  updateCage(model: CageModel, delta: CageDelta): void {
    check(this.model === model, 'a change of a cage that is not loaded');
    const colors = VIEW_COLORS[this.theme];
    forEachRun(delta.edges, (first, count) => {
      const out = this.scratchOf(count * CAGE_SEGMENT_FLOATS);
      for (let i = 0; i < count; i++) {
        writeEdgeRecord(model, first + i, model.vertexCount + first + i, colors, out, i * CAGE_SEGMENT_FLOATS);
      }
      this.edges.patch(first, out.subarray(0, count * CAGE_SEGMENT_FLOATS));
    });
    const dotFloats = CAGE_DOT_RECORDS * CAGE_SEGMENT_FLOATS;
    forEachRun(delta.vertices, (first, count) => {
      const out = this.scratchOf(count * dotFloats);
      for (let i = 0; i < count; i++) {
        writeDotRecords(model, first + i, first + i, colors, out, i * dotFloats);
      }
      this.dots.patch(first * CAGE_DOT_RECORDS, out.subarray(0, count * dotFloats));
    });
    for (const face of delta.faces) {
      const corners = (element(model.triangleStart, face + 1) - element(model.triangleStart, face)) * TRIANGLE_CORNERS;
      const out = this.scratchOf(corners * FACE_CORNER_FLOATS);
      writeFaceCorners(model, face, this.faceSlot(face), out, 0);
      this.faces.set(face, out, corners);
    }
    for (const face of delta.faceStates) {
      this.setState(this.faceSlot(face));
    }
    this.states.flush();
    this.refreshSurfaceState();
    this.refreshSets();
  }

  /**
   * Chooses what of the cage is shown. In `smooth` the lines and dots show only where they are emphasized.
   *
   * # Cost
   * One upload of the states.
   */
  setDisplay(display: CageDisplay): void {
    if (display === this.shownDisplay) {
      return;
    }
    this.shownDisplay = display;
    this.rewriteStates();
    this.refreshSets();
  }

  /**
   * Emphasizes the elements of a cage, by their ids; ids of no element of the loaded cage are ignored, and the emphasis
   * is kept for a cage loaded later. Returns whether an element of the loaded cage shows another emphasis: an emphasis
   * that gives every element the one it shows writes nothing.
   *
   * # Cost
   * O(c) for the c elements emphasized now or before; when one changed, one upload of the rows of the states they lie
   * in.
   */
  setEmphasis(emphasis: CageEmphasis | null): boolean {
    this.emphasis = emphasis;
    const before = this.codes;
    this.resolveEmphasis();
    if (this.model === null || sameValue<ReadonlyMap<number, number>>(before, this.codes)) {
      return false;
    }
    for (const slot of before.keys()) {
      this.setState(slot);
    }
    for (const slot of this.codes.keys()) {
      this.setState(slot);
    }
    this.states.flush();
    return true;
  }

  /**
   * Replaces the meshes of the surface.
   *
   * # Cost
   * One upload of the corners of every mesh, 72 bytes per triangle.
   */
  loadSurface(pieces: readonly SurfacePiece[], bounds: Bounds | null): void {
    let corners = 0;
    for (const piece of pieces) {
      corners += piece.triangles.length;
    }
    this.surface.clear(corners);
    for (const piece of pieces) {
      this.putPiece(piece);
    }
    this.surfaceBounds = bounds;
    this.refreshSets();
  }

  /**
   * Replaces the meshes of the pieces `changed`, in place where a piece keeps its size, and removes those of
   * `removedIds`.
   *
   * # Preconditions
   * Every removed id is a mesh of the surface.
   *
   * # Cost
   * One upload of the corners of every changed mesh.
   */
  updateSurface(changed: readonly SurfacePiece[], removedIds: readonly number[], bounds: Bounds | null): void {
    for (const id of removedIds) {
      this.surface.remove(id);
    }
    for (const piece of changed) {
      this.putPiece(piece);
    }
    this.surfaceBounds = bounds;
    this.refreshSets();
  }

  /** Removes the surface. */
  clearSurface(): void {
    this.surface.clear();
    this.surfaceBounds = null;
    this.refreshSets();
  }

  /** Releases the GPU resources. */
  dispose(): void {
    this.states.dispose();
    this.surfaceStates.dispose();
    this.threads.dispose();
    this.edges.dispose();
    this.dots.dispose();
    this.faces.dispose();
    this.surface.dispose();
  }

  /** The slot of a face of the loaded cage. */
  private faceSlot(face: number): number {
    const model = this.model;
    check(model !== null, 'no cage loaded');
    return model.vertexCount + model.edgeCount + face;
  }

  /** The scratch array, at least `floats` long; its content is whatever was left. */
  private scratchOf(floats: number): Float32Array {
    if (this.scratch.length < floats) {
      this.scratch = new Float32Array(Math.max(floats, this.scratch.length * SCRATCH_GROWTH));
    }
    return this.scratch;
  }

  /** Writes a piece's corners (position and normal of each) into the pool. */
  private putPiece(piece: SurfacePiece): void {
    const corners = piece.triangles.length;
    const out = this.scratchOf(corners * POOL_PLAIN_CORNER_FLOATS);
    for (let i = 0; i < corners; i++) {
      const point = element(piece.triangles, i) * VECTOR_FLOATS;
      for (let axis = 0; axis < VECTOR_FLOATS; axis++) {
        out[i * POOL_PLAIN_CORNER_FLOATS + axis] = element(piece.positions, point + axis);
        out[i * POOL_PLAIN_CORNER_FLOATS + VECTOR_FLOATS + axis] = element(piece.normals, point + axis);
      }
    }
    this.surface.set(piece.id, out, corners);
  }

  /** The emphasis codes by slot for the loaded cage, from the emphasis given last. */
  private resolveEmphasis(): void {
    const codes = new Map<number, number>();
    const model = this.model;
    const emphasis = this.emphasis;
    if (model !== null && emphasis !== null) {
      // The hovered elements last, so that an element in both shows as hovered.
      this.collect(model, emphasis.selected, EMPHASIS_SELECTED, codes);
      this.collect(model, emphasis.hovered, EMPHASIS_HOVER, codes);
    }
    this.codes = codes;
    const firstFace = model === null ? 0 : model.vertexCount + model.edgeCount;
    this.emphasizedFaces = [...codes.keys()].filter((slot) => slot >= firstFace).length;
  }

  /** Puts `code` into `codes` for the slots of the elements of `set`. */
  private collect(model: CageModel, set: CageElementSet, code: number, codes: Map<number, number>): void {
    for (const id of set.vertices) {
      const vertex = model.indexOf('vertex', id);
      if (vertex !== undefined) {
        codes.set(vertex, code);
      }
    }
    for (const id of set.edges) {
      const edge = model.indexOf('edge', id);
      if (edge !== undefined) {
        codes.set(model.vertexCount + edge, code);
      }
    }
    for (const id of set.faces) {
      const face = model.indexOf('face', id);
      if (face !== undefined) {
        codes.set(model.vertexCount + model.edgeCount + face, code);
      }
    }
  }

  /** Writes the state of a slot of the loaded cage into `target` at `base`. */
  private fillState(target: Uint16Array, base: number, slot: number): void {
    const model = this.model;
    check(model !== null, 'no cage loaded');
    const code = this.codes.get(slot);
    const lines = model.vertexCount + model.edgeCount;
    if (slot < lines) {
      target[base] = code ?? EMPHASIS_NONE;
      target[base + SLOT_STATE_LOOK] = SOLID_LOOK_ROW;
      target[base + SLOT_STATE_THREAD] = NO_THREAD;
      target[base + SLOT_STATE_FLAGS] = this.shownDisplay === 'smooth' ? SLOT_FLAG_EMPHASIZED_ONLY : 0;
      return;
    }
    const image = (element(model.faceFlags, slot - lines) & CAGE_IMAGE) !== 0;
    target[base] = code ?? (image ? EMPHASIS_FADED : EMPHASIS_NONE);
    target[base + SLOT_STATE_LOOK] = SOLID_LOOK_ROW;
    target[base + SLOT_STATE_THREAD] = NO_THREAD;
    target[base + SLOT_STATE_FLAGS] = this.shapeFlags(model.isOpen);
  }

  /** The flags of a face's state: the number of its body, and for an open cage that it is a sheet (no cap). */
  private shapeFlags(open: boolean): number {
    return (bodyNumber(CAGE_BODY) << SLOT_BODY_SHIFT) | (open ? SLOT_FLAG_SHEET : 0);
  }

  /** Sets the state of one slot, to be uploaded by the next flush of the states. */
  private setState(slot: number): void {
    this.fillState(this.state, 0, slot);
    this.states.set(
      slot,
      this.state[0] ?? EMPHASIS_NONE,
      this.state[SLOT_STATE_LOOK] ?? SOLID_LOOK_ROW,
      this.state[SLOT_STATE_THREAD] ?? NO_THREAD,
      this.state[SLOT_STATE_FLAGS] ?? 0,
    );
  }

  /** Writes the states of all slots anew. */
  private rewriteStates(): void {
    const model = this.model;
    const count = model === null ? 0 : model.vertexCount + model.edgeCount + model.faceCount;
    this.states.write(count, (target) => {
      for (let slot = 0; slot < count; slot++) {
        this.fillState(target, slot * SLOT_STATE_COMPONENTS, slot);
      }
    });
  }

  /** Writes the one state of the surface's meshes when the cage has become open or closed or the surface dimmed since. */
  private refreshSurfaceState(): void {
    const open = this.model?.isOpen ?? false;
    if (open === this.surfaceOpen && this.surfaceStateWritten) {
      return;
    }
    this.surfaceOpen = open;
    this.surfaceStateWritten = true;
    this.surfaceStates.write(1, (target) => {
      target[0] = this.surfaceDimmed ? EMPHASIS_FADED : EMPHASIS_NONE;
      target[SLOT_STATE_LOOK] = SOLID_LOOK_ROW;
      target[SLOT_STATE_THREAD] = NO_THREAD;
      target[SLOT_STATE_FLAGS] = this.shapeFlags(open);
    });
  }

  /**
   * Shows the surface faded as the faces of the model are, or at full strength again. Returns whether that changed.
   *
   * # Cost
   * When it changed, one upload of the one state of the surface.
   */
  setSurfaceDimmed(dimmed: boolean): boolean {
    if (dimmed === this.surfaceDimmed) {
      return false;
    }
    this.surfaceDimmed = dimmed;
    this.surfaceStateWritten = false;
    this.refreshSurfaceState();
    return true;
  }

  /** Chooses the shaded sets again, after anything that decides them changed. */
  private refreshSets(): void {
    const sets: ShadedSet[] = [];
    if (this.shownDisplay === 'box') {
      const bounds = this.model?.bounds ?? null;
      if (this.faces.count > 0 && bounds !== null) {
        sets.push({ faces: this.faceSet, bounds });
      }
    } else if (this.surface.count > 0 && this.surfaceBounds !== null) {
      sets.push({ faces: this.surfaceSet, bounds: this.surfaceBounds });
    }
    this.sets = sets;
  }
}
