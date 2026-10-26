// The public interface of the viewer: what the UI may ask of the 3D view. The viewer draws the model views the kernel
// sends, picks objects under the pointer and draws overlays (sketches, previews, markers); it knows nothing of React,
// the store or the kernel's requests.
import type { FrameView, ModelView, NameId, Revived, ViewKind } from '@purrametric/protocol';

/** A point or direction in world coordinates, millimetres. */
export type Vec3 = readonly [number, number, number];

/** A position on the canvas in CSS pixels, origin top left. */
export interface ScreenPoint {
  readonly x: number;
  readonly y: number;
}

/** The kinds of objects the viewer can pick. */
export type PickKind = 'face' | 'edge' | 'vertex' | 'region' | 'sketchCurve';

/** What lies under the pointer. */
export interface PickHit {
  readonly kind: PickKind;
  /** The object's name. For a sketch curve, the entity's name. */
  readonly name: NameId;
  /** The point hit, in world coordinates. */
  readonly point: Vec3;
}

/** The standard directions of view. */
export type StandardView = 'front' | 'back' | 'top' | 'bottom' | 'left' | 'right' | 'isometric';

/** How an object is emphasized. */
export type Emphasis = 'hover' | 'selected' | 'error';

/** Objects to emphasize, by name. */
export interface EmphasisSet {
  readonly emphasis: Emphasis;
  readonly names: readonly NameId[];
}

/** How the views of the different kinds are shown together. */
export interface ViewVisibility {
  /** The view drawn shaded and pickable. */
  readonly active: ViewKind;
  /** A view drawn as a translucent ghost behind the active one (e.g. the base of an open feature), or none. */
  readonly ghost: ViewKind | null;
}

/** Draws into the overlay, called on every frame the viewer renders. */
export type OverlayPainter = (overlay: OverlayContext) => void;

/** Drawing in world coordinates on the 2D overlay above the model. */
export interface OverlayContext {
  /** The canvas's 2D context, in CSS pixels. */
  readonly context: CanvasRenderingContext2D;
  /** The screen position of a world point, or none if it lies behind the camera. */
  project(point: Vec3): ScreenPoint | null;
}

/** The 3D view. One instance per canvas. */
export interface Viewer {
  /** Applies a change of the model view of one kind. */
  applyModelView(view: Revived<ModelView>): void;
  /** Chooses which views are shown. */
  setVisibility(visibility: ViewVisibility): void;
  /** Replaces the emphasized objects. Objects of earlier calls lose their emphasis. */
  setEmphasis(sets: readonly EmphasisSet[]): void;
  /** Restricts picking to the given kinds; an empty list turns picking off. */
  setPickable(kinds: readonly PickKind[]): void;
  /** The pickable object under a screen position, nearest to the camera, or none. */
  pick(at: ScreenPoint): PickHit | null;
  /** The point where the ray through a screen position meets the plane z = 0 of a frame, or none if it is parallel. */
  pointOnPlane(at: ScreenPoint, frame: FrameView): Vec3 | null;
  /** Adds a painter for the overlay; returns the function that removes it. */
  addOverlay(painter: OverlayPainter): () => void;
  /** Turns the camera to look along a standard direction and fits the model. */
  showStandardView(view: StandardView): void;
  /** Turns the camera to look straight at the plane of a frame, from the side of its normal. */
  lookAt(frame: FrameView): void;
  /** Fits the camera to the visible model. */
  fit(): void;
  /** Orbits, pans and zooms with pointer and wheel input on the canvas, until disposed. */
  enableNavigation(): void;
  /** Adapts to a changed canvas size. */
  resize(): void;
  /** Requests a new frame, e.g. after an overlay painter's data changed. */
  requestRender(): void;
  /** Releases the GPU resources and event listeners. */
  dispose(): void;
}

/** The canvases a viewer draws on. */
export interface ViewerCanvases {
  /** The WebGL2 canvas for the model. */
  readonly model: HTMLCanvasElement;
  /** The 2D canvas above it for overlays. */
  readonly overlay: HTMLCanvasElement;
}
