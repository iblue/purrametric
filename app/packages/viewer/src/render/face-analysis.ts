// The face analyses (zebra stripes, contour lines, the sides of the faces, draft analysis, curvature maps, strain
// tint): the drawing of the faces in an analysis with the variant of its kind, compiled when the analysis is first
// shown.
import type { FaceAnalysis, Vec3, ZebraAnalysis } from '../api';
import { check } from '../bug';
import type { CameraBasis } from '../camera/camera';
import { cameraBasis, pixelSize } from '../camera/camera';
import { rotationBlock } from '../math/mat4';
import { length, scale, X_AXIS, ZERO } from '../math/vec3';
import type { OverlapTextures, OverlapUniforms } from './face-overlap';
import { bindOverlap, OVERLAP_UNIFORMS, unbindOverlap } from './face-overlap';
import type { FaceBuffers, ShadingView } from './face-shading';
import { FACE_OFFSET_FACTOR, FACE_OFFSET_UNITS } from './shaders/surface';
import type { Program, ProgramCache } from './gl/program';
import { ProgramVariants } from './gl/program';
import { bindTexture } from './gl/resources';
import type { CornerValueBuffer } from './gpu-buffers';
import {
  ANALYSIS_TINT_WEIGHT,
  CAP_COLOR,
  DRAFT_NEEDED,
  DRAFT_NEGATIVE,
  DRAFT_POSITIVE,
  FACE_TINT,
  PATTERN_TINT_WEIGHT,
} from './palette';
import { contourMeasures } from './contours';
import { CURVATURE_QUANTITIES } from './curvature';
import type { AnalysisKind } from './shaders/analysis';
import { analysisFragment, analysisVertex, hasCornerValues } from './shaders/analysis';
import { STRAIN_QUANTITIES } from './strain';
import { UNIT_LOOKS, UNIT_SLOT_STATES, unbindTextures } from './texture-units';

/** A direction of an analysis as a unit vector. */
function unit(direction: Vec3): Vec3 {
  const l = length(direction);
  check(Number.isFinite(l) && l > 0, 'a direction of an analysis needs a length');
  return scale(direction, 1 / l);
}

/**
 * An analysis with its directions of unit length.
 *
 * # Preconditions
 * The light of zebra stripes, the axis of contour lines and the pull of a draft analysis are finite and not zero; the
 * distance and the width of contour lines are finite and positive.
 *
 * # Errors
 * Throws `ViewerBug` otherwise.
 */
export function normalizedAnalysis(analysis: FaceAnalysis): FaceAnalysis {
  switch (analysis.kind) {
    case 'zebra':
      return { ...analysis, light: unit(analysis.light) };
    case 'draft':
      return { ...analysis, pull: unit(analysis.pull) };
    case 'contours':
      check(Number.isFinite(analysis.distance) && analysis.distance > 0, 'contour lines need a distance');
      check(Number.isFinite(analysis.width) && analysis.width > 0, 'contour lines need a width');
      return analysis.axis === 'view' ? analysis : { ...analysis, axis: unit(analysis.axis) };
    case 'sides':
    case 'curvature':
    case 'strain':
      return analysis;
  }
}

/**
 * How far the axis of the room of stripes that stands in the world leans from the world's z towards its y, in radians:
 * about 25°. Seen along its axis, the room shows rings instead of stripes; leaning, it does so in none of the standard
 * views on a face across an axis of the world.
 */
const ROOM_LEAN = 0.43;

/** The axis of the stripes of the room that stands in the world. */
const ROOM_AXIS: Vec3 = [0, Math.sin(ROOM_LEAN), Math.cos(ROOM_LEAN)];

/**
 * The unit axis of the stripes of a zebra in world coordinates (a stripe holds the directions of about the same angle
 * to it), seen by a camera with the axes `basis`: that of the room in the world, that of the room of the viewer, or the
 * light of isophotes. A turned room has its axis a quarter to the right.
 *
 * # Preconditions
 * The light has unit length (see [`normalizedAnalysis`]).
 */
export function stripeAxis(analysis: ZebraAnalysis, basis: CameraBasis): Vec3 {
  switch (analysis.mode) {
    case 'world':
      return analysis.turned ? X_AXIS : ROOM_AXIS;
    case 'view':
      return analysis.turned ? basis.right : basis.up;
    case 'isophote':
      return analysis.light;
  }
}

/** How much of the colour of emphasis a face shows in an analysis of a kind. */
function tintWeight(kind: FaceAnalysis['kind']): number {
  return kind === 'zebra' || kind === 'contours' || kind === 'sides' ? PATTERN_TINT_WEIGHT : ANALYSIS_TINT_WEIGHT;
}

/**
 * The analysis `next`, with the values of `previous` where both are analyses of the same kind with values (curvature map
 * or strain tint) whose values are the same arrays by face: so that an analysis the UI builds anew around the same
 * values (e.g. on every change of the hover) keeps the values the viewer expanded and uploaded for it, which it
 * compares by identity. Any other analysis is `next` itself.
 *
 * # Cost
 * O(f) for the f faces with values.
 */
export function keepingValues(previous: FaceAnalysis | null, next: FaceAnalysis): FaceAnalysis {
  if (
    (previous?.kind !== 'curvature' && previous?.kind !== 'strain') ||
    previous.kind !== next.kind ||
    !('values' in next) ||
    previous.values === next.values
  ) {
    return next;
  }
  const before = previous.values;
  if (before.size !== next.values.size) {
    return next;
  }
  for (const [face, values] of next.values) {
    if (before.get(face) !== values) {
      return next;
    }
  }
  return { ...next, values: before };
}

export type AnalysisUniforms =
  | 'uViewProjection'
  | 'uSlotStates'
  | 'uTint'
  | 'uTintWeight'
  | 'uViewRotation'
  | 'uOpacity'
  | 'uSection'
  | 'uCapColor'
  | 'uStripeAxis'
  | 'uMirrored'
  | 'uStripes'
  | 'uDarkShare'
  | 'uLooks'
  | 'uAxis'
  | 'uDistance'
  | 'uOffset'
  | 'uStrongEvery'
  | 'uLineWidth'
  | 'uPixel'
  | 'uLeastRise'
  | 'uInkChosen'
  | 'uInk'
  | 'uBanded'
  | 'uHeights'
  | 'uPull'
  | 'uDraftSine'
  | 'uPositive'
  | 'uNegative'
  | 'uNeeded'
  | 'uQuantity'
  | 'uRange'
  | 'uBands'
  | 'uLargest'
  | OverlapUniforms;

const ANALYSIS_UNIFORMS: readonly AnalysisUniforms[] = [
  'uViewProjection',
  'uSlotStates',
  'uTint',
  'uTintWeight',
  'uViewRotation',
  'uOpacity',
  'uSection',
  'uCapColor',
  'uStripeAxis',
  'uMirrored',
  'uStripes',
  'uDarkShare',
  'uLooks',
  'uAxis',
  'uDistance',
  'uOffset',
  'uStrongEvery',
  'uLineWidth',
  'uPixel',
  'uLeastRise',
  'uInkChosen',
  'uInk',
  'uBanded',
  'uHeights',
  'uPull',
  'uDraftSine',
  'uPositive',
  'uNegative',
  'uNeeded',
  'uQuantity',
  'uRange',
  'uBands',
  'uLargest',
  ...OVERLAP_UNIFORMS,
];

/** The kinds of analyses, for the check of a variant's key. */
const ANALYSIS_KINDS: readonly AnalysisKind[] = ['zebra', 'contours', 'sides', 'draft', 'curvature', 'strain'];

/**
 * The faces drawn in an analysis: their buffers, the look table their slot states refer to and, for a curvature map or
 * a strain tint, their values per corner; none for faces without them, which an analysis that needs them cannot draw.
 */
export interface AnalysedFaces {
  readonly buffers: FaceBuffers;
  readonly looks: WebGLTexture;
  readonly values: CornerValueBuffer | null;
}

/** The shading of the faces in analyses: a variant per kind, requested when an analysis of the kind is first shown. */
export class FaceAnalysisShading {
  private readonly variants: ProgramVariants<AnalysisUniforms>;
  private readonly tints = new Float32Array(FACE_TINT.flat());

  constructor(
    private readonly gl: WebGL2RenderingContext,
    programs: ProgramCache,
  ) {
    this.variants = new ProgramVariants(programs, (key) => {
      const kind = ANALYSIS_KINDS.find((candidate) => candidate === key);
      check(kind !== undefined, `no analysis ${key}`);
      return { vertex: analysisVertex(kind), fragment: analysisFragment(kind), uniforms: ANALYSIS_UNIFORMS };
    });
  }

  /** The variant of an analysis, requested now if it was not; none while it is being compiled. */
  program(analysis: FaceAnalysis): Program<AnalysisUniforms> | null {
    return this.variants.variant(analysis.kind);
  }

  /**
   * Draws faces in an analysis with its variant `p` (see [`FaceAnalysisShading.program`]) at an opacity, pushed back
   * as the shaded faces are, so that their edges stay on top. With `overlap` (see `FaceShading.findOverlap`), faces of
   * different bodies that lie on each other are shown in stripes of both; with none, as the depth test leaves them.
   *
   * # Preconditions
   * The analysis is normalized (see [`normalizedAnalysis`]); for a curvature map, `faces.values` holds the values of
   * the corners of `faces.buffers`.
   *
   * # Cost
   * One draw of the faces.
   */
  draw(
    p: Program<AnalysisUniforms>,
    analysis: FaceAnalysis,
    view: ShadingView,
    faces: AnalysedFaces,
    opacity: number,
    overlap: OverlapTextures | null,
  ): void {
    const gl = this.gl;
    const u = p.uniforms;
    gl.useProgram(p.handle);
    gl.uniformMatrix4fv(u.uViewProjection, false, view.viewProjection);
    gl.uniformMatrix3fv(u.uViewRotation, false, rotationBlock(view.view));
    gl.uniform3fv(u.uTint, this.tints);
    gl.uniform1f(u.uTintWeight, tintWeight(analysis.kind));
    gl.uniform1f(u.uOpacity, opacity);
    gl.uniform4fv(u.uSection, view.section);
    gl.uniform3fv(u.uCapColor, CAP_COLOR);
    switch (analysis.kind) {
      case 'zebra':
        gl.uniform3fv(u.uStripeAxis, stripeAxis(analysis, cameraBasis(view.pose)));
        gl.uniform1i(u.uMirrored, analysis.mode === 'isophote' ? 0 : 1);
        gl.uniform1f(u.uStripes, analysis.stripes);
        gl.uniform1f(u.uDarkShare, analysis.width);
        break;
      case 'contours': {
        const measures = contourMeasures(analysis, cameraBasis(view.pose).back);
        // Device pixels per CSS pixel.
        const ratio = view.width / view.viewport.width;
        gl.uniform3fv(u.uAxis, measures.axis);
        gl.uniform1f(u.uDistance, analysis.distance);
        gl.uniform1f(u.uOffset, analysis.offset);
        gl.uniform1f(u.uStrongEvery, analysis.strongEvery);
        gl.uniform1f(u.uLineWidth, analysis.width * ratio);
        gl.uniform1f(u.uPixel, pixelSize(view.pose, view.viewport) / ratio);
        gl.uniform1f(u.uLeastRise, measures.leastRise);
        gl.uniform1i(u.uInkChosen, analysis.color === null ? 0 : 1);
        gl.uniform3fv(u.uInk, analysis.color ?? ZERO);
        gl.uniform1i(u.uBanded, analysis.banded ? 1 : 0);
        gl.uniform2f(u.uHeights, measures.low, measures.high);
        break;
      }
      case 'sides':
        break;
      case 'draft':
        gl.uniform3fv(u.uPull, analysis.pull);
        gl.uniform1f(u.uDraftSine, Math.sin(analysis.angle));
        gl.uniform3fv(u.uPositive, DRAFT_POSITIVE);
        gl.uniform3fv(u.uNegative, DRAFT_NEGATIVE);
        gl.uniform3fv(u.uNeeded, DRAFT_NEEDED);
        break;
      case 'curvature':
        gl.uniform1i(u.uQuantity, CURVATURE_QUANTITIES[analysis.quantity]);
        gl.uniform2f(u.uRange, analysis.range.min, analysis.range.max);
        gl.uniform1f(u.uBands, analysis.bands);
        break;
      case 'strain':
        gl.uniform1i(u.uQuantity, STRAIN_QUANTITIES[analysis.quantity]);
        gl.uniform1f(u.uLargest, analysis.largest);
        break;
    }
    bindTexture(gl, UNIT_SLOT_STATES, gl.TEXTURE_2D, faces.buffers.states.texture);
    gl.uniform1i(u.uSlotStates, UNIT_SLOT_STATES);
    bindTexture(gl, UNIT_LOOKS, gl.TEXTURE_2D, faces.looks);
    gl.uniform1i(u.uLooks, UNIT_LOOKS);
    bindOverlap(gl, u, view, overlap);
    gl.enable(gl.POLYGON_OFFSET_FILL);
    gl.polygonOffset(FACE_OFFSET_FACTOR, FACE_OFFSET_UNITS);
    if (hasCornerValues(analysis.kind)) {
      check(faces.values !== null, 'the values of an analysis that needs them');
      faces.values.draw();
    } else {
      faces.buffers.faces.draw(gl.TRIANGLES);
    }
    gl.disable(gl.POLYGON_OFFSET_FILL);
    unbindOverlap(gl);
    unbindTextures(gl, [
      [UNIT_LOOKS, gl.TEXTURE_2D],
      [UNIT_SLOT_STATES, gl.TEXTURE_2D],
    ]);
  }
}
