// The face analyses (zebra stripes, draft analysis, curvature maps, strain tint): the drawing of the faces in an analysis
// with the variant of its kind, compiled when the analysis is first shown.
import type { NameId } from '@purrametric/protocol';

import type { FaceAnalysis, FaceValues, Vec3 } from '../api';
import { check } from '../bug';
import { rotationBlock } from '../math/mat4';
import { length, scale } from '../math/vec3';
import type { OverlapTextures, OverlapUniforms } from './face-overlap';
import { bindOverlap, OVERLAP_UNIFORMS, unbindOverlap } from './face-overlap';
import type { FaceBuffers, ShadingView } from './face-shading';
import { FACE_OFFSET_FACTOR, FACE_OFFSET_UNITS } from './shaders/surface';
import type { Program, ProgramCache } from './gl/program';
import { ProgramVariants } from './gl/program';
import { bindTexture } from './gl/resources';
import { type CornerValueBuffer, LatticeTextures } from './gpu-buffers';
import { ANALYSIS_TINT_WEIGHT, CAP_COLOR, DRAFT_NEEDED, DRAFT_NEGATIVE, DRAFT_POSITIVE, FACE_TINT } from './palette';
import { CURVATURE_QUANTITIES } from './curvature';
import { analysisFragment, analysisVertex, hasCornerValues } from './shaders/analysis';
import { STRAIN_QUANTITIES } from './strain';
import { UNIT_LATTICE_NODES, UNIT_LATTICE_TRIANGLES, UNIT_SLOT_STATES, unbindTextures } from './texture-units';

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
 * The light of zebra stripes and the pull of a draft analysis are finite and not zero.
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
    case 'curvature':
    case 'strain':
      return analysis;
  }
}

/** The table `next`, or `previous` where both hold the same values by face. */
function keptTable<T>(previous: ReadonlyMap<NameId, T>, next: ReadonlyMap<NameId, T>): ReadonlyMap<NameId, T> {
  const same = previous.size === next.size && [...next].every(([face, values]) => previous.get(face) === values);
  return same ? previous : next;
}

/**
 * The analysis `next`, with the values of `previous` where both have values of the same quantity (curvatures, normals,
 * strains) and these are the same objects by face: so that an analysis the UI builds anew around the same values (e.g. on
 * every change of the hover) keeps the values the viewer laid out and uploaded for it, which it compares by identity.
 * Any other analysis is `next` itself.
 *
 * # Cost
 * O(f) for the f faces with values.
 */
export function keepingValues(previous: FaceAnalysis | null, next: FaceAnalysis): FaceAnalysis {
  switch (next.kind) {
    case 'zebra':
    case 'draft': {
      if (previous?.kind !== 'zebra' && previous?.kind !== 'draft') {
        return next;
      }
      const normals = keptTable(previous.normals, next.normals);
      return normals === next.normals ? next : { ...next, normals };
    }
    case 'curvature': {
      const values = previous?.kind === 'curvature' ? keptTable(previous.values, next.values) : next.values;
      return values === next.values ? next : { ...next, values };
    }
    case 'strain': {
      const values = previous?.kind === 'strain' ? keptTable(previous.values, next.values) : next.values;
      return values === next.values ? next : { ...next, values };
    }
  }
}

/**
 * The values of an analysis over the triangles of the faces and the numbers per node: the principal curvatures of a
 * curvature map, the normals of zebra stripes and a draft analysis; none for a strain tint, whose values are per point.
 */
export function latticesOf(
  analysis: FaceAnalysis,
): { readonly values: ReadonlyMap<NameId, FaceValues>; readonly components: 2 | 3 } | null {
  switch (analysis.kind) {
    case 'zebra':
    case 'draft':
      return { values: analysis.normals, components: 3 };
    case 'curvature':
      return { values: analysis.values, components: 2 };
    case 'strain':
      return null;
  }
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
  | 'uIsophote'
  | 'uLight'
  | 'uStripes'
  | 'uDarkShare'
  | 'uTurned'
  | 'uPull'
  | 'uDraftSine'
  | 'uPositive'
  | 'uNegative'
  | 'uNeeded'
  | 'uQuantity'
  | 'uRange'
  | 'uBands'
  | 'uLargest'
  | 'uLatticeTriangles'
  | 'uLatticeNodes'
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
  'uIsophote',
  'uLight',
  'uStripes',
  'uDarkShare',
  'uTurned',
  'uPull',
  'uDraftSine',
  'uPositive',
  'uNegative',
  'uNeeded',
  'uQuantity',
  'uRange',
  'uBands',
  'uLargest',
  'uLatticeTriangles',
  'uLatticeNodes',
  ...OVERLAP_UNIFORMS,
];

/**
 * The faces drawn in an analysis: their buffers, their values per corner for a strain tint, and their values over the
 * triangles for every other analysis; none for faces that have none. A strain tint cannot draw faces without values.
 */
export interface AnalysedFaces {
  readonly buffers: FaceBuffers;
  readonly values: CornerValueBuffer | null;
  readonly lattices: LatticeTextures | null;
}

/** The shading of the faces in analyses: a variant per kind, requested when an analysis of the kind is first shown. */
export class FaceAnalysisShading {
  private readonly variants: ProgramVariants<AnalysisUniforms>;
  private readonly tints = new Float32Array(FACE_TINT.flat());
  /** The values of faces that have none. */
  private readonly noLattices: LatticeTextures;

  constructor(
    private readonly gl: WebGL2RenderingContext,
    programs: ProgramCache,
  ) {
    this.noLattices = new LatticeTextures(gl);
    this.variants = new ProgramVariants(programs, (kind) => {
      check(kind === 'zebra' || kind === 'draft' || kind === 'curvature' || kind === 'strain', `no analysis ${kind}`);
      return { vertex: analysisVertex(kind), fragment: analysisFragment(kind), uniforms: ANALYSIS_UNIFORMS };
    });
  }

  /** The variant of an analysis, requested now if it was not; none while it is being compiled. */
  program(analysis: FaceAnalysis): Program<AnalysisUniforms> | null {
    return this.variants.variant(analysis.kind);
  }

  /** Releases the values of faces without any; the variants belong to the program cache. */
  dispose(): void {
    this.noLattices.dispose();
  }

  /**
   * Draws faces in an analysis with its variant `p` (see [`FaceAnalysisShading.program`]) at an opacity, pushed back
   * as the shaded faces are, so that their edges stay on top. With `overlap` (see `FaceShading.findOverlap`), faces of
   * different bodies that lie on each other are shown in stripes of both; with none, as the depth test leaves them.
   *
   * # Preconditions
   * The analysis is normalized (see [`normalizedAnalysis`]); its values in `faces` are those of `faces.buffers`: for a
   * strain tint those of the corners, for every other analysis those over the triangles, if any.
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
    gl.uniform1f(u.uTintWeight, ANALYSIS_TINT_WEIGHT);
    gl.uniform1f(u.uOpacity, opacity);
    gl.uniform4fv(u.uSection, view.section);
    gl.uniform3fv(u.uCapColor, CAP_COLOR);
    switch (analysis.kind) {
      case 'zebra':
        gl.uniform1i(u.uIsophote, analysis.mode === 'isophote' ? 1 : 0);
        gl.uniform3fv(u.uLight, analysis.light);
        gl.uniform1f(u.uStripes, analysis.stripes);
        gl.uniform1f(u.uDarkShare, analysis.width);
        gl.uniform1i(u.uTurned, analysis.turned ? 1 : 0);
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
    bindOverlap(gl, u, view, overlap);
    gl.enable(gl.POLYGON_OFFSET_FILL);
    gl.polygonOffset(FACE_OFFSET_FACTOR, FACE_OFFSET_UNITS);
    if (hasCornerValues(analysis.kind)) {
      check(faces.values !== null, 'the values of an analysis that needs them');
      faces.values.draw();
    } else {
      const lattices = faces.lattices ?? this.noLattices;
      bindTexture(gl, UNIT_LATTICE_TRIANGLES, gl.TEXTURE_2D, lattices.triangles);
      gl.uniform1i(u.uLatticeTriangles, UNIT_LATTICE_TRIANGLES);
      bindTexture(gl, UNIT_LATTICE_NODES, gl.TEXTURE_2D, lattices.nodes);
      gl.uniform1i(u.uLatticeNodes, UNIT_LATTICE_NODES);
      faces.buffers.faces.draw(gl.TRIANGLES);
    }
    gl.disable(gl.POLYGON_OFFSET_FILL);
    unbindOverlap(gl);
    unbindTextures(gl, [
      [UNIT_LATTICE_TRIANGLES, gl.TEXTURE_2D],
      [UNIT_LATTICE_NODES, gl.TEXTURE_2D],
      [UNIT_SLOT_STATES, gl.TEXTURE_2D],
    ]);
  }
}
