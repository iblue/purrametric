// One frame of the view, pass by pass: the background, the key light's shadow and the ambient occlusion of the active
// view's faces, its shaded faces, its edges, the base planes, its regions, and the ghost view over all of it.
//
// The viewer draws its own background, so that it needs no stylesheet of the UI and its canvas can be opaque. There
// is one shading, the physically based one: its single shader variant compiles quickly, so a plainer shading for the
// time it compiles is not needed.
import type { CameraPose, Viewport } from '../camera/camera';
import { cameraBasis, pixelSize, viewMatrix, viewProjectionMatrix } from '../camera/camera';
import type { EmphasisTable } from '../emphasis';
import type { Bounds } from '../math/bounds';
import { boundsDiagonal } from '../math/bounds';
import type { Mat4 } from '../math/mat4';
import { rotationBlock } from '../math/mat4';
import { AmbientOcclusion, OCCLUSION_MAX_PIXELS, OCCLUSION_SCENE_SHARE } from './ambient-occlusion';
import { SPECULAR_LEVELS, StudioLight } from './environment';
import { createProgram } from './gl/program';
import type { Program } from './gl/program';
import { bindTexture, drawFullscreen } from './gl/resources';
import type { SlotStateTexture } from './gpu-buffers';
import { EXPOSURE, KEY_COLOR, KEY_DIRECTION, KEY_RADIUS, keyLightWorld, shadowProjection } from './lighting';
import { linearColor, MATERIALS, normalReflectance } from './materials';
import type { Rgba } from './palette';
import {
  BACKGROUND_BOTTOM,
  BACKGROUND_TOP,
  BASE_PLANE_BORDER,
  BASE_PLANE_FILL,
  EDGE_COLORS,
  FACE_TINT,
  FACE_TINT_GRAZING,
  FACE_TINT_WEIGHT,
  GHOST_EDGE,
  GHOST_FACE,
  GHOST_OPACITY_BEHIND,
  GHOST_OPACITY_FRONT,
  REGION_FILL,
} from './palette';
import { ShadowMap } from './shadow-map';
import { FULLSCREEN_VERTEX } from './shaders/common';
import { BACKGROUND_FRAGMENT, FLAT_FRAGMENT, FLAT_VERTEX } from './shaders/flat';
import { GHOST_FRAGMENT, GHOST_VERTEX, SHADOW_MAP_SIZE, SURFACE_FRAGMENT, SURFACE_VERTEX } from './shaders/surface';
import type { PlaneBuffers, ViewBuffers } from './view-buffers';

/** How far lines are drawn in front of their faces, in pixels of depth: a fixed depth would show lines behind steps. */
const LINE_PULL_PIXELS = 1.5;

/**
 * The distance of the eye the shading assumes, in heights of the view's larger side: about that of a normal lens for
 * this framing, so that flat faces catch the gentle gradients of a photograph.
 */
const EYE_DISTANCE_FACTOR = 2.2;

/**
 * The polygon offset of the shaded faces (slope factor, constant units): pushed back a little, so that their edges and
 * the regions on them win the depth test.
 */
const FACE_OFFSET_FACTOR = 1;
const FACE_OFFSET_UNITS = 1;

/** Texture units of the passes. */
const UNIT_SLOT_STATES = 0;
const UNIT_SPECULAR = 1;
const UNIT_IRRADIANCE = 2;
const UNIT_REFLECTANCE_TABLE = 3;
const UNIT_SHADOW = 4;
const UNIT_OCCLUSION = 5;

/** What a frame shows. */
export interface FrameInput {
  readonly pose: CameraPose;
  /** The view's size in CSS pixels. */
  readonly viewport: Viewport;
  /** The drawing buffer's size in device pixels. */
  readonly width: number;
  readonly height: number;
  /** The depth reach, see `depthReach`. */
  readonly reach: number;
  /** The active view, shaded, and the box around its faces. */
  readonly active: { readonly buffers: ViewBuffers; readonly faceBounds: Bounds | null } | null;
  /** The ghost view, translucent. */
  readonly ghost: ViewBuffers | null;
  /** The base planes. */
  readonly planes: PlaneBuffers | null;
}

/** The four colours of an emphasis table, packed for a `vec4` array uniform. */
function packColors(table: EmphasisTable<Rgba>): Float32Array<ArrayBuffer> {
  return new Float32Array(table.flat());
}

/** The same colour for every emphasis code: for geometry drawn without emphasis. */
function uniformTable(color: Rgba): EmphasisTable<Rgba> {
  return [color, color, color, color];
}

type SurfaceUniforms =
  | 'uViewProjection'
  | 'uSlotStates'
  | 'uBaseColor'
  | 'uMetallic'
  | 'uRoughness'
  | 'uReflectance'
  | 'uTint'
  | 'uTintWeight'
  | 'uTintGrazing'
  | 'uView'
  | 'uViewRotation'
  | 'uEyeDistance'
  | 'uSpecular'
  | 'uIrradiance'
  | 'uSpecularLevels'
  | 'uReflectanceTable'
  | 'uShadow'
  | 'uShadowMatrix'
  | 'uShadowTexel'
  | 'uOcclusion'
  | 'uViewport'
  | 'uKeyDirection'
  | 'uKeyColor'
  | 'uKeyRadius'
  | 'uExposure';

const SURFACE_UNIFORMS: readonly SurfaceUniforms[] = [
  'uViewProjection',
  'uSlotStates',
  'uBaseColor',
  'uMetallic',
  'uRoughness',
  'uReflectance',
  'uTint',
  'uTintWeight',
  'uTintGrazing',
  'uView',
  'uViewRotation',
  'uEyeDistance',
  'uSpecular',
  'uIrradiance',
  'uSpecularLevels',
  'uReflectanceTable',
  'uShadow',
  'uShadowMatrix',
  'uShadowTexel',
  'uOcclusion',
  'uViewport',
  'uKeyDirection',
  'uKeyColor',
  'uKeyRadius',
  'uExposure',
];

/** The renderer: its programs and the resources shared by all frames. Invariant: all are valid until disposed. */
export class Renderer {
  private readonly studio: StudioLight;
  private readonly occlusion: AmbientOcclusion;
  private readonly shadowMap: ShadowMap;
  private readonly background: Program<'uTop' | 'uBottom' | 'uHeight'>;
  private readonly surface: Program<SurfaceUniforms>;
  private readonly ghostProgram: Program<'uViewProjection' | 'uView' | 'uColor' | 'uOpacity'>;
  private readonly flat: Program<'uViewProjection' | 'uSlotStates' | 'uColors' | 'uPull'>;
  private readonly edgeColors = packColors(EDGE_COLORS);
  private readonly ghostEdgeColors = packColors(uniformTable(GHOST_EDGE));
  private readonly planeFillColors = packColors(BASE_PLANE_FILL);
  private readonly planeBorderColors = packColors(BASE_PLANE_BORDER);
  private readonly regionColors = packColors(REGION_FILL);
  private readonly baseColors = new Float32Array(MATERIALS.flatMap((m) => linearColor(m.baseColor)));
  private readonly metallic = new Float32Array(MATERIALS.map((m) => m.metallic));
  private readonly roughness = new Float32Array(MATERIALS.map((m) => m.roughness));
  private readonly reflectance = new Float32Array(MATERIALS.map((m) => normalReflectance(m.ior)));
  private readonly tints = new Float32Array(FACE_TINT.flat());
  private readonly tintWeights = new Float32Array(FACE_TINT_WEIGHT);

  /**
   * Compiles the programs and prefilters the studio light.
   *
   * # Errors
   * Throws `ViewerBug` if a shader does not compile or a target is incomplete.
   */
  constructor(private readonly gl: WebGL2RenderingContext) {
    this.studio = StudioLight.create(gl);
    this.occlusion = new AmbientOcclusion(gl);
    this.shadowMap = new ShadowMap(gl);
    this.background = createProgram(gl, FULLSCREEN_VERTEX, BACKGROUND_FRAGMENT, ['uTop', 'uBottom', 'uHeight']);
    this.surface = createProgram(gl, SURFACE_VERTEX, SURFACE_FRAGMENT, SURFACE_UNIFORMS);
    this.ghostProgram = createProgram(gl, GHOST_VERTEX, GHOST_FRAGMENT, [
      'uViewProjection',
      'uView',
      'uColor',
      'uOpacity',
    ]);
    this.flat = createProgram(gl, FLAT_VERTEX, FLAT_FRAGMENT, ['uViewProjection', 'uSlotStates', 'uColors', 'uPull']);
  }

  /**
   * Draws a frame into the default framebuffer.
   *
   * # Cost
   * Three draws of the active view's faces (shadow, occlusion, shading), one of its edges and regions, two of the
   * ghost's faces and one of its edges, a few fullscreen passes.
   */
  draw(frame: FrameInput): void {
    const gl = this.gl;
    gl.bindFramebuffer(gl.FRAMEBUFFER, null);
    gl.viewport(0, 0, frame.width, frame.height);
    gl.depthMask(true);
    gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
    gl.disable(gl.BLEND);
    gl.disable(gl.DEPTH_TEST);
    gl.useProgram(this.background.handle);
    gl.uniform3fv(this.background.uniforms.uTop, BACKGROUND_TOP);
    gl.uniform3fv(this.background.uniforms.uBottom, BACKGROUND_BOTTOM);
    gl.uniform1f(this.background.uniforms.uHeight, frame.height);
    drawFullscreen(gl);
    gl.enable(gl.DEPTH_TEST);
    gl.depthFunc(gl.LEQUAL);

    const view = viewMatrix(frame.pose);
    const viewProjection = viewProjectionMatrix(frame.pose, frame.viewport, frame.reach);
    const pull = (LINE_PULL_PIXELS * pixelSize(frame.pose, frame.viewport)) / frame.reach;

    const active = frame.active;
    if (active !== null) {
      if (active.buffers.faces.count > 0 && active.faceBounds !== null) {
        this.drawShaded(frame, active.buffers, active.faceBounds, view, viewProjection);
      }
      this.drawFlat(active.buffers.lines, active.buffers.states, this.edgeColors, viewProjection, pull, gl.LINES);
    }

    gl.enable(gl.BLEND);
    gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
    gl.depthMask(false);
    if (frame.planes !== null) {
      const { fills, borders, states } = frame.planes;
      this.drawFlat(fills, states, this.planeFillColors, viewProjection, 0, gl.TRIANGLES);
      this.drawFlat(borders, states, this.planeBorderColors, viewProjection, pull, gl.LINES);
    }
    if (active !== null) {
      this.drawFlat(active.buffers.regions, active.buffers.states, this.regionColors, viewProjection, 0, gl.TRIANGLES);
    }
    if (frame.ghost !== null) {
      this.drawGhost(frame.ghost, view, viewProjection, pull);
    }
    gl.depthMask(true);
    gl.disable(gl.BLEND);
  }

  /** The shadow, the occlusion and the shaded faces of the active view. */
  private drawShaded(
    frame: FrameInput,
    buffers: ViewBuffers,
    faceBounds: Bounds,
    view: Mat4,
    viewProjection: Mat4,
  ): void {
    const gl = this.gl;
    const drawFaces = (): void => {
      buffers.faces.draw(gl.TRIANGLES);
    };
    const basis = cameraBasis(frame.pose);
    const shadow = shadowProjection(keyLightWorld(basis), faceBounds, SHADOW_MAP_SIZE);
    this.shadowMap.render(shadow.viewProjection, frame.width, frame.height, drawFaces);
    const halfHeight = frame.pose.height / 2;
    const halfWidth = halfHeight * (frame.viewport.width / frame.viewport.height);
    const devicePixel = frame.pose.height / frame.height;
    const occlusion = this.occlusion.render(
      {
        width: frame.width,
        height: frame.height,
        view,
        viewProjection,
        halfWidth,
        halfHeight,
        reach: frame.reach,
        radius: Math.min(boundsDiagonal(faceBounds) * OCCLUSION_SCENE_SHARE, devicePixel * OCCLUSION_MAX_PIXELS),
      },
      drawFaces,
    );

    const s = this.surface;
    const u = s.uniforms;
    gl.useProgram(s.handle);
    gl.uniformMatrix4fv(u.uViewProjection, false, viewProjection);
    gl.uniformMatrix4fv(u.uView, false, view);
    gl.uniformMatrix3fv(u.uViewRotation, false, rotationBlock(view));
    gl.uniform1f(u.uEyeDistance, EYE_DISTANCE_FACTOR * Math.max(frame.pose.height, halfWidth * 2));
    gl.uniform3fv(u.uBaseColor, this.baseColors);
    gl.uniform1fv(u.uMetallic, this.metallic);
    gl.uniform1fv(u.uRoughness, this.roughness);
    gl.uniform1fv(u.uReflectance, this.reflectance);
    gl.uniform3fv(u.uTint, this.tints);
    gl.uniform1fv(u.uTintWeight, this.tintWeights);
    gl.uniform1f(u.uTintGrazing, FACE_TINT_GRAZING);
    gl.uniform1f(u.uSpecularLevels, SPECULAR_LEVELS - 1);
    gl.uniformMatrix4fv(u.uShadowMatrix, false, shadow.textureMatrix);
    gl.uniform1f(u.uShadowTexel, shadow.texel);
    gl.uniform2f(u.uViewport, frame.width, frame.height);
    gl.uniform3fv(u.uKeyDirection, KEY_DIRECTION);
    gl.uniform3fv(u.uKeyColor, KEY_COLOR);
    gl.uniform1f(u.uKeyRadius, KEY_RADIUS);
    gl.uniform1f(u.uExposure, EXPOSURE);
    bindTexture(gl, UNIT_SLOT_STATES, gl.TEXTURE_2D, buffers.states.texture);
    gl.uniform1i(u.uSlotStates, UNIT_SLOT_STATES);
    bindTexture(gl, UNIT_SPECULAR, gl.TEXTURE_CUBE_MAP, this.studio.specular);
    gl.uniform1i(u.uSpecular, UNIT_SPECULAR);
    bindTexture(gl, UNIT_IRRADIANCE, gl.TEXTURE_CUBE_MAP, this.studio.irradiance);
    gl.uniform1i(u.uIrradiance, UNIT_IRRADIANCE);
    bindTexture(gl, UNIT_REFLECTANCE_TABLE, gl.TEXTURE_2D, this.studio.reflectanceTable);
    gl.uniform1i(u.uReflectanceTable, UNIT_REFLECTANCE_TABLE);
    bindTexture(gl, UNIT_SHADOW, gl.TEXTURE_2D, this.shadowMap.texture);
    gl.uniform1i(u.uShadow, UNIT_SHADOW);
    bindTexture(gl, UNIT_OCCLUSION, gl.TEXTURE_2D, occlusion);
    gl.uniform1i(u.uOcclusion, UNIT_OCCLUSION);
    gl.enable(gl.POLYGON_OFFSET_FILL);
    gl.polygonOffset(FACE_OFFSET_FACTOR, FACE_OFFSET_UNITS);
    drawFaces();
    gl.disable(gl.POLYGON_OFFSET_FILL);
    this.unbindTextures([
      [UNIT_OCCLUSION, gl.TEXTURE_2D],
      [UNIT_SHADOW, gl.TEXTURE_2D],
      [UNIT_REFLECTANCE_TABLE, gl.TEXTURE_2D],
      [UNIT_IRRADIANCE, gl.TEXTURE_CUBE_MAP],
      [UNIT_SPECULAR, gl.TEXTURE_CUBE_MAP],
      [UNIT_SLOT_STATES, gl.TEXTURE_2D],
    ]);
  }

  /** Flat-coloured geometry, coloured by its slots' emphasis from `colors`. */
  private drawFlat(
    buffer: { draw(mode: GLenum): void; readonly count: number },
    states: SlotStateTexture,
    colors: Float32Array<ArrayBuffer>,
    viewProjection: Mat4,
    pull: number,
    mode: GLenum,
  ): void {
    if (buffer.count === 0) {
      return;
    }
    const gl = this.gl;
    const f = this.flat;
    gl.useProgram(f.handle);
    gl.uniformMatrix4fv(f.uniforms.uViewProjection, false, viewProjection);
    gl.uniform4fv(f.uniforms.uColors, colors);
    gl.uniform1f(f.uniforms.uPull, pull);
    bindTexture(gl, UNIT_SLOT_STATES, gl.TEXTURE_2D, states.texture);
    gl.uniform1i(f.uniforms.uSlotStates, UNIT_SLOT_STATES);
    buffer.draw(mode);
    this.unbindTextures([[UNIT_SLOT_STATES, gl.TEXTURE_2D]]);
  }

  /** The ghost: its faces where in front of the active view and, fainter, behind it; its edges over everything. */
  private drawGhost(ghost: ViewBuffers, view: Mat4, viewProjection: Mat4, pull: number): void {
    const gl = this.gl;
    const g = this.ghostProgram;
    if (ghost.faces.count > 0) {
      gl.useProgram(g.handle);
      gl.uniformMatrix4fv(g.uniforms.uViewProjection, false, viewProjection);
      gl.uniformMatrix4fv(g.uniforms.uView, false, view);
      gl.uniform3fv(g.uniforms.uColor, GHOST_FACE);
      for (const [depthTest, opacity] of [
        [true, GHOST_OPACITY_FRONT],
        [false, GHOST_OPACITY_BEHIND],
      ] as const) {
        if (depthTest) {
          gl.enable(gl.DEPTH_TEST);
        } else {
          gl.disable(gl.DEPTH_TEST);
        }
        gl.uniform1f(g.uniforms.uOpacity, opacity);
        ghost.faces.draw(gl.TRIANGLES);
      }
    }
    gl.disable(gl.DEPTH_TEST);
    this.drawFlat(ghost.lines, ghost.states, this.ghostEdgeColors, viewProjection, pull, gl.LINES);
    gl.enable(gl.DEPTH_TEST);
  }

  private unbindTextures(units: readonly (readonly [number, GLenum])[]): void {
    const gl = this.gl;
    for (const [unit, target] of units) {
      gl.activeTexture(gl.TEXTURE0 + unit);
      gl.bindTexture(target, null);
    }
    gl.activeTexture(gl.TEXTURE0);
  }

  /** Releases programs and resources. */
  dispose(): void {
    this.studio.dispose();
    this.occlusion.dispose();
    this.shadowMap.dispose();
    for (const program of [this.background, this.surface, this.ghostProgram, this.flat]) {
      this.gl.deleteProgram(program.handle);
    }
  }
}
