// GLSL of faces of different bodies that lie on each other, where the depth buffer alone would show one or the other
// by chance: the depth of a face's surface at a fragment (that of its flat triangle, corrected by the sag of the
// surface above the triangle along the line of sight, so that two meshes of one surface meet), when two surfaces are
// at the same place, and what a pass that shades the faces shows there: stripes of the first and the last body in
// turn, the last one shaded darker. The passes that find the nearest surface and the bodies on it for every pixel are
// those of `OVERLAP_NEAREST_FRAGMENT` and `OVERLAP_BODIES_FRAGMENT`.
import { BODY_NUMBERS, SLOT_BODY_SHIFT } from '../../scene/view-geometry';
import { DEPTH_STEPS } from './common';

/**
 * The width of a stripe in CSS pixels: wide enough for the look of a body to read within one stripe, narrow enough for
 * a small place to show several.
 */
export const OVERLAP_STRIPE_PIXELS = 4;

/**
 * The factor on the light of the stripes of the last body: dark enough for the stripes to show where both bodies have
 * the same look, light enough for the look of the last body to stay recognizable.
 */
export const OVERLAP_SHADE = 0.7;

/**
 * How far the depth of a surface estimated from the sags of a triangle may be off, as a share of the largest sag of
 * its sides: an eighth. Two different meshes of one ruled surface, with sides that turn by up to 18°, agree after the
 * correction within 3 to 9 % of their distance before it.
 */
export const SAG_MODEL_ERROR = 0.125;

/**
 * The least cosine between a face's normal and the line of sight the correction of the depth reckons with: an eighth,
 * about 83° from the line of sight. Beyond it the height of the surface along the line of sight grows without bound
 * and the line meets the surface away from where the first order of the correction expects it.
 */
export const SAG_MIN_FACING = 0.125;

/**
 * The slack between the depths of two surfaces at the same place, in steps of the depth buffer: the corners of two
 * meshes are single-precision points, each off by about a step of the depth of the scene, and so are the products and
 * the interpolation that lead to a depth. Thirty-two steps cover them all with room to spare.
 */
export const OVERLAP_DEPTH_STEPS = 32;

/** The number of a cap among the numbers of the bodies (see `bodyNumber`): before every body. */
export const CAP_NUMBER = 0;

/** What the target of the bodies is cleared to: below every number, and below the negative of every number. */
export const NO_BODIES = [-1, -(BODY_NUMBERS + 1), 0, 0] as const;

/**
 * The depth of a face's surface at a fragment.
 *
 * `surfaceDepth(world, normal, sag, b)` returns in x the window depth of the surface on the line of sight through the
 * fragment at `world` and in y how far that may be off: `normal` is the face's unit normal at the fragment (out of the
 * material, not turned to the viewer), `sag` the sags of the sides of its triangle and `b` its barycentric
 * coordinates. The surface lies 4 (sag.x b.x b.y + sag.y b.y b.z + sag.z b.z b.x) above the triangle along the normal,
 * which is that height over the cosine between normal and line of sight along the line. A flat triangle has no sag:
 * its depth is that of the point, exactly. `towardsViewer(normal, sag, b)` is how far the surface lies from the
 * triangle towards the viewer, in millimetres.
 *
 * The depth of the point is computed from its position, not read from the fragment: that of the fragment holds the
 * polygon offset of its pass, which grows with the slope of its triangle and so differs between two meshes of one
 * surface.
 *
 * # Preconditions
 * `uViewProjection` is the orthographic projection the vertices are drawn with, `uBack` the unit direction towards
 * the viewer in world coordinates and `uSagDepth` the window depth per millimetre along the line of sight (both hold
 * at every fragment of an orthographic view).
 */
export const SURFACE_DEPTH = `
uniform mat4 uViewProjection;
uniform vec3 uBack;
uniform float uSagDepth;
const float SAG_MIN_FACING = ${SAG_MIN_FACING};
const float SAG_MODEL_ERROR = ${SAG_MODEL_ERROR};
// The way along the line of sight for a millimetre along the normal.
float sightPerNormal(vec3 normal) {
  return 1.0 / max(abs(dot(normal, uBack)), SAG_MIN_FACING);
}
// A surface above a triangle that faces the viewer lies in front of it.
float towardsViewer(vec3 normal, vec3 sag, vec3 b) {
  float height = 4.0 * (sag.x * b.x * b.y + sag.y * b.y * b.z + sag.z * b.z * b.x);
  return sign(dot(normal, uBack)) * height * sightPerNormal(normal);
}
vec2 surfaceDepth(vec3 world, vec3 normal, vec3 sag, vec3 b) {
  float flatDepth = 0.5 * (uViewProjection * vec4(world, 1.0)).z + 0.5;
  float largest = max(abs(sag.x), max(abs(sag.y), abs(sag.z)));
  // Towards the viewer the depth falls.
  return vec2(
    flatDepth - uSagDepth * towardsViewer(normal, sag, b),
    uSagDepth * SAG_MODEL_ERROR * largest * sightPerNormal(normal)
  );
}
`;

/**
 * Whether a surface lies on the nearest one of its pixel, and the number of the body of a face.
 *
 * `onNearest(depth, nearest)` compares two results of `surfaceDepth`: the surfaces are at the same place if their
 * depths differ by no more than the rounding of depths and the two corrections may be off. A surface in front of the
 * nearest one by more is not on it either: the passes that find the nearest surface see the middle of a pixel, a pass
 * with several samples per pixel also draws fragments of triangles that only touch it.
 *
 * `bodyNumber(flags)` is the number of the body of a face from the flags of its slot state (see `SLOT_BODY_SHIFT`).
 */
export const ON_NEAREST = `
const float OVERLAP_DEPTH_SLACK = ${OVERLAP_DEPTH_STEPS}.0 / ${DEPTH_STEPS}.0;
const float CAP_NUMBER = ${CAP_NUMBER}.0;
const uint SLOT_BODY_SHIFT = ${SLOT_BODY_SHIFT}u;
bool onNearest(vec2 depth, vec2 nearest) {
  return abs(depth.x - nearest.x) <= OVERLAP_DEPTH_SLACK + depth.y + nearest.y;
}
float bodyNumber(uint flags) {
  return float(flags >> SLOT_BODY_SHIFT);
}
`;

/**
 * What a pass that shades the faces shows of faces that lie on each other.
 *
 * `overlapShare(depth, number)` returns the share of its light a fragment that is no cap shows, for its
 * `surfaceDepth` and the number of its body: 1 where it lies behind the nearest surface of its pixel (the depth test
 * decides) or only its own body lies on that surface; else 0, hidden, unless the stripe of the pixel shows its body:
 * the first body in every other stripe, in full light, and the last one in the stripes between, in the light of
 * `OVERLAP_SHADE`. A cap on the nearest surface is the first and is replaced in no stripe: every other fragment there
 * is hidden. The stripes run at 45° upwards to the right, fixed to the window.
 *
 * # Preconditions
 * The shader includes `SURFACE_DEPTH` before. With `uOverlap`, `uOverlapNearest` and `uOverlapBodies` are the textures
 * of the two passes of this frame for these faces, and `uOverlapStripe` is the width of a stripe in device pixels.
 */
export const FACE_OVERLAP = `${ON_NEAREST}
uniform bool uOverlap;
uniform sampler2D uOverlapNearest;
uniform sampler2D uOverlapBodies;
uniform float uOverlapStripe;
const float OVERLAP_SHADE = ${OVERLAP_SHADE};
float overlapShare(vec2 depth, float number) {
  if (!uOverlap) return 1.0;
  ivec2 pixel = ivec2(gl_FragCoord.xy);
  if (!onNearest(depth, texelFetch(uOverlapNearest, pixel, 0).rg)) return 1.0;
  vec2 bodies = texelFetch(uOverlapBodies, pixel, 0).rg;
  float first = -bodies.g;
  float last = bodies.r;
  if (first >= last) return 1.0;
  if (first == CAP_NUMBER) return 0.0;
  bool lastShown = mod(floor((gl_FragCoord.x - gl_FragCoord.y) / uOverlapStripe), 2.0) > 0.5;
  if (number != (lastShown ? last : first)) return 0.0;
  return lastShown ? OVERLAP_SHADE : 1.0;
}
`;
