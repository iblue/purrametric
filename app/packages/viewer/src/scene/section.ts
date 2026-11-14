// The section view: a plane through the model that cuts away the half space in front of it, so that the inside of the
// solids shows. The shaders discard what lies on the removed side, the faces' back faces seen through the cut are the
// caps, and picking ignores the removed side.
import type { Section, Vec3 } from '../api';
import { check } from '../bug';
import type { Mat4 } from '../math/mat4';
import { transformPoint } from '../math/mat4';
import { add, cross, dot, length, perpendicular, scale, sub } from '../math/vec3';

/** The section as the shaders read it: the unit normal and the offset; the points p with n · p > w are cut away. */
export type SectionPlane = readonly [number, number, number, number];

/** The plane of no section: a zero normal and a positive offset, so that every point is kept. */
export const NO_SECTION: SectionPlane = [0, 0, 0, 1];

/**
 * A section with a unit normal, the offset scaled with it, so that it cuts away the same half space.
 *
 * # Preconditions
 * The normal is finite and not zero, the offset finite.
 *
 * # Errors
 * Throws `ViewerBug` otherwise.
 */
export function normalizedSection(section: Section): Section {
  const l = length(section.normal);
  check(Number.isFinite(l) && l > 0 && Number.isFinite(section.offset), 'a section needs a normal and an offset');
  return { normal: scale(section.normal, 1 / l), offset: section.offset / l };
}

/**
 * The plane of a section (with a unit normal) for a shader, moved by `slack` towards the removed side, so that
 * lines lying in the plane are kept; the plane of no section for none.
 */
export function sectionPlane(section: Section | null, slack = 0): SectionPlane {
  if (section === null) {
    return NO_SECTION;
  }
  const [x, y, z] = section.normal;
  return [x, y, z, section.offset + slack];
}

/** Whether a point is kept by a section (with a unit normal), allowing `tolerance` beyond its plane; always without. */
export function keeps(section: Section | null, point: Vec3, tolerance: number): boolean {
  return section === null || dot(section.normal, point) <= section.offset + tolerance;
}

/**
 * The plane of a section in the normalized device coordinates of an affine (orthographic) view projection, as the
 * coefficients (a, b, c, d) of a x + b y + c z + d = 0, so that a shader finds the depth of the plane at a pixel; none
 * for no section, or for a plane seen exactly edge on (c = 0), whose depth no pixel has.
 *
 * # Preconditions
 * `plane` has a unit normal or is `NO_SECTION`; `viewProjection` is affine and invertible.
 *
 * # Cost
 * Constant: three points projected.
 */
export function sectionDevicePlane(
  plane: SectionPlane,
  viewProjection: Mat4,
): readonly [number, number, number, number] | null {
  const [x, y, z, offset] = plane;
  const normal: Vec3 = [x, y, z];
  if (dot(normal, normal) === 0) {
    return null;
  }
  const origin = scale(normal, offset);
  const u = perpendicular(normal);
  const v = cross(normal, u);
  const o = transformPoint(viewProjection, origin);
  const n = cross(
    sub(transformPoint(viewProjection, add(origin, u)), o),
    sub(transformPoint(viewProjection, add(origin, v)), o),
  );
  if (n[2] === 0) {
    return null;
  }
  return [n[0], n[1], n[2], -dot(n, o)];
}
