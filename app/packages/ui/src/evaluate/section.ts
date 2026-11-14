// The section view: where the cut lies for the viewer, and where it starts. The section is a base plane moved along its
// normal; its offset is given by the user, and starts in the middle of the model's box, which the kernel reports.
import type { BasePlane, BasePlaneView, BoundsView, Revived } from '@purrametric/protocol';
import { activeView, type AppState, basePlanesOf } from '@purrametric/store';
import type { Section, ValueRange } from '@purrametric/viewer/api';

import type { SectionState } from '../ui-store';

/** The plane a section starts on: the front plane, whose normal is the world's z axis, the usual up of a part. */
const DEFAULT_SECTION_PLANE: BasePlane = 'Front';

/** The base plane's frame among the base planes the kernel reported, or none before the kernel is ready. */
function basePlaneFrame(planes: readonly Revived<BasePlaneView>[], plane: BasePlane): Revived<BasePlaneView> | null {
  return planes.find((view) => view.plane === plane) ?? null;
}

/**
 * The section the viewer cuts with: the base plane's normal, reversed if the section is, and the offset along it. The
 * base planes pass through the world origin, so the offset along the normal is the plane's distance from it.
 */
export function viewerSection(section: SectionState, planes: readonly Revived<BasePlaneView>[]): Section | null {
  const base = basePlaneFrame(planes, section.plane);
  if (base === null) {
    return null;
  }
  const [x, y, z] = base.frame.z;
  return section.reversed
    ? { normal: [-x, -y, -z], offset: -section.offset }
    : { normal: [x, y, z], offset: section.offset };
}

/** The part along a normal's component `n` of the end of an interval [`a`, `b`] nearest along it. */
function near(n: number, a: number, b: number): number {
  return n * (n >= 0 ? a : b);
}

/** The part along a normal's component `n` of the end of an interval [`a`, `b`] farthest along it. */
function far(n: number, a: number, b: number): number {
  return n * (n >= 0 ? b : a);
}

/**
 * The extent of the model along a base plane's normal: the kernel's box of the bodies seen along the normal, for the
 * range and the default of the section's offset; none without a body or before the kernel is ready.
 */
export function sectionExtent(
  bounds: Revived<BoundsView> | null,
  planes: readonly Revived<BasePlaneView>[],
  plane: BasePlane,
): ValueRange | null {
  const base = basePlaneFrame(planes, plane);
  if (bounds === null || base === null) {
    return null;
  }
  const [nx, ny, nz] = base.frame.z;
  const [ax, ay, az] = bounds.min;
  const [bx, by, bz] = bounds.max;
  // Per axis, the end of the box nearest along the normal and the farthest; their sums are the extent.
  return {
    min: near(nx, ax, bx) + near(ny, ay, by) + near(nz, az, bz),
    max: far(nx, ax, bx) + far(ny, ay, by) + far(nz, az, bz),
  };
}

/**
 * The section as it starts on `plane`: through the middle of the model shown, along the plane's normal, the side the
 * normal points to cut away; at the plane itself without a body.
 *
 * # Preconditions
 * None.
 */
export function startedSection(state: AppState, plane: BasePlane, reversed: boolean): SectionState {
  const extent = sectionExtent(state.views[activeView(state.mode)].bounds, basePlanesOf(state.connection), plane);
  return { plane, offset: extent === null ? 0 : (extent.min + extent.max) / 2, reversed };
}

/** The section as it starts when the user first opens it: on the front plane (see `startedSection`). */
export function defaultSection(state: AppState): SectionState {
  return startedSection(state, DEFAULT_SECTION_PLANE, false);
}
