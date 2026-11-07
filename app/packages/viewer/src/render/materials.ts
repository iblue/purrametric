// The physically based materials the faces are shaded with, and the conversion of their colours into the linear values
// the shader computes with. Solids and sheets each have one material, a glossy paint, and the faces that carry a
// cosmetic thread a third, so that the thread shows on the shaded model: the protocol carries no appearance of faces or
// bodies. A library of looks (metals, plastics, glass, surface patterns) needs that appearance
// first; without it, it would be code nothing can reach.
import type { Vec3 } from '../api';

/** A physically based material. Invariant: colour components, `metallic` and `roughness` lie in [0, 1], `ior` ≥ 1. */
export interface Material {
  /** The diffuse colour (or a metal's reflectance at normal incidence), sRGB. */
  readonly baseColor: Vec3;
  /** 0 for a dielectric, 1 for a metal. */
  readonly metallic: number;
  /** The perceptual roughness: 0 a mirror, 1 fully diffuse. */
  readonly roughness: number;
  /** The index of refraction of a dielectric, from which its reflectance at normal incidence follows. */
  readonly ior: number;
}

/** The largest value of an 8-bit colour channel. */
const CHANNEL_MAX = 255;

/** Bits per colour channel in a packed 0xRRGGBB colour. */
const CHANNEL_BITS = 8;

/** The sRGB colour of a packed 0xRRGGBB value, components in [0, 1]. */
export function rgb(packed: number): Vec3 {
  return [
    ((packed >> (2 * CHANNEL_BITS)) & CHANNEL_MAX) / CHANNEL_MAX,
    ((packed >> CHANNEL_BITS) & CHANNEL_MAX) / CHANNEL_MAX,
    (packed & CHANNEL_MAX) / CHANNEL_MAX,
  ];
}

/** Below this sRGB value the transfer function is linear (IEC 61966-2-1). */
const SRGB_LINEAR_LIMIT = 0.04045;
/** The slope of the linear part of the sRGB transfer function. */
const SRGB_LINEAR_SLOPE = 12.92;
/** The offset of the power part of the sRGB transfer function. */
const SRGB_OFFSET = 0.055;
/** The exponent of the power part of the sRGB transfer function. */
const SRGB_GAMMA = 2.4;

/** The linear value of an sRGB component (IEC 61966-2-1). */
export function srgbToLinear(c: number): number {
  return c <= SRGB_LINEAR_LIMIT ? c / SRGB_LINEAR_SLOPE : ((c + SRGB_OFFSET) / (1 + SRGB_OFFSET)) ** SRGB_GAMMA;
}

/** The linear colour of an sRGB colour. */
export function linearColor(c: Vec3): Vec3 {
  return [srgbToLinear(c[0]), srgbToLinear(c[1]), srgbToLinear(c[2])];
}

/** The reflectance at normal incidence of a dielectric with index of refraction `ior` against air (Fresnel). */
export function normalReflectance(ior: number): number {
  return ((ior - 1) / (ior + 1)) ** 2;
}

/** The index of refraction of paints and most plastics. */
const PAINT_IOR = 1.5;

/** The roughness of a glossy paint: reflections sharp, a little softened. */
const GLOSSY_PAINT_ROUGHNESS = 0.1;

/** The roughness of the paint of a thread: matte, its reflections broad, unlike the glossy paint around it. */
const THREAD_ROUGHNESS = 0.55;

/** A solid: a glossy paint in a cool light grey, neutral enough that the shape reads in every light. */
export const SOLID_MATERIAL: Material = {
  baseColor: rgb(0xb8bfcc),
  metallic: 0,
  roughness: GLOSSY_PAINT_ROUGHNESS,
  ior: PAINT_IOR,
};

/** A sheet: the same paint in a pale ochre, so that a sheet stands out from the solids around it. */
export const SHEET_MATERIAL: Material = {
  baseColor: rgb(0xdbc78c),
  metallic: 0,
  roughness: GLOSSY_PAINT_ROUGHNESS,
  ior: PAINT_IOR,
};

/**
 * A face that carries a cosmetic thread: a rougher paint in a warm bronze, so that a threaded bore stands out from the
 * cool grey of the solid around it and from the ochre of a sheet, and its matte look recalls the cut flanks of a
 * thread.
 */
export const THREAD_MATERIAL: Material = {
  baseColor: rgb(0xb07a4a),
  metallic: 0,
  roughness: THREAD_ROUGHNESS,
  ior: PAINT_IOR,
};

/** The materials by index, as the shader receives them; a face refers to its material by its index here. */
export const MATERIALS: readonly Material[] = [SOLID_MATERIAL, SHEET_MATERIAL, THREAD_MATERIAL];

/** The index of [`SOLID_MATERIAL`] in [`MATERIALS`]. */
export const SOLID_MATERIAL_INDEX = 0;

/** The index of [`SHEET_MATERIAL`] in [`MATERIALS`]. */
export const SHEET_MATERIAL_INDEX = 1;

/** The index of [`THREAD_MATERIAL`] in [`MATERIALS`]. */
export const THREAD_MATERIAL_INDEX = 2;
