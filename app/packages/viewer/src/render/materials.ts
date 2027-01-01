// The conversions of colours between the packed sRGB values of the palette and the looks, the linear values the
// shaders compute with and back, the luminance of a colour, and the reflectance of a dielectric from its index of
// refraction.
import type { Vec3 } from '../api';
import { dot } from '../math/vec3';

/** The largest value of an 8-bit colour channel. */
const CHANNEL_MAX = 255;

/** Bits per colour channel in a packed 0xRRGGBB colour. */
const CHANNEL_BITS = 8;

/** The largest packed 0xRRGGBB colour. */
export const PACKED_COLOR_MAX = 0xffffff;

/** The sRGB colour of a packed 0xRRGGBB value, components in [0, 1]. */
export function rgb(packed: number): Vec3 {
  return [
    ((packed >> (2 * CHANNEL_BITS)) & CHANNEL_MAX) / CHANNEL_MAX,
    ((packed >> CHANNEL_BITS) & CHANNEL_MAX) / CHANNEL_MAX,
    (packed & CHANNEL_MAX) / CHANNEL_MAX,
  ];
}

/** An sRGB component clamped to [0, 1] as an 8-bit channel. */
function channel(x: number): number {
  return Math.round(Math.min(1, Math.max(0, x)) * CHANNEL_MAX);
}

/** The packed 0xRRGGBB value of an sRGB colour, each component clamped to [0, 1] and rounded to 8 bits. */
export function packRgb(c: Vec3): number {
  return (channel(c[0]) << (2 * CHANNEL_BITS)) | (channel(c[1]) << CHANNEL_BITS) | channel(c[2]);
}

/** Below this sRGB value the transfer function is linear (IEC 61966-2-1). */
const SRGB_LINEAR_LIMIT = 0.04045;
/** Below this linear value the encoding is linear: the image of `SRGB_LINEAR_LIMIT` (IEC 61966-2-1). */
const LINEAR_LINEAR_LIMIT = 0.0031308;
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

/** The sRGB value of a linear component (IEC 61966-2-1), the inverse of [`srgbToLinear`]. */
export function linearToSrgb(c: number): number {
  return c <= LINEAR_LINEAR_LIMIT ? c * SRGB_LINEAR_SLOPE : (1 + SRGB_OFFSET) * c ** (1 / SRGB_GAMMA) - SRGB_OFFSET;
}

/** The linear colour of an sRGB colour. */
export function linearColor(c: Vec3): Vec3 {
  return [srgbToLinear(c[0]), srgbToLinear(c[1]), srgbToLinear(c[2])];
}

/** The sRGB colour of a linear colour. */
export function srgbColor(c: Vec3): Vec3 {
  return [linearToSrgb(c[0]), linearToSrgb(c[1]), linearToSrgb(c[2])];
}

/** The weights of the linear components of a colour in its luminance (ITU-R BT.709). */
export const LUMINANCE_WEIGHTS: Vec3 = [0.2126, 0.7152, 0.0722];

/** The relative luminance of an sRGB colour: 0 for black, 1 for white. */
export function luminance(c: Vec3): number {
  return dot(linearColor(c), LUMINANCE_WEIGHTS);
}

/** The reflectance at normal incidence of a dielectric with index of refraction `ior` against air (Fresnel). */
export function normalReflectance(ior: number): number {
  return ((ior - 1) / (ior + 1)) ** 2;
}

/**
 * The linear colour of a packed sRGB colour, as a look stores it: e.g. a tint of the library or a colour the user typed.
 */
export function linearOfPacked(packed: number): [number, number, number] {
  const [r, g, b] = linearColor(rgb(packed));
  return [r, g, b];
}

/** The packed sRGB colour of a linear colour, e.g. a look's stored colour for a colour input. */
export function packedOfLinear(c: Vec3): number {
  return packRgb(srgbColor(c));
}
