// The library of looks the faces can be shown in (prints, metals, machined metals, plastics, glass and others), the
// properties each look lets the user set, and the resolution of a stored look into the parameters the shading reads:
// one record of the look table per distinct look. A look is optics only, no physical material: the kernel stores it
// as a key of this library with the settings the user chose, and the viewer alone gives it its meaning.
import type { BuildDirection, Look, LookAxis, LookAxisKind, LookGroup, LookId, LookProperties, Vec3 } from '../api';
import { check } from '../bug';
import { linearOfPacked, normalReflectance, packedOfLinear, packRgb, srgbColor } from './materials';

/**
 * The surface patterns of the looks, each drawn by the shading from the position on the face: grains of a blasted or
 * cast surface, brushing streaks, the layers of the three printing processes (fused filament, resin, sintered powder),
 * the stipple of a moulded texture, a carbon weave, the passes of a milling cutter, the grooves of turning, marble
 * veins and wood grain.
 */
export type LookPattern =
  'grain' | 'brushed' | 'fdm' | 'sla' | 'sls' | 'stipple' | 'carbon' | 'milled' | 'turned' | 'marble' | 'wood';

/**
 * The number of a pattern in the look table, which the shading switches on; 0 is no pattern. The layered prints share
 * one function of the shading and tell its kind by their number.
 */
export const PATTERN_NUMBERS: Readonly<Record<LookPattern, number>> = {
  grain: 1,
  brushed: 2,
  fdm: 3,
  sla: 4,
  sls: 5,
  stipple: 6,
  carbon: 7,
  milled: 8,
  turned: 9,
  marble: 10,
  wood: 11,
};

/**
 * The parts of the shading a look may need beyond the plain physically based one, each compiled only into the variants
 * of the shading whose looks need it: the functions of the patterns (the three prints share `layers`; the stipple is a
 * grain; the sintered powder needs the grain too and the milling the brushing), a clear coat, anisotropic reflections
 * (also of every pattern that has grooves), metallic flakes and transmission (glass).
 */
export type LookFeature =
  | 'grain'
  | 'brushed'
  | 'layers'
  | 'carbon'
  | 'milled'
  | 'turned'
  | 'marble'
  | 'wood'
  | 'clearcoat'
  | 'anisotropy'
  | 'flakes'
  | 'transmission';

/** The features each pattern needs. */
const PATTERN_FEATURES: Readonly<Record<LookPattern, readonly LookFeature[]>> = {
  grain: ['grain'],
  brushed: ['brushed', 'anisotropy'],
  fdm: ['layers', 'anisotropy'],
  sla: ['layers', 'anisotropy'],
  sls: ['grain', 'layers', 'anisotropy'],
  stipple: ['grain'],
  carbon: ['carbon', 'anisotropy'],
  milled: ['milled', 'brushed', 'anisotropy'],
  turned: ['turned', 'anisotropy'],
  marble: ['marble'],
  wood: ['wood', 'anisotropy'],
};

/** The definition of a look in the library. Invariant: every number is finite and in the range its field names. */
interface LookDefinition {
  readonly group: LookGroup;
  /** The default colour, sRGB packed 0xRRGGBB; for a metal that takes no colour, its reflectance as seen. */
  readonly color: number;
  /** The colours offered for a look that takes one; none for a look of a fixed colour. */
  readonly tints?: readonly number[];
  /** A metal's measured reflectance at normal incidence, linear; none for a dielectric. */
  readonly reflectance?: Vec3;
  /** The metalness of a look that is neither metal nor dielectric (metallic paint), in [0, 1]. */
  readonly metallic?: number;
  /** The perceptual roughness, in [0, 1]. */
  readonly roughness: number;
  /** The index of refraction of a dielectric, ≥ 1. */
  readonly ior?: number;
  /** How much light scatters under the surface of a translucent plastic or stone, in [0, 1]. */
  readonly subsurface?: number;
  readonly pattern?: LookPattern;
  /** How strongly the pattern tilts the normal, about 1 for a clear relief. */
  readonly strength?: number;
  /** The size of the pattern's texture in millimetres (the flakes' size for a metallic paint). */
  readonly scale?: number;
  /** Whether `scale` is the size of flakes rather than of a texture: what the UI calls it. */
  readonly flakeScale?: boolean;
  /** How much rougher the surface is across its grooves than along them, in [0, 1]. */
  readonly anisotropy?: number;
  /** A clear coat over the look: its strength in [0, 1] and its roughness. */
  readonly clearcoat?: { readonly strength: number; readonly roughness: number };
  /** The strength of metallic flakes, in [0, 1]. */
  readonly flakes?: number;
  /** Glass: the distance in millimetres after which light has taken the colour, and the spread of the index by hue. */
  readonly transmission?: { readonly attenuation: number; readonly dispersion?: number };
  /** Anodized aluminium: the colour dyes the metal under a clear oxide. */
  readonly anodized?: boolean;
  /** A print: the default layer height in millimetres. */
  readonly layer?: number;
  /** The direction the look's pattern follows, what it means and its default. */
  readonly axis?: { readonly kind: LookAxisKind; readonly default: LookAxis };
  /** The default diameter of a milling cutter in millimetres. */
  readonly toolDiameter?: number;
}

// Measured reflectances of metals at normal incidence, linear RGB (from published spectral data, averaged over the
// bands of the primaries).
const ALUMINIUM: Vec3 = [0.913, 0.921, 0.925];
const CHROME: Vec3 = [0.62, 0.635, 0.64];
const GOLD: Vec3 = [1, 0.766, 0.336];
const COPPER: Vec3 = [0.955, 0.638, 0.538];
/** Copper under the amber lacquer of enamelled wire: darker and redder than bare copper. */
const ENAMELLED_COPPER: Vec3 = [0.86, 0.44, 0.28];
const BRASS: Vec3 = [0.91, 0.778, 0.423];
const STAINLESS: Vec3 = [0.63, 0.62, 0.6];
const STEEL: Vec3 = [0.56, 0.57, 0.58];
const CAST_IRON: Vec3 = [0.36, 0.36, 0.37];
const TITANIUM: Vec3 = [0.542, 0.497, 0.449];

// The colours offered per kind of look, sRGB: filaments, resins, powders, anodizing dyes, moulded plastics, paints,
// tinted glass, woods and stones.
const FILAMENT = [0xf4f4f0, 0x1d1d1f, 0x8b9096, 0xd3262b, 0x1c5bc4, 0xf5c400, 0x2c9a46, 0xf2721c, 0x7a3fb0, 0xe8dcc0];
const RESIN = [0x9ba1a8, 0xf0efea, 0x2a2b2e, 0xd9c28f, 0xc8d6e0];
const POWDER = [0xecebe6, 0x5a5c60, 0x26272a];
const DYES = [0xc9ccd0, 0x1f1f22, 0x1f4fa8, 0xb3202a, 0xc9962a, 0x2f7d3b, 0x6a3aa0, 0xe0661c];
const PLASTIC = [0xf2f2f0, 0x26282c, 0x8e949b, 0xc8102e, 0x0b57d0, 0xffcc00, 0x1f8f4e, 0xff6f00];
const RUBBER = [0x1c1c1d, 0x5c5f63, 0xb3261e, 0xe0e0dc];
const PAINT = [0xb8bfcc, 0x9e1b1b, 0x0d2f6e, 0xe8e8e8, 0x1a1a1a, 0xb5b7b9, 0x0f5132, 0xe25b1b, 0xdbc78c];
const GLASS = [0x3d6e8c, 0x2f6b3a, 0x6b4a2a, 0x555a60, 0x8a2533];
const ACRYLIC = [0xf4f8fa, 0xd22c2c, 0x1c5bc4, 0xf5c400, 0x2c9a46];
const WOOD = [0x8a5a34, 0x5a3a22, 0xb58a5a, 0xd9b98a, 0x9a5a36];
const MARBLE = [0xf2f0eb, 0x1b1b1d, 0x2f5446, 0xd8c3a5, 0xb9bcc0];
const CERAMIC = [0xf5f3ee, 0x1f2024, 0x2a4d7a, 0x8a3324];

/** The sRGB colour a metal's linear reflectance is seen in, packed. */
function seenAs(reflectance: Vec3): number {
  return packRgb(srgbColor(reflectance));
}

/**
 * The library. The values are those of the materials as photographed, tuned by eye in the studio light: roughness
 * from the sheen of real samples, indices of refraction from tables, texture sizes from the size of the real structure
 * (a grain of blasting is some hundredths of a millimetre, a printed layer a tenth, a growth ring of wood a few
 * millimetres).
 */
const LIBRARY: Readonly<Record<LookId, LookDefinition>> = {
  // 3D printing
  abs: {
    group: 'print',
    color: 0xf4f4f0,
    tints: FILAMENT,
    roughness: 0.42,
    ior: 1.53,
    subsurface: 0.3,
    pattern: 'fdm',
    strength: 1,
    layer: 0.2,
  },
  pla: {
    group: 'print',
    color: 0xd3262b,
    tints: FILAMENT,
    roughness: 0.3,
    ior: 1.46,
    subsurface: 0.25,
    pattern: 'fdm',
    strength: 1,
    layer: 0.2,
  },
  resin: {
    group: 'print',
    color: 0x9ba1a8,
    tints: RESIN,
    roughness: 0.28,
    ior: 1.5,
    subsurface: 0.4,
    pattern: 'sla',
    strength: 0.7,
    layer: 0.05,
  },
  sls: {
    group: 'print',
    color: 0xecebe6,
    tints: POWDER,
    roughness: 0.82,
    ior: 1.53,
    subsurface: 0.35,
    pattern: 'sls',
    scale: 0.06,
    strength: 1,
    layer: 0.1,
  },
  // Metals
  aluBlasted: {
    group: 'metal',
    color: seenAs(ALUMINIUM),
    reflectance: ALUMINIUM,
    roughness: 0.46,
    pattern: 'grain',
    scale: 0.03,
    strength: 0.8,
  },
  aluBrushed: {
    group: 'metal',
    color: seenAs(ALUMINIUM),
    reflectance: ALUMINIUM,
    roughness: 0.3,
    anisotropy: 0.75,
    pattern: 'brushed',
    scale: 0.02,
    strength: 0.35,
    axis: { kind: 'brush', default: 'x' },
  },
  aluPolished: { group: 'metal', color: seenAs(ALUMINIUM), reflectance: ALUMINIUM, roughness: 0.07 },
  anodized: {
    group: 'metal',
    color: 0x1f4fa8,
    tints: DYES,
    anodized: true,
    roughness: 0.4,
    clearcoat: { strength: 0.6, roughness: 0.3 },
    pattern: 'grain',
    scale: 0.03,
    strength: 0.6,
  },
  chrome: { group: 'metal', color: seenAs(CHROME), reflectance: CHROME, roughness: 0.025 },
  gold: { group: 'metal', color: seenAs(GOLD), reflectance: GOLD, roughness: 0.06 },
  goldMatte: {
    group: 'metal',
    color: seenAs(GOLD),
    reflectance: GOLD,
    roughness: 0.38,
    pattern: 'grain',
    scale: 0.03,
    strength: 0.6,
  },
  copper: { group: 'metal', color: seenAs(COPPER), reflectance: COPPER, roughness: 0.07 },
  copperMatte: {
    group: 'metal',
    color: seenAs(COPPER),
    reflectance: COPPER,
    roughness: 0.4,
    pattern: 'grain',
    scale: 0.03,
    strength: 0.6,
  },
  copperEnamelled: {
    group: 'metal',
    color: seenAs(ENAMELLED_COPPER),
    reflectance: ENAMELLED_COPPER,
    roughness: 0.24,
    clearcoat: { strength: 1, roughness: 0.04 },
  },
  brass: { group: 'metal', color: seenAs(BRASS), reflectance: BRASS, roughness: 0.08 },
  brassMatte: {
    group: 'metal',
    color: seenAs(BRASS),
    reflectance: BRASS,
    roughness: 0.4,
    pattern: 'grain',
    scale: 0.03,
    strength: 0.6,
  },
  stainlessBrushed: {
    group: 'metal',
    color: seenAs(STAINLESS),
    reflectance: STAINLESS,
    roughness: 0.32,
    anisotropy: 0.8,
    pattern: 'brushed',
    scale: 0.015,
    strength: 0.4,
    axis: { kind: 'brush', default: 'x' },
  },
  stainless: { group: 'metal', color: seenAs(STAINLESS), reflectance: STAINLESS, roughness: 0.08 },
  steel: {
    group: 'metal',
    color: seenAs(STEEL),
    reflectance: STEEL,
    roughness: 0.3,
    anisotropy: 0.4,
    pattern: 'brushed',
    scale: 0.05,
    strength: 0.25,
    axis: { kind: 'brush', default: 'x' },
  },
  castIron: {
    group: 'metal',
    color: seenAs(CAST_IRON),
    reflectance: CAST_IRON,
    roughness: 0.62,
    pattern: 'grain',
    scale: 0.25,
    strength: 1.1,
  },
  titanium: {
    group: 'metal',
    color: seenAs(TITANIUM),
    reflectance: TITANIUM,
    roughness: 0.36,
    pattern: 'grain',
    scale: 0.03,
    strength: 0.6,
  },
  // Machined (CNC)
  aluMilled: {
    group: 'machined',
    color: seenAs(ALUMINIUM),
    reflectance: ALUMINIUM,
    roughness: 0.2,
    anisotropy: 0.6,
    pattern: 'milled',
    scale: 0.1,
    axis: { kind: 'tool', default: 'y' },
    toolDiameter: 20,
  },
  steelMilled: {
    group: 'machined',
    color: seenAs(STEEL),
    reflectance: STEEL,
    roughness: 0.24,
    anisotropy: 0.55,
    pattern: 'milled',
    scale: 0.12,
    axis: { kind: 'tool', default: 'y' },
    toolDiameter: 16,
  },
  stainlessMilled: {
    group: 'machined',
    color: seenAs(STAINLESS),
    reflectance: STAINLESS,
    roughness: 0.22,
    anisotropy: 0.55,
    pattern: 'milled',
    scale: 0.1,
    axis: { kind: 'tool', default: 'y' },
    toolDiameter: 12,
  },
  aluTurned: {
    group: 'machined',
    color: seenAs(ALUMINIUM),
    reflectance: ALUMINIUM,
    roughness: 0.16,
    anisotropy: 0.7,
    pattern: 'turned',
    scale: 0.08,
    axis: { kind: 'turn', default: 'y' },
  },
  brassTurned: {
    group: 'machined',
    color: seenAs(BRASS),
    reflectance: BRASS,
    roughness: 0.14,
    anisotropy: 0.7,
    pattern: 'turned',
    scale: 0.06,
    axis: { kind: 'turn', default: 'y' },
  },
  steelTurned: {
    group: 'machined',
    color: seenAs(STAINLESS),
    reflectance: STAINLESS,
    roughness: 0.18,
    anisotropy: 0.7,
    pattern: 'turned',
    scale: 0.1,
    axis: { kind: 'turn', default: 'y' },
  },
  // Plastics and coatings
  plasticGlossy: { group: 'plastic', color: 0xc8102e, tints: PLASTIC, roughness: 0.06, ior: 1.5, subsurface: 0.15 },
  plasticMatte: {
    group: 'plastic',
    color: 0x26282c,
    tints: PLASTIC,
    roughness: 0.5,
    ior: 1.5,
    subsurface: 0.1,
    pattern: 'stipple',
    scale: 0.22,
    strength: 0.7,
  },
  rubber: {
    group: 'plastic',
    color: 0x1c1c1d,
    tints: RUBBER,
    roughness: 0.78,
    ior: 1.52,
    pattern: 'stipple',
    scale: 0.04,
    strength: 0.4,
  },
  carpaint: {
    group: 'plastic',
    color: 0x9e1b1b,
    tints: PAINT,
    metallic: 0.85,
    roughness: 0.42,
    clearcoat: { strength: 1, roughness: 0.03 },
    flakes: 1,
    scale: 0.03,
    flakeScale: true,
  },
  carbon: {
    group: 'plastic',
    color: 0x1b1c1e,
    roughness: 0.34,
    ior: 1.55,
    clearcoat: { strength: 1, roughness: 0.04 },
    pattern: 'carbon',
    scale: 2,
    strength: 1,
    anisotropy: 0.6,
  },
  // Glass. A tinted glass or acrylic takes its colour over about the thickness of a part (25 and 15 mm): a part of that
  // thickness shows the tint chosen, a thicker one deepens it, and none turns black, as the tints are dark already.
  glass: { group: 'glass', color: 0xe3efe8, roughness: 0, ior: 1.52, transmission: { attenuation: 120 } },
  glassTinted: {
    group: 'glass',
    color: 0x3d6e8c,
    tints: GLASS,
    roughness: 0,
    ior: 1.52,
    transmission: { attenuation: 25 },
  },
  glassFrosted: {
    group: 'glass',
    color: 0xeef3f4,
    roughness: 0.3,
    ior: 1.52,
    transmission: { attenuation: 80 },
    pattern: 'grain',
    scale: 0.02,
    strength: 0.4,
  },
  diamond: {
    group: 'glass',
    color: 0xffffff,
    roughness: 0,
    ior: 2.42,
    transmission: { attenuation: 2000, dispersion: 0.05 },
  },
  acrylic: {
    group: 'glass',
    color: 0xf4f8fa,
    tints: ACRYLIC,
    roughness: 0,
    ior: 1.49,
    transmission: { attenuation: 15 },
  },
  // Others
  marble: {
    group: 'other',
    color: 0xf2f0eb,
    tints: MARBLE,
    roughness: 0.07,
    ior: 1.55,
    subsurface: 0.35,
    pattern: 'marble',
    scale: 30,
    axis: { kind: 'veins', default: 'x' },
  },
  wood: {
    group: 'other',
    color: 0x8a5a34,
    tints: WOOD,
    roughness: 0.5,
    ior: 1.5,
    clearcoat: { strength: 0.85, roughness: 0.12 },
    anisotropy: 0.25,
    pattern: 'wood',
    scale: 2.4,
    axis: { kind: 'grain', default: 'x' },
  },
  ceramic: {
    group: 'other',
    color: 0xf5f3ee,
    tints: CERAMIC,
    roughness: 0.3,
    ior: 1.5,
    clearcoat: { strength: 1, roughness: 0.05 },
    subsurface: 0.3,
  },
  paint: { group: 'other', color: 0xb8bfcc, tints: PAINT, roughness: 0.1, ior: 1.5 },
};

/** The looks in the order of the library: by group, as the UI offers them. */
export const LOOK_IDS: readonly LookId[] = Object.keys(LIBRARY).filter((key): key is LookId => key in LIBRARY);

/** The groups of the library, in the order the UI offers them. */
export const LOOK_GROUPS: readonly LookGroup[] = ['print', 'metal', 'machined', 'plastic', 'glass', 'other'];

/** Whether a stored material names a look of the library. */
export function isLookId(material: string): material is LookId {
  return Object.hasOwn(LIBRARY, material);
}

/** The definition of a look; an unknown material is shown as paint (see [`resolveLook`]). */
function definitionOf(material: string): LookDefinition {
  return isLookId(material) ? LIBRARY[material] : LIBRARY.paint;
}

/** A look of the library with every setting at the library's default. */
export function plainLook(material: string): Look {
  return {
    material,
    color: null,
    roughness: null,
    layer: null,
    buildDirection: null,
    axis: null,
    toolDiameter: null,
    scale: null,
  };
}

/** The look of the faces of a solid without an appearance: a glossy paint in a cool light grey. */
export const DEFAULT_SOLID_LOOK: Look = { ...plainLook('paint'), color: linearOfPacked(0xb8bfcc) };

/** The look of the faces of a sheet without an appearance: the same paint in a pale ochre, apart from the solids. */
export const DEFAULT_SHEET_LOOK: Look = { ...plainLook('paint'), color: linearOfPacked(0xdbc78c) };

/** The build direction of a print until the user chooses one: up the y axis, the up of most printers' parts. */
export const DEFAULT_BUILD_DIRECTION: BuildDirection = 'plusY';

/** The world directions of the build directions. */
const BUILD_DIRECTIONS: Readonly<Record<BuildDirection, Vec3>> = {
  plusX: [1, 0, 0],
  minusX: [-1, 0, 0],
  plusY: [0, 1, 0],
  minusY: [0, -1, 0],
  plusZ: [0, 0, 1],
  minusZ: [0, 0, -1],
};

/** The world directions of the axes. */
const AXES: Readonly<Record<LookAxis, Vec3>> = { x: [1, 0, 0], y: [0, 1, 0], z: [0, 0, 1] };

/**
 * What a look lets the user set, for the properties of the appearance dialog.
 *
 * # Cost
 * Constant; an allocation for the result.
 */
export function lookProperties(id: LookId): LookProperties {
  const d = LIBRARY[id];
  return {
    group: d.group,
    color: d.color,
    tints: d.tints ?? null,
    layer: d.layer ?? null,
    axis: d.axis ?? null,
    toolDiameter: d.toolDiameter ?? null,
    scale: d.scale === undefined ? null : { size: d.scale, label: d.flakeScale === true ? 'flakeSize' : 'textureSize' },
    roughness: d.roughness,
  };
}

/** The smallest layer height a print is drawn with, in millimetres: finer layers would only flicker. */
export const MIN_LAYER_HEIGHT = 0.005;

/** The smallest diameter of a milling cutter, in millimetres: the passes of a smaller one would only flicker. */
export const MIN_TOOL_DIAMETER = 0.5;

/** The colour a look shows in, sRGB packed: the chosen one where the look takes one, else the library's. */
export function lookColor(look: Look): number {
  const d = definitionOf(look.material);
  return d.tints !== undefined && look.color !== null ? packedOfLinear(look.color) : d.color;
}

/**
 * The look after the user picked another material in the library: the settings both looks share carry over (the
 * colour within the same group if both take one, layer and build direction between prints, the axis between looks
 * whose axis means the same, the cutter between milled looks); roughness and texture size start from the new look's.
 */
export function switchLook(previous: Look, material: LookId): Look {
  const from = definitionOf(previous.material);
  const to = LIBRARY[material];
  const printed = from.layer !== undefined && to.layer !== undefined;
  return {
    ...plainLook(material),
    color: from.tints !== undefined && to.tints !== undefined && from.group === to.group ? previous.color : null,
    layer: printed ? previous.layer : null,
    buildDirection: printed ? previous.buildDirection : null,
    axis: from.axis !== undefined && to.axis?.kind === from.axis.kind ? previous.axis : null,
    toolDiameter: from.toolDiameter !== undefined && to.toolDiameter !== undefined ? previous.toolDiameter : null,
  };
}

/** The parameters of a look as the shading reads them. Invariant: as for the fields of `LookDefinition`. */
export interface ResolvedLook {
  /** The diffuse colour of a dielectric or the reflectance of a metal, linear. */
  readonly base: Vec3;
  readonly metallic: number;
  readonly roughness: number;
  /** The reflectance of a dielectric at normal incidence. */
  readonly reflectance: number;
  readonly clearcoat: number;
  readonly clearcoatRoughness: number;
  /** 1 for glass, else 0. */
  readonly transmission: number;
  readonly ior: number;
  /** The distance in millimetres after which light in a glass has taken `attenuationColor`; 0 for none. */
  readonly attenuationDistance: number;
  readonly attenuationColor: Vec3;
  readonly dispersion: number;
  readonly subsurface: number;
  readonly flakes: number;
  /** The number of the pattern (see [`PATTERN_NUMBERS`]), 0 for none. */
  readonly pattern: number;
  /** The texture size in millimetres, 0 for a look without texture. */
  readonly scale: number;
  readonly strength: number;
  readonly anisotropy: number;
  /** The direction of the pattern (build direction, brushing, tool or turning axis, grain, veins), a unit vector. */
  readonly direction: Vec3;
  /** The layer height of a print, the tow width of a carbon weave, else 0; millimetres. */
  readonly layer: number;
  readonly toolDiameter: number;
  /** The parts of the shading the look needs, sorted. */
  readonly features: readonly LookFeature[];
}

/**
 * The roughness up to which a glass is smooth: the image behind it is read sharp; a rougher glass reads it blurred,
 * from the mip levels of the image, which are made only while such a glass is shown.
 */
export const SMOOTH_GLASS_ROUGHNESS = 0.02;

/** The index of refraction of looks that name none: that of paints and most plastics. */
const DEFAULT_IOR = 1.5;

/** The roughness of a clear coat that names none: a glossy lacquer. */
const DEFAULT_CLEARCOAT_ROUGHNESS = 0.05;

/** The diameter of a milling cutter for looks that are not milled, in millimetres; read by no pattern. */
const UNUSED_TOOL_DIAMETER = 20;

/** The ratio of the largest to the smallest texture size the user may choose, each way from the library's: 2⁶. */
export const SCALE_RANGE = 64;

/**
 * The parameters of a stored look. A material the library does not know (a look of a later version, or of the effects
 * not ported) is shown as paint in the look's colour; settings the look does not take are ignored, and numbers out of
 * range are clamped to it (the kernel validates what it stores; the viewer must still draw every value it is sent).
 *
 * # Cost
 * Constant; a few allocations.
 */
export function resolveLook(look: Look): ResolvedLook {
  const d = definitionOf(look.material);
  const color = d.tints !== undefined && look.color !== null ? look.color : linearOfPacked(d.color);
  const metallic = d.reflectance !== undefined || d.anodized === true ? 1 : (d.metallic ?? 0);
  // Anodized aluminium: the dye tints the metal under the clear oxide.
  const base: Vec3 =
    d.anodized === true
      ? [color[0] * ALUMINIUM[0], color[1] * ALUMINIUM[1], color[2] * ALUMINIUM[2]]
      : (d.reflectance ?? color);
  const ior = d.ior ?? DEFAULT_IOR;
  const scale =
    d.scale === undefined ? 0 : clampPositive(look.scale ?? d.scale, d.scale / SCALE_RANGE, d.scale * SCALE_RANGE);
  const printed = d.layer !== undefined;
  const direction = printed
    ? BUILD_DIRECTIONS[look.buildDirection ?? DEFAULT_BUILD_DIRECTION]
    : AXES[look.axis ?? d.axis?.default ?? 'x'];
  const features = new Set<LookFeature>(d.pattern === undefined ? [] : PATTERN_FEATURES[d.pattern]);
  if (d.clearcoat !== undefined) features.add('clearcoat');
  if (d.anisotropy !== undefined) features.add('anisotropy');
  if (d.flakes !== undefined) features.add('flakes');
  if (d.transmission !== undefined) features.add('transmission');
  let layer = 0;
  if (printed) {
    layer = Math.max(MIN_LAYER_HEIGHT, finiteOr(look.layer, d.layer ?? MIN_LAYER_HEIGHT));
  } else if (d.pattern === 'carbon') {
    layer = scale;
  }
  return {
    base,
    metallic,
    roughness: clampUnit(look.roughness ?? d.roughness),
    reflectance: normalReflectance(ior),
    clearcoat: d.clearcoat?.strength ?? 0,
    clearcoatRoughness: d.clearcoat?.roughness ?? DEFAULT_CLEARCOAT_ROUGHNESS,
    transmission: d.transmission === undefined ? 0 : 1,
    ior,
    attenuationDistance: d.transmission?.attenuation ?? 0,
    attenuationColor: d.transmission === undefined ? [1, 1, 1] : color,
    dispersion: d.transmission?.dispersion ?? 0,
    subsurface: d.subsurface ?? 0,
    flakes: d.flakes ?? 0,
    pattern: d.pattern === undefined ? 0 : PATTERN_NUMBERS[d.pattern],
    scale,
    strength: d.strength ?? 0,
    anisotropy: d.anisotropy ?? 0,
    direction,
    layer,
    toolDiameter: Math.max(MIN_TOOL_DIAMETER, finiteOr(look.toolDiameter, d.toolDiameter ?? UNUSED_TOOL_DIAMETER)),
    features: [...features].toSorted(),
  };
}

/** A value, or the fallback if it is absent or not finite. */
function finiteOr(value: number | null, fallback: number): number {
  return value !== null && Number.isFinite(value) ? value : fallback;
}

/** A value clamped to [0, 1]; 0 for one that is not finite. */
function clampUnit(value: number): number {
  return Number.isFinite(value) ? Math.min(1, Math.max(0, value)) : 0;
}

/** A value clamped to [low, high]; `low` for one that is not finite. */
function clampPositive(value: number, low: number, high: number): number {
  return Number.isFinite(value) ? Math.min(high, Math.max(low, value)) : low;
}

/** Texels of a record of the look table, each of four floats. */
export const LOOK_TEXELS = 7;

/** Floats of a record of the look table. */
export const LOOK_FLOATS = LOOK_TEXELS * 4;

/**
 * Writes a look's record into the look table at `offset` (see [`LOOK_TEXELS`]), as the shading reads it texel by
 * texel: base and metalness; roughness, dielectric reflectance, clear coat and its roughness; transmission, index of
 * refraction, attenuation distance and subsurface scattering; attenuation colour and flakes; pattern, texture size,
 * strength and anisotropy; direction and layer; tool diameter and dispersion.
 *
 * # Preconditions
 * `out` holds `offset + LOOK_FLOATS` floats.
 */
export function packLook(look: ResolvedLook, out: Float32Array, offset: number): void {
  check(out.length >= offset + LOOK_FLOATS, 'look table too short for the record');
  out.set(
    [
      ...look.base,
      look.metallic,
      look.roughness,
      look.reflectance,
      look.clearcoat,
      look.clearcoatRoughness,
      look.transmission,
      look.ior,
      look.attenuationDistance,
      look.subsurface,
      ...look.attenuationColor,
      look.flakes,
      look.pattern,
      look.scale,
      look.strength,
      look.anisotropy,
      ...look.direction,
      look.layer,
      look.toolDiameter,
      look.dispersion,
      0,
      0,
    ],
    offset,
  );
}

/** The keys of the looks asked for, by look: a look is an immutable value, so its key never changes. */
const LOOK_KEYS = new WeakMap<Look, string>();

/**
 * A key that is the same for two looks exactly when they store the same settings.
 *
 * # Cost
 * Constant; the key of a look object is made once and kept as long as the object lives.
 */
export function lookKey(look: Look): string {
  let key = LOOK_KEYS.get(look);
  if (key === undefined) {
    key = settingsKey(look);
    LOOK_KEYS.set(look, key);
  }
  return key;
}

/** The key of a look's settings, see [`lookKey`]. */
function settingsKey(look: Look): string {
  return JSON.stringify([
    look.material,
    look.color ?? null,
    look.roughness ?? null,
    look.layer ?? null,
    look.buildDirection ?? null,
    look.axis ?? null,
    look.toolDiameter ?? null,
    look.scale ?? null,
  ]);
}

/** The key of the variant of the shading that draws looks with these features: the features sorted, joined. */
export function featureKey(features: Iterable<LookFeature>): string {
  return [...new Set(features)].toSorted().join(',');
}

/** The row of the default look of solids in every look table. */
export const SOLID_LOOK_ROW = 0;

/** The row of the default look of sheets in every look table. */
export const SHEET_LOOK_ROW = 1;

/**
 * The looks of a view, one record each, as the look table holds them: the defaults of solids and sheets first (rows
 * [`SOLID_LOOK_ROW`] and [`SHEET_LOOK_ROW`]), then every distinct look given, in their order. Invariant: `data` holds
 * `rows` records; `rowOf` names a row for every look given and for the defaults.
 */
export class LookTable {
  readonly data: Float32Array<ArrayBuffer>;
  /** The key of the variant of the shading that draws every look of the table (see [`featureKey`]). */
  readonly features: string;
  /** Whether a look of the table is a glass, which the frame draws in a pass of its own. */
  readonly transmissive: boolean;
  /** Whether a glass of the table is rough (see [`SMOOTH_GLASS_ROUGHNESS`]): the image behind needs mip levels. */
  readonly roughGlass: boolean;
  private readonly rows = new Map<string, number>();

  /**
   * Resolves and packs the looks.
   *
   * # Cost
   * O(n) for n looks; one record of [`LOOK_FLOATS`] floats per distinct look.
   */
  constructor(looks: Iterable<Look>) {
    const resolved: ResolvedLook[] = [];
    for (const look of [DEFAULT_SOLID_LOOK, DEFAULT_SHEET_LOOK, ...looks]) {
      const key = lookKey(look);
      if (!this.rows.has(key)) {
        this.rows.set(key, resolved.length);
        resolved.push(resolveLook(look));
      }
    }
    this.data = new Float32Array(resolved.length * LOOK_FLOATS);
    resolved.forEach((look, row) => {
      packLook(look, this.data, row * LOOK_FLOATS);
    });
    this.features = featureKey(resolved.flatMap((look) => look.features));
    this.transmissive = resolved.some((look) => look.transmission > 0);
    this.roughGlass = resolved.some((look) => look.transmission > 0 && look.roughness > SMOOTH_GLASS_ROUGHNESS);
  }

  /** The number of records. */
  get count(): number {
    return this.rows.size;
  }

  /**
   * The row of a look.
   *
   * # Preconditions
   * The look was given to the constructor (or stores the same settings as one that was).
   *
   * # Errors
   * Throws `ViewerBug` for another look.
   */
  rowOf(look: Look): number {
    const row = this.rows.get(lookKey(look));
    check(row !== undefined, `look ${look.material} is not in the table`);
    return row;
  }
}
