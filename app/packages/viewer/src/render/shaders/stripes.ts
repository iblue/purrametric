// GLSL of patterns that repeat along a value on a surface (the stripes of a zebra, lines of equal height, bands): how
// much of a pixel each covers. The patterns are averaged over the pixel exactly instead of being softened over a fixed
// share of themselves, so that their edges are one pixel wide at every zoom, and a pattern finer than the pixels turns
// into its average instead of flickering.

/**
 * The averages over a pixel. `x` is the value counted in repeats of the pattern, `footprint` how much `x` changes over
 * the pixel, taken across the pattern.
 *
 * `pulseCover(x, share, footprint)` is the share of the pixel that pulses cover, one centred on every whole number and
 * each `share` of a repeat wide.
 *
 * `averageFloor(x, footprint)` is the mean of floor(x) over the pixel: the number of the band `x` lies in, going over
 * into the next one within a pixel around the whole numbers.
 *
 * Where a pixel meets at most one edge of the pattern, both follow from the distance to that edge, which keeps its
 * digits however small the footprint is; elsewhere from the integral of the pattern over the pixel.
 *
 * # Preconditions
 * `share` lies in [0, 1]; `footprint` is not negative. A footprint of 0 gives the pattern at the point itself.
 */
export const PATTERN_COVER = `
// The least footprint, against a division by zero: far below any a screen shows.
const float MIN_FOOTPRINT = 1e-20;
// The integral from 0 to x of pulses that start at every whole number.
float pulseIntegral(float x, float share) {
  return floor(x) * share + min(fract(x), share);
}
float pulseCover(float x, float share, float footprint) {
  float width = max(footprint, MIN_FOOTPRINT);
  float offCentre = x - floor(x + 0.5);
  if (width <= min(share, 1.0 - share)) return clamp(0.5 + (0.5 * share - abs(offCentre)) / width, 0.0, 1.0);
  float fromStart = offCentre + 0.5 * share;
  float covered = pulseIntegral(fromStart + 0.5 * width, share) - pulseIntegral(fromStart - 0.5 * width, share);
  return clamp(covered / width, 0.0, 1.0);
}
// The integral from 0 to x of floor.
float floorIntegral(float x) {
  float whole = floor(x);
  return whole * x - 0.5 * whole * (whole + 1.0);
}
float averageFloor(float x, float footprint) {
  float width = max(footprint, MIN_FOOTPRINT);
  float edge = floor(x + 0.5);
  float offEdge = x - edge;
  if (width <= 1.0) return edge - 1.0 + clamp(0.5 + offEdge / width, 0.0, 1.0);
  return edge + (floorIntegral(offEdge + 0.5 * width) - floorIntegral(offEdge - 0.5 * width)) / width;
}
`;
