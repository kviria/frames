/**
 * Core geometric primitives, directional vocabularies, and the 4-way
 * epistemic result union shared across every `@kviria/frames` module.
 */

/** WGS-84 geographic coordinate in decimal degrees. */
export type GeoPoint = {
  readonly lat: number;
  readonly lng: number;
};

/** Local metric Cartesian coordinate (`+x` East, `+y` North, meters). */
export type PlanarPoint = {
  readonly x: number;
  readonly y: number;
};

/** Ordered sequence of WGS-84 vertices forming a polyline. */
export type GeoPolyline = readonly GeoPoint[];

/** Ordered sequence of local planar metric vertices forming a polyline. */
export type PlanarPolyline = readonly PlanarPoint[];

/** 8-sector absolute compass directions, ordered clockwise from true North. */
export const COMPASS_8 = [
  "north",
  "northeast",
  "east",
  "southeast",
  "south",
  "southwest",
  "west",
  "northwest",
] as const;
export type Compass8 = (typeof COMPASS_8)[number];

/** 8-sector egocentric directions centered on observer heading, ordered clockwise. */
export const SECTORS_8 = [
  "ahead",
  "ahead-right",
  "right",
  "behind-right",
  "behind",
  "behind-left",
  "left",
  "ahead-left",
] as const;
export type Sector8 = (typeof SECTORS_8)[number];

/** 4-way coarse egocentric or intrinsic directions. */
export type CoarseSector = "ahead" | "right" | "behind" | "left";

/** Reasons why a valid spatial question cannot be resolved cleanly beyond tolerance. */
export type AmbiguousReason = "too_close" | "cone_boundary" | "tie";

/** Reasons why geometry proves a spatial question is not well-defined here. */
export type IllPosedReason =
  | "on_line"
  | "in_median"
  | "street_on_both_sides"
  | "vertex_disagreement"
  | "invalid_heading";

/** Reasons why the required geometric inputs are absent or out of reach. */
export type NoBasisReason =
  | "no_geometry"
  | "out_of_reach"
  | "no_crossings"
  | "no_corridor";

/**
 * Uniform 4-way epistemic return type distinguishing grounded answers (`ok`)
 * from boundary/proximity ambiguity (`ambiguous`), geometric impossibility
 * (`ill_posed`), and missing/distant geometry (`no_basis`).
 */
export type EpistemicResult<T> =
  | { readonly kind: "ok"; readonly value: T }
  | { readonly kind: "ambiguous"; readonly reason: AmbiguousReason }
  | { readonly kind: "ill_posed"; readonly reason: IllPosedReason }
  | { readonly kind: "no_basis"; readonly reason: NoBasisReason };

/** Construct an `ok` epistemic result. */
export function ok<T>(value: T): EpistemicResult<T> {
  return { kind: "ok", value };
}

/** Construct an `ambiguous` epistemic result. */
export function ambiguous(reason: AmbiguousReason): EpistemicResult<never> {
  return { kind: "ambiguous", reason };
}

/** Construct an `ill_posed` epistemic result. */
export function illPosed(reason: IllPosedReason): EpistemicResult<never> {
  return { kind: "ill_posed", reason };
}

/** Construct a `no_basis` epistemic result. */
export function noBasis(reason: NoBasisReason): EpistemicResult<never> {
  return { kind: "no_basis", reason };
}
