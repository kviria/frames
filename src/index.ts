/**
 * `@kviria/frames` — Zero-dependency qualitative spatial reference frames,
 * divided-carriageway corridor algebra, Freksa/Frank directional cones,
 * RCC-8 barrier separation, and Spatial Scene Graph / Graph-REG engine.
 */

import {
  classifyEgocentric,
  classifyEgocentricPlanar,
  inDirection,
  inDirectionPlanar,
  type EgocentricClassification,
  type EgocentricOptions,
  type PlanarEgocentricOptions,
} from "./egocentric.js";
import { normalizeHeading } from "./plane.js";
import { resolveVisibility, type VisibilityInput, type VisibilityLabel } from "./scene.js";
import {
  illPosed,
  ok,
  type CoarseSector,
  type EpistemicResult,
  type GeoPoint,
  type PlanarPoint,
  type Sector8,
} from "./types.js";

export * from "./types.js";
export * from "./plane.js";
export * from "./linear.js";
export * from "./side.js";
export * from "./egocentric.js";
export * from "./corner.js";
export * from "./barrier.js";
export * from "./scene.js";

/** Filter parameters for `composeWithVisibility` / `composeWithVisibilityPlanar`. */
export type VisibilityCompositionFilter = {
  /** Optional directional predicate (`ahead`, `right`, `ahead-right`, etc.). */
  readonly direction?: CoarseSector | Sector8;
  /** Include targets classified as `"visible_above_skyline"` (default `true`). */
  readonly includeAboveSkyline?: boolean;
  /** Exclude `"occluded"` targets (default `true`). */
  readonly requireVisible?: boolean;
};

/** Target enriched with both visibility classification and egocentric frame. */
export type ComposedVisibilityTarget<T> = {
  readonly item: T;
  readonly id: string;
  readonly visibility: VisibilityLabel;
  readonly egocentric: EgocentricClassification;
};

function visibilitySortRank(v: VisibilityLabel): number {
  if (v === "directly_visible") return 0;
  if (v === "visible_above_skyline") return 1;
  return 2;
}

/**
 * Pure, dependency-free bridge composing egocentric directional framing with
 * visibility output from an external 2D/2.5D sightline engine (e.g. `visible ∩ ahead-right`).
 */
export function composeWithVisibility<T extends { readonly id: string; readonly location: GeoPoint }>(
  targets: readonly T[],
  egocentric: {
    readonly observer: GeoPoint;
    readonly headingDeg: number;
    readonly options?: EgocentricOptions;
  },
  visibility: VisibilityInput,
  filter?: VisibilityCompositionFilter,
): EpistemicResult<ComposedVisibilityTarget<T>[]> {
  if (normalizeHeading(egocentric.headingDeg) === null) {
    return illPosed("invalid_heading");
  }

  const requireVisible = filter?.requireVisible ?? true;
  const includeAboveSkyline = filter?.includeAboveSkyline ?? true;
  const matched: ComposedVisibilityTarget<T>[] = [];

  for (let i = 0; i < targets.length; i += 1) {
    const item = targets[i]!;
    const vis = resolveVisibility(visibility, item.id);
    if (requireVisible && vis === "occluded") continue;
    if (requireVisible && !includeAboveSkyline && vis === "visible_above_skyline") continue;

    if (filter?.direction !== undefined) {
      const dirCheck = inDirection(
        egocentric.observer,
        egocentric.headingDeg,
        item.location,
        filter.direction,
        egocentric.options,
      );
      if (dirCheck.kind !== "ok" || !dirCheck.value) continue;

      const cls = classifyEgocentric(egocentric.observer, egocentric.headingDeg, item.location, {
        ...egocentric.options,
        boundaryToleranceDeg: 0,
      });
      if (cls.kind !== "ok") continue;
      matched.push({ item, id: item.id, visibility: vis, egocentric: cls.value });
    } else {
      const cls = classifyEgocentric(
        egocentric.observer,
        egocentric.headingDeg,
        item.location,
        egocentric.options,
      );
      if (cls.kind !== "ok") continue;
      matched.push({ item, id: item.id, visibility: vis, egocentric: cls.value });
    }
  }

  matched.sort((a, b) => {
    const vr = visibilitySortRank(a.visibility) - visibilitySortRank(b.visibility);
    if (vr !== 0) return vr;
    if (a.egocentric.distanceM !== b.egocentric.distanceM) {
      return a.egocentric.distanceM - b.egocentric.distanceM;
    }
    return a.id < b.id ? -1 : a.id > b.id ? 1 : 0;
  });

  return ok(matched);
}

/** Planar counterpart of `composeWithVisibility` for Cartesian targets. */
export function composeWithVisibilityPlanar<
  T extends { readonly id: string; readonly point: PlanarPoint },
>(
  targets: readonly T[],
  egocentric: {
    readonly observer: PlanarPoint;
    readonly headingDeg: number;
    readonly options?: PlanarEgocentricOptions;
  },
  visibility: VisibilityInput,
  filter?: VisibilityCompositionFilter,
): EpistemicResult<ComposedVisibilityTarget<T>[]> {
  if (normalizeHeading(egocentric.headingDeg) === null) {
    return illPosed("invalid_heading");
  }

  const requireVisible = filter?.requireVisible ?? true;
  const includeAboveSkyline = filter?.includeAboveSkyline ?? true;
  const matched: ComposedVisibilityTarget<T>[] = [];

  for (let i = 0; i < targets.length; i += 1) {
    const item = targets[i]!;
    const vis = resolveVisibility(visibility, item.id);
    if (requireVisible && vis === "occluded") continue;
    if (requireVisible && !includeAboveSkyline && vis === "visible_above_skyline") continue;

    if (filter?.direction !== undefined) {
      const dirCheck = inDirectionPlanar(
        egocentric.observer,
        egocentric.headingDeg,
        item.point,
        filter.direction,
        egocentric.options,
      );
      if (dirCheck.kind !== "ok" || !dirCheck.value) continue;

      const cls = classifyEgocentricPlanar(egocentric.observer, egocentric.headingDeg, item.point, {
        ...egocentric.options,
        boundaryToleranceDeg: 0,
      });
      if (cls.kind !== "ok") continue;
      matched.push({ item, id: item.id, visibility: vis, egocentric: cls.value });
    } else {
      const cls = classifyEgocentricPlanar(
        egocentric.observer,
        egocentric.headingDeg,
        item.point,
        egocentric.options,
      );
      if (cls.kind !== "ok") continue;
      matched.push({ item, id: item.id, visibility: vis, egocentric: cls.value });
    }
  }

  matched.sort((a, b) => {
    const vr = visibilitySortRank(a.visibility) - visibilitySortRank(b.visibility);
    if (vr !== 0) return vr;
    if (a.egocentric.distanceM !== b.egocentric.distanceM) {
      return a.egocentric.distanceM - b.egocentric.distanceM;
    }
    return a.id < b.id ? -1 : a.id > b.id ? 1 : 0;
  });

  return ok(matched);
}
