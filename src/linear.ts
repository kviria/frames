/**
 * ISO 19148 linear referencing along street polylines, block bounding
 * intervals, nearest ahead/behind block ends, and co-located row grouping.
 */

import { createTangentPlane, isValidPlanarPoint, project, projectPolyline, type TangentPlane } from "./plane.js";
import type { GeoPoint, GeoPolyline, PlanarPoint, PlanarPolyline } from "./types.js";

/** Default maximum perpendicular distance from a centerline to attach a crossing or point (meters). */
export const DEFAULT_LINEAR_MAX_OFFSET_M = 80;

/** Points closer than this along a street centerline belong to one row position (meters). */
export const COLOCATED_DOORS_M = 1;

/** Result of locating a point along a polyline run (ISO 19148 linear measure). */
export type LinearLocation = {
  /**
   * Distance in meters along the run from its first vertex.
   * Negative before the start vertex and greater than `totalLengthM` past the end vertex.
   */
  readonly s: number;
  /** Total metric length of the polyline run. */
  readonly totalLengthM: number;
  /** Clamped Euclidean distance from the query point to the nearest point on the run (meters). */
  readonly perpendicularDistM: number;
  /** Index `i` of the nearest non-degenerate segment `[run[i], run[i + 1]]`. */
  readonly segmentIndex: number;
  /** True when the point projected past the first or last usable segment and `s` was extrapolated. */
  readonly extrapolated: boolean;
  /** Closest point on the polyline run (clamped to `[0, 1]` on `segmentIndex`). */
  readonly projected: PlanarPoint;
};

/** Planar crossing point reference for block bounds and block ends. */
export type PlanarCrossingRef = {
  readonly id: string;
  readonly point: PlanarPoint;
  readonly streets?: readonly string[];
};

/** WGS-84 crossing point reference for block bounds and block ends. */
export type GeoCrossingRef = {
  readonly id: string;
  readonly location: GeoPoint;
  readonly streets?: readonly string[];
};

/** Nearest lower and upper crossing positions bounding a linear position `s`. */
export type BlockBounds<C = PlanarCrossingRef> = {
  readonly lowerS: number | null;
  readonly upperS: number | null;
  readonly lowerCrossing?: C;
  readonly upperCrossing?: C;
};

/** Nearest crossings ahead (`>= s`) and behind (`< s`) along a polyline run. */
export type BlockEndsResult<C = PlanarCrossingRef> = {
  readonly ahead?: {
    readonly crossing: C;
    readonly s: number;
    readonly distanceAlongM: number;
  };
  readonly behind?: {
    readonly crossing: C;
    readonly s: number;
    readonly distanceAlongM: number;
  };
};

/** Options for `blockBounds` / `blockEnds`. */
export type BlockLinearOptions = {
  /** Maximum perpendicular distance from the run for a crossing to count (default `80` m). */
  readonly maxOffsetM?: number;
  /** Exclusion margin around `s` so a crossing sitting at `s` does not collapse the block (default `0.5` m for `blockBounds`, `0` m for `blockEnds`). */
  readonly marginM?: number;
};

/** Total metric length of a planar polyline. */
export function polylineLengthM(run: PlanarPolyline): number {
  let total = 0;
  for (let i = 0; i + 1 < run.length; i += 1) {
    const a = run[i]!;
    const b = run[i + 1]!;
    total += Math.hypot(b.x - a.x, b.y - a.y);
  }
  return total;
}

/** Total metric length of a WGS-84 polyline using a local tangent plane. */
export function polylineLengthGeoM(run: GeoPolyline, plane?: TangentPlane): number {
  if (run.length < 2) return 0;
  const p = plane ?? createTangentPlane(run[0]!);
  return polylineLengthM(projectPolyline(p, run));
}

/**
 * Locate `point` along a planar polyline `run` (ISO 19148 linear referencing).
 *
 * Deliberately extrapolates `s` past the first and last usable segments instead
 * of clamping, so targets past clipped tile/corridor endpoints remain strictly
 * ordered along the street's end tangent. Returns `null` for runs with no
 * non-degenerate segment or non-finite inputs.
 */
export function locateOnRun(run: PlanarPolyline, point: PlanarPoint): LinearLocation | null {
  const n = run.length;
  if (n < 2 || !isValidPlanarPoint(point)) return null;

  // Fast path for the common 2-vertex segment (zero extra scan).
  if (n === 2) {
    const a = run[0]!;
    const b = run[1]!;
    if (!isValidPlanarPoint(a) || !isValidPlanarPoint(b)) return null;
    const dx = b.x - a.x;
    const dy = b.y - a.y;
    const len2 = dx * dx + dy * dy;
    if (len2 === 0) return null;
    const length = Math.sqrt(len2);
    const u = ((point.x - a.x) * dx + (point.y - a.y) * dy) / len2;
    const clamped = u < 0 ? 0 : u > 1 ? 1 : u;
    const projX = a.x + clamped * dx;
    const projY = a.y + clamped * dy;
    return {
      s: u * length,
      totalLengthM: length,
      perpendicularDistM: Math.hypot(point.x - projX, point.y - projY),
      segmentIndex: 0,
      extrapolated: u < 0 || u > 1,
      projected: { x: projX, y: projY },
    };
  }

  let firstValid = -1;
  let lastValid = -1;
  for (let i = 0; i + 1 < n; i += 1) {
    const a = run[i]!;
    const b = run[i + 1]!;
    if (!isValidPlanarPoint(a) || !isValidPlanarPoint(b)) return null;
    if (a.x !== b.x || a.y !== b.y) {
      if (firstValid < 0) firstValid = i;
      lastValid = i;
    }
  }
  if (firstValid < 0) return null;

  let bestDist = Infinity;
  let bestS = 0;
  let bestSegmentIndex = firstValid;
  let bestExtrapolated = false;
  let bestProjected: PlanarPoint = run[firstValid]!;
  let travelled = 0;

  for (let i = 0; i + 1 < n; i += 1) {
    const a = run[i]!;
    const b = run[i + 1]!;
    const dx = b.x - a.x;
    const dy = b.y - a.y;
    const len2 = dx * dx + dy * dy;
    if (len2 === 0) continue;
    const length = Math.sqrt(len2);

    const u = ((point.x - a.x) * dx + (point.y - a.y) * dy) / len2;
    const clamped = u < 0 ? 0 : u > 1 ? 1 : u;
    const projX = a.x + clamped * dx;
    const projY = a.y + clamped * dy;
    const dist = Math.hypot(point.x - projX, point.y - projY);

    if (dist < bestDist) {
      const extrapolated = (i === firstValid && u < 0) || (i === lastValid && u > 1);
      const alongFrac = extrapolated ? u : clamped;
      bestDist = dist;
      bestS = travelled + alongFrac * length;
      bestSegmentIndex = i;
      bestExtrapolated = extrapolated;
      bestProjected = { x: projX, y: projY };
    }
    travelled += length;
  }

  return {
    s: bestS,
    totalLengthM: travelled,
    perpendicularDistM: bestDist,
    segmentIndex: bestSegmentIndex,
    extrapolated: bestExtrapolated,
    projected: bestProjected,
  };
}

/** Locate a WGS-84 `point` along a WGS-84 polyline `run`. */
export function locateOnRunGeo(
  run: GeoPolyline,
  point: GeoPoint,
  plane?: TangentPlane,
): LinearLocation | null {
  if (run.length < 2) return null;
  const p = plane ?? createTangentPlane(point);
  return locateOnRun(projectPolyline(p, run), project(p, point));
}

/**
 * Compute the nearest bounding crossings strictly below (`s - marginM`) and
 * above (`s + marginM`) linear measure `s` along a planar run.
 */
export function blockBounds(
  run: PlanarPolyline,
  crossingsOnRun: readonly PlanarCrossingRef[],
  s: number,
  opts?: BlockLinearOptions,
): BlockBounds<PlanarCrossingRef> {
  const maxOffsetM = opts?.maxOffsetM ?? DEFAULT_LINEAR_MAX_OFFSET_M;
  const marginM = opts?.marginM ?? 0.5;

  let lowerS: number | null = null;
  let upperS: number | null = null;
  let lowerCrossing: PlanarCrossingRef | undefined;
  let upperCrossing: PlanarCrossingRef | undefined;

  for (let i = 0; i < crossingsOnRun.length; i += 1) {
    const crossing = crossingsOnRun[i]!;
    const loc = locateOnRun(run, crossing.point);
    if (!loc || loc.perpendicularDistM > maxOffsetM) continue;

    if (loc.s < s - marginM) {
      if (lowerS === null || loc.s > lowerS) {
        lowerS = loc.s;
        lowerCrossing = crossing;
      }
    } else if (loc.s > s + marginM) {
      if (upperS === null || loc.s < upperS) {
        upperS = loc.s;
        upperCrossing = crossing;
      }
    }
  }

  return {
    lowerS,
    upperS,
    ...(lowerCrossing !== undefined ? { lowerCrossing } : {}),
    ...(upperCrossing !== undefined ? { upperCrossing } : {}),
  };
}

/** Check whether linear measure `targetS` lies strictly inside `bounds` (unbounded sides admit all). */
export function isWithinBlockBounds(bounds: BlockBounds<unknown>, targetS: number): boolean {
  if (bounds.lowerS === null && bounds.upperS === null) return true;
  if (bounds.lowerS !== null && targetS <= bounds.lowerS) return false;
  if (bounds.upperS !== null && targetS >= bounds.upperS) return false;
  return true;
}

/** Compute block bounds along a WGS-84 polyline around `point`. */
export function blockBoundsGeo(
  run: GeoPolyline,
  crossingsOnRun: readonly GeoCrossingRef[],
  point: GeoPoint,
  opts?: BlockLinearOptions & { readonly plane?: TangentPlane },
): BlockBounds<GeoCrossingRef> | null {
  if (run.length < 2) return null;
  const plane = opts?.plane ?? createTangentPlane(point);
  const planarRun = projectPolyline(plane, run);
  const loc = locateOnRun(planarRun, project(plane, point));
  if (!loc) return null;

  const byId = new Map<string, GeoCrossingRef>();
  const planarCrossings: PlanarCrossingRef[] = [];
  for (let i = 0; i < crossingsOnRun.length; i += 1) {
    const c = crossingsOnRun[i]!;
    const key = `${i}:${c.id}`;
    byId.set(key, c);
    planarCrossings.push({
      id: key,
      point: project(plane, c.location),
      ...(c.streets !== undefined ? { streets: c.streets } : {}),
    });
  }

  const res = blockBounds(planarRun, planarCrossings, loc.s, opts);
  const lower = res.lowerCrossing ? byId.get(res.lowerCrossing.id) : undefined;
  const upper = res.upperCrossing ? byId.get(res.upperCrossing.id) : undefined;
  return {
    lowerS: res.lowerS,
    upperS: res.upperS,
    ...(lower !== undefined ? { lowerCrossing: lower } : {}),
    ...(upper !== undefined ? { upperCrossing: upper } : {}),
  };
}

/**
 * Find the nearest crossing ahead (`loc.s >= s + marginM`) and behind
 * (`loc.s < s - marginM`) along a planar polyline run.
 */
export function blockEnds(
  run: PlanarPolyline,
  crossingsOnRun: readonly PlanarCrossingRef[],
  s: number,
  opts?: BlockLinearOptions,
): BlockEndsResult<PlanarCrossingRef> {
  const maxOffsetM = opts?.maxOffsetM ?? DEFAULT_LINEAR_MAX_OFFSET_M;
  const marginM = opts?.marginM ?? 0;

  let ahead: { crossing: PlanarCrossingRef; s: number; distanceAlongM: number } | undefined;
  let behind: { crossing: PlanarCrossingRef; s: number; distanceAlongM: number } | undefined;

  for (let i = 0; i < crossingsOnRun.length; i += 1) {
    const crossing = crossingsOnRun[i]!;
    const loc = locateOnRun(run, crossing.point);
    if (!loc || loc.perpendicularDistM > maxOffsetM) continue;

    const delta = loc.s - s;
    if (delta >= marginM) {
      if (!ahead || delta < ahead.distanceAlongM) {
        ahead = { crossing, s: loc.s, distanceAlongM: delta };
      }
    } else if (delta < -marginM) {
      const dist = -delta;
      if (!behind || dist < behind.distanceAlongM) {
        behind = { crossing, s: loc.s, distanceAlongM: dist };
      }
    }
  }

  return {
    ...(ahead !== undefined ? { ahead } : {}),
    ...(behind !== undefined ? { behind } : {}),
  };
}

/** Find the nearest ahead/behind block ends along a WGS-84 polyline from `point`. */
export function blockEndsGeo(
  run: GeoPolyline,
  crossingsOnRun: readonly GeoCrossingRef[],
  point: GeoPoint,
  opts?: BlockLinearOptions & { readonly plane?: TangentPlane },
): BlockEndsResult<GeoCrossingRef> | null {
  if (run.length < 2) return null;
  const plane = opts?.plane ?? createTangentPlane(point);
  const planarRun = projectPolyline(plane, run);
  const loc = locateOnRun(planarRun, project(plane, point));
  if (!loc) return null;

  const byId = new Map<string, GeoCrossingRef>();
  const planarCrossings: PlanarCrossingRef[] = [];
  for (let i = 0; i < crossingsOnRun.length; i += 1) {
    const c = crossingsOnRun[i]!;
    const key = `${i}:${c.id}`;
    byId.set(key, c);
    planarCrossings.push({
      id: key,
      point: project(plane, c.location),
      ...(c.streets !== undefined ? { streets: c.streets } : {}),
    });
  }

  const res = blockEnds(planarRun, planarCrossings, loc.s, opts);
  const aheadCrossing = res.ahead ? byId.get(res.ahead.crossing.id) : undefined;
  const behindCrossing = res.behind ? byId.get(res.behind.crossing.id) : undefined;
  return {
    ...(res.ahead && aheadCrossing
      ? { ahead: { crossing: aheadCrossing, s: res.ahead.s, distanceAlongM: res.ahead.distanceAlongM } }
      : {}),
    ...(res.behind && behindCrossing
      ? { behind: { crossing: behindCrossing, s: res.behind.s, distanceAlongM: res.behind.distanceAlongM } }
      : {}),
  };
}

/** Grouped co-located items along a linear axis. */
export type RowGroup<T> = {
  readonly s: number;
  readonly items: readonly T[];
};

/**
 * Group items sorted by linear measure `s` into non-chaining positions within
 * `toleranceM` (default `COLOCATED_DOORS_M = 1` m) of each group's first item.
 */
export function groupRowPositions<T>(
  positioned: readonly { readonly item: T; readonly s: number }[],
  toleranceM = COLOCATED_DOORS_M,
): RowGroup<T>[] {
  const groups: Array<{ s: number; items: T[] }> = [];
  for (let i = 0; i < positioned.length; i += 1) {
    const entry = positioned[i]!;
    const last = groups[groups.length - 1];
    if (last && entry.s - last.s < toleranceM) {
      last.items.push(entry.item);
    } else {
      groups.push({ s: entry.s, items: [entry.item] });
    }
  }
  return groups;
}
