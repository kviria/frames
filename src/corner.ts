/**
 * Deterministic junction clustering, corner-zone classification (NYC Zoning
 * Resolution 12-10), T-junction arm verification, building-frontage detection,
 * and Levinson's intrinsic door-facing reference frame.
 */

import { COLOCATED_DOORS_M, locateOnRun } from "./linear.js";
import { createTangentPlane, distanceM, planarDistanceM, project, projectPolyline, type TangentPlane } from "./plane.js";
import {
  MAX_CENTERLINE_OFFSET_M,
  ON_LINE_TOLERANCE_M,
  projectToSegmentPlanar,
  sideAgainstRunPlanar,
  signedOffsetPlanar,
} from "./side.js";
import {
  ambiguous,
  noBasis,
  ok,
  type CoarseSector,
  type EpistemicResult,
  type GeoPoint,
  type GeoPolyline,
  type PlanarPoint,
  type PlanarPolyline,
} from "./types.js";

/** Seed-ordered junction clustering radius (meters), preventing chain drift along avenues. */
export const JUNCTION_MERGE_RADIUS_M = 45;

/** Direct Euclidean distance threshold around a junction qualifying a corner place (meters). */
export const CORNER_RADIUS_M = 30;

/** NYC Zoning Resolution 12-10 corner lot zone (`100 ft = 30.48 m`) for first-door corner rank. */
export const CORNER_ZONE_M = 30.48;

/** Maximum distance from a building footprint bounding box to a street centerline to count as frontage (meters). */
export const FRONTAGE_M = 12;

/** Raw WGS-84 road crossing input for deterministic junction clustering. */
export type CrossingInput = {
  readonly id: string;
  readonly location: GeoPoint;
  readonly streets: readonly string[];
};

/** Raw planar road crossing input for deterministic junction clustering. */
export type PlanarCrossingInput = {
  readonly id: string;
  readonly point: PlanarPoint;
  readonly streets: readonly string[];
};

/** Merged WGS-84 junction produced by `clusterCrossings`. */
export type Junction = {
  /** Lowest member crossing `id` (deterministic across input orders). */
  readonly id: string;
  /** Arithmetic centroid of member crossings. */
  readonly location: GeoPoint;
  /** Deduplicated union of member street names in deterministic member order. */
  readonly streets: readonly string[];
  /** Member crossing IDs in deterministic sorted order. */
  readonly memberIds: readonly string[];
};

/** Merged planar junction produced by `clusterCrossingsPlanar`. */
export type PlanarJunction = {
  readonly id: string;
  readonly point: PlanarPoint;
  readonly streets: readonly string[];
  readonly memberIds: readonly string[];
};

/** Options for planar corner classification (`isAtCornerPlanar`). */
export type PlanarCornerOptions = {
  readonly cornerRadiusM?: number;
  readonly cornerZoneM?: number;
  readonly colocatedToleranceM?: number;
  readonly maxCenterlineOffsetM?: number;
  readonly sameSideDoors?: readonly PlanarPoint[];
  readonly crossStreetRuns?: readonly PlanarPolyline[];
};

/** Options for WGS-84 corner classification (`isAtCorner`). */
export type CornerOptions = {
  readonly cornerRadiusM?: number;
  readonly cornerZoneM?: number;
  readonly colocatedToleranceM?: number;
  readonly maxCenterlineOffsetM?: number;
  readonly sameSideDoors?: readonly GeoPoint[];
  readonly crossStreetRuns?: readonly GeoPolyline[];
  readonly plane?: TangentPlane;
};

/** Perspective for Levinson's intrinsic building-facade left/right axis. */
export type IntrinsicPerspective = "facing_facade" | "from_facade";

/** Options for `intrinsicDoorSide` / `intrinsicDoorSidePlanar`. */
export type IntrinsicDoorOptions = {
  readonly maxOffsetM?: number;
  readonly onLineToleranceM?: number;
  readonly minDistM?: number;
  /**
   * - `"facing_facade"` (default): left/right for a viewer facing the storefront from the street
   *   (`baseSign === 1 ? "right" : "left"` along increasing `s`).
   * - `"from_facade"`: left/right for a viewer standing at the doorway looking out toward the street.
   */
  readonly perspective?: IntrinsicPerspective;
};

/**
 * Deterministic ID-seeded clustering of road crossings into physical junctions.
 *
 * Crossings are sorted lexically by `id` and compared strictly against each
 * cluster's seed (never chained), preventing drift along closely spaced avenues.
 */
export function clusterCrossings(
  crossings: readonly CrossingInput[],
  mergeRadiusM = JUNCTION_MERGE_RADIUS_M,
): Junction[] {
  const remaining = [...crossings].sort((a, b) => (a.id < b.id ? -1 : a.id > b.id ? 1 : 0));
  const junctions: Junction[] = [];

  while (remaining.length > 0) {
    const seed = remaining.shift()!;
    const members: CrossingInput[] = [seed];
    for (let i = 0; i < remaining.length; ) {
      if (distanceM(seed.location, remaining[i]!.location) <= mergeRadiusM) {
        members.push(remaining.splice(i, 1)[0]!);
      } else {
        i += 1;
      }
    }

    let sumLat = 0;
    let sumLng = 0;
    const streets: string[] = [];
    const seenStreets = new Set<string>();
    const memberIds: string[] = [];

    for (let i = 0; i < members.length; i += 1) {
      const m = members[i]!;
      sumLat += m.location.lat;
      sumLng += m.location.lng;
      memberIds.push(m.id);
      for (let j = 0; j < m.streets.length; j += 1) {
        const st = m.streets[j]!;
        if (!seenStreets.has(st)) {
          seenStreets.add(st);
          streets.push(st);
        }
      }
    }

    junctions.push({
      id: seed.id,
      location: { lat: sumLat / members.length, lng: sumLng / members.length },
      streets,
      memberIds,
    });
  }

  return junctions;
}

/** Deterministic ID-seeded clustering of planar road crossings into junctions. */
export function clusterCrossingsPlanar(
  crossings: readonly PlanarCrossingInput[],
  mergeRadiusM = JUNCTION_MERGE_RADIUS_M,
): PlanarJunction[] {
  const remaining = [...crossings].sort((a, b) => (a.id < b.id ? -1 : a.id > b.id ? 1 : 0));
  const junctions: PlanarJunction[] = [];

  while (remaining.length > 0) {
    const seed = remaining.shift()!;
    const members: PlanarCrossingInput[] = [seed];
    for (let i = 0; i < remaining.length; ) {
      if (planarDistanceM(seed.point, remaining[i]!.point) <= mergeRadiusM) {
        members.push(remaining.splice(i, 1)[0]!);
      } else {
        i += 1;
      }
    }

    let sumX = 0;
    let sumY = 0;
    const streets: string[] = [];
    const seenStreets = new Set<string>();
    const memberIds: string[] = [];

    for (let i = 0; i < members.length; i += 1) {
      const m = members[i]!;
      sumX += m.point.x;
      sumY += m.point.y;
      memberIds.push(m.id);
      for (let j = 0; j < m.streets.length; j += 1) {
        const st = m.streets[j]!;
        if (!seenStreets.has(st)) {
          seenStreets.add(st);
          streets.push(st);
        }
      }
    }

    junctions.push({
      id: seed.id,
      point: { x: sumX / members.length, y: sumY / members.length },
      streets,
      memberIds,
    });
  }

  return junctions;
}

/**
 * Determine whether any cross-street run extends into the side of `ownStreetRuns`
 * occupied by `at` at `junction` within `|offset(at)| + cornerZoneM`.
 *
 * Returns `false` on the flat side of a T-junction (no cross-street arm on the
 * place's side) and `null` when undecidable (no geometry or `at` sits on the line).
 */
export function hasJunctionArmPlanar(
  junction: PlanarPoint,
  ownStreetRuns: readonly PlanarPolyline[],
  crossStreetRuns: readonly PlanarPolyline[],
  at: PlanarPoint,
  cornerZoneM = CORNER_ZONE_M,
): boolean | null {
  let bestA: PlanarPoint | null = null;
  let bestB: PlanarPoint | null = null;
  let bestD = Infinity;

  for (let r = 0; r < ownStreetRuns.length; r += 1) {
    const run = ownStreetRuns[r]!;
    for (let i = 0; i + 1 < run.length; i += 1) {
      const a = run[i]!;
      const b = run[i + 1]!;
      if (a.x === b.x && a.y === b.y) continue;
      const proj = projectToSegmentPlanar(junction, a, b);
      if (proj.distanceM < bestD) {
        bestD = proj.distanceM;
        bestA = a;
        bestB = b;
      }
    }
  }
  if (!bestA || !bestB) return null;

  const ownOffset = signedOffsetPlanar(at, bestA, bestB);
  if (ownOffset === null || Math.abs(ownOffset) <= ON_LINE_TOLERANCE_M) return null;
  const sigma = Math.sign(ownOffset);
  const reach = Math.abs(ownOffset);
  const bound = reach + cornerZoneM;

  for (let r = 0; r < crossStreetRuns.length; r += 1) {
    const run = crossStreetRuns[r]!;
    for (let i = 0; i + 1 < run.length; i += 1) {
      const a = run[i]!;
      const b = run[i + 1]!;
      const oa0 = signedOffsetPlanar(a, bestA, bestB);
      const ob0 = signedOffsetPlanar(b, bestA, bestB);
      if (oa0 === null || ob0 === null) continue;
      const oa = sigma * oa0;
      const ob = sigma * ob0;

      let t0: number;
      let t1: number;
      if (oa >= reach && ob >= reach) {
        t0 = 0;
        t1 = 1;
      } else if (oa >= reach) {
        t0 = 0;
        t1 = (oa - reach) / (oa - ob);
      } else if (ob >= reach) {
        t0 = (reach - oa) / (ob - oa);
        t1 = 1;
      } else {
        continue;
      }

      const dx = b.x - a.x;
      const dy = b.y - a.y;
      const len2 = dx * dx + dy * dy;
      const u =
        len2 === 0
          ? t0
          : Math.max(t0, Math.min(t1, ((junction.x - a.x) * dx + (junction.y - a.y) * dy) / len2));
      if (Math.hypot(a.x + u * dx - junction.x, a.y + u * dy - junction.y) <= bound) {
        return true;
      }
    }
  }

  return false;
}

/** WGS-84 wrapper for `hasJunctionArmPlanar`. */
export function hasJunctionArm(
  junction: GeoPoint,
  ownStreetRuns: readonly GeoPolyline[],
  crossStreetRuns: readonly GeoPolyline[],
  at: GeoPoint,
  opts?: { readonly cornerZoneM?: number; readonly plane?: TangentPlane },
): boolean | null {
  const plane = opts?.plane ?? createTangentPlane(junction);
  return hasJunctionArmPlanar(
    project(plane, junction),
    ownStreetRuns.map((r) => projectPolyline(plane, r)),
    crossStreetRuns.map((r) => projectPolyline(plane, r)),
    project(plane, at),
    opts?.cornerZoneM,
  );
}

/**
 * Determine whether a planar place (and optional door) sits at `junction` along `run`.
 *
 * Qualifies if:
 * 1. When `crossStreetRuns` is provided, the cross street has an arm reaching the
 *    place's side of `run` (excluding the flat side of T-junctions), AND
 * 2. Either `place` or `door` lies within `cornerRadiusM` (default `30` m) of `junction`, OR
 * 3. `door` is the first door on its side along `run` within `cornerZoneM` (default `30.48` m,
 *    NYC Zoning Resolution 12-10).
 */
export function isAtCornerPlanar(
  place: PlanarPoint,
  door: PlanarPoint | null | undefined,
  junction: PlanarPoint,
  run: PlanarPolyline,
  opts?: PlanarCornerOptions,
): boolean {
  const cornerRadiusM = opts?.cornerRadiusM ?? CORNER_RADIUS_M;
  const cornerZoneM = opts?.cornerZoneM ?? CORNER_ZONE_M;
  const colocatedToleranceM = opts?.colocatedToleranceM ?? COLOCATED_DOORS_M;
  const maxOffsetM = opts?.maxCenterlineOffsetM ?? MAX_CENTERLINE_OFFSET_M;

  const at = door ?? place;
  if (opts?.crossStreetRuns && opts.crossStreetRuns.length > 0 && run.length >= 2) {
    const arm = hasJunctionArmPlanar(junction, [run], opts.crossStreetRuns, at, cornerZoneM);
    if (arm === false) return false;
  }

  if (planarDistanceM(place, junction) <= cornerRadiusM) return true;
  if (door && planarDistanceM(door, junction) <= cornerRadiusM) return true;

  if (!door || run.length < 2) return false;
  const doorLoc = locateOnRun(run, door);
  const jLoc = locateOnRun(run, junction);
  if (!doorLoc || !jLoc) return false;
  if (doorLoc.perpendicularDistM > maxOffsetM || jLoc.perpendicularDistM > maxOffsetM) return false;

  const delta = jLoc.s - doorLoc.s;
  const gap = Math.abs(delta);
  if (gap === 0 || gap > cornerZoneM) return false;

  const dir = delta > 0 ? 1 : -1;
  const others = opts?.sameSideDoors ?? [];
  for (let i = 0; i < others.length; i += 1) {
    const otherLoc = locateOnRun(run, others[i]!);
    if (!otherLoc || otherLoc.perpendicularDistM > maxOffsetM) continue;
    if (Math.abs(otherLoc.s - doorLoc.s) < colocatedToleranceM) continue;
    const step = dir * (otherLoc.s - doorLoc.s);
    if (step > 0 && step < gap) return false;
  }

  return true;
}

/** WGS-84 wrapper for `isAtCornerPlanar`. */
export function isAtCorner(
  place: GeoPoint,
  door: GeoPoint | null | undefined,
  junction: GeoPoint,
  run: GeoPolyline,
  opts?: CornerOptions,
): boolean {
  const plane = opts?.plane ?? createTangentPlane(junction);
  const planarPlace = project(plane, place);
  const planarDoor = door ? project(plane, door) : null;
  const planarJunction = project(plane, junction);
  const planarRun = projectPolyline(plane, run);
  const planarSameSide = opts?.sameSideDoors?.map((d) => project(plane, d));
  const planarCross = opts?.crossStreetRuns?.map((r) => projectPolyline(plane, r));

  return isAtCornerPlanar(planarPlace, planarDoor, planarJunction, planarRun, {
    ...(opts?.cornerRadiusM !== undefined ? { cornerRadiusM: opts.cornerRadiusM } : {}),
    ...(opts?.cornerZoneM !== undefined ? { cornerZoneM: opts.cornerZoneM } : {}),
    ...(opts?.colocatedToleranceM !== undefined ? { colocatedToleranceM: opts.colocatedToleranceM } : {}),
    ...(opts?.maxCenterlineOffsetM !== undefined ? { maxCenterlineOffsetM: opts.maxCenterlineOffsetM } : {}),
    ...(planarSameSide !== undefined ? { sameSideDoors: planarSameSide } : {}),
    ...(planarCross !== undefined ? { crossStreetRuns: planarCross } : {}),
  });
}

/**
 * Determine whether a planar axis-aligned building bounding box faces a street
 * polyline (any corner, edge midpoint, or center lies within `frontageM`, default `12` m).
 */
export function facesStreetBboxPlanar(
  bbox: readonly [number, number, number, number],
  streetRun: PlanarPolyline,
  frontageM = FRONTAGE_M,
): boolean {
  if (streetRun.length < 2) return false;
  const [minX, minY, maxX, maxY] = bbox;
  const midX = (minX + maxX) * 0.5;
  const midY = (minY + maxY) * 0.5;
  const probes: readonly PlanarPoint[] = [
    { x: minX, y: minY },
    { x: maxX, y: minY },
    { x: minX, y: maxY },
    { x: maxX, y: maxY },
    { x: midX, y: minY },
    { x: midX, y: maxY },
    { x: minX, y: midY },
    { x: maxX, y: midY },
    { x: midX, y: midY },
  ];

  for (let i = 0; i + 1 < streetRun.length; i += 1) {
    const a = streetRun[i]!;
    const b = streetRun[i + 1]!;
    if (a.x === b.x && a.y === b.y) continue;
    for (let p = 0; p < probes.length; p += 1) {
      if (projectToSegmentPlanar(probes[p]!, a, b).distanceM <= frontageM) {
        return true;
      }
    }
  }
  return false;
}

/**
 * Determine whether a WGS-84 building bounding box `[minLng, minLat, maxLng, maxLat]`
 * faces a street polyline within `frontageM` (default `12` m).
 */
export function facesStreetBbox(
  bbox: readonly [number, number, number, number],
  streetRun: GeoPolyline,
  opts?: { readonly frontageM?: number; readonly plane?: TangentPlane },
): boolean {
  if (streetRun.length < 2) return false;
  const [minLng, minLat, maxLng, maxLat] = bbox;
  const midLat = (minLat + maxLat) * 0.5;
  const midLng = (minLng + maxLng) * 0.5;
  const plane = opts?.plane ?? createTangentPlane({ lat: midLat, lng: midLng });
  const sw = project(plane, { lat: minLat, lng: minLng });
  const ne = project(plane, { lat: maxLat, lng: maxLng });
  return facesStreetBboxPlanar(
    [Math.min(sw.x, ne.x), Math.min(sw.y, ne.y), Math.max(sw.x, ne.x), Math.max(sw.y, ne.y)],
    projectPolyline(plane, streetRun),
    opts?.frontageM,
  );
}

/**
 * Levinson's Intrinsic Reference Frame for a building doorway oriented toward its street.
 *
 * - `"ahead"` lies in front of the facade (toward/across the street from `doorPoint`).
 * - `"behind"` lies behind the facade (away from the street).
 * - `"left"` / `"right"` lie along the street frontage; invariant to polyline digitization direction.
 *   Under default `"facing_facade"` perspective (a viewer facing the doorway from the street),
 *   increasing `s` maps to `baseSign === 1 ? "right" : "left"`.
 */
export function intrinsicDoorSidePlanar(
  doorPoint: PlanarPoint,
  streetRun: PlanarPolyline,
  targetPoint: PlanarPoint,
  opts?: IntrinsicDoorOptions,
): EpistemicResult<CoarseSector> {
  const maxOffsetM = opts?.maxOffsetM ?? MAX_CENTERLINE_OFFSET_M;
  const onLineToleranceM = opts?.onLineToleranceM ?? ON_LINE_TOLERANCE_M;
  const minDistM = opts?.minDistM ?? COLOCATED_DOORS_M;
  const perspective = opts?.perspective ?? "facing_facade";

  const doorSide = sideAgainstRunPlanar(doorPoint, streetRun, { maxOffsetM, onLineToleranceM });
  if (doorSide.kind !== "ok") return doorSide;

  if (planarDistanceM(doorPoint, targetPoint) < minDistM) {
    return ambiguous("too_close");
  }

  const doorLoc = locateOnRun(streetRun, doorPoint);
  const targetLoc = locateOnRun(streetRun, targetPoint);
  if (!doorLoc || !targetLoc) return noBasis("no_geometry");

  const segA = streetRun[doorLoc.segmentIndex]!;
  const segB = streetRun[doorLoc.segmentIndex + 1]!;
  const targetOffset = signedOffsetPlanar(targetPoint, segA, segB);
  if (targetOffset === null) return noBasis("no_geometry");

  const baseSign = doorSide.value.sign;
  const deltaS = targetLoc.s - doorLoc.s;
  // Positive when target moves toward the street (in front of the facade), negative when behind it.
  const towardStreet = -(targetOffset - doorSide.value.offsetM) * baseSign;

  if (Math.abs(deltaS) >= Math.abs(towardStreet)) {
    const upperSide: "left" | "right" =
      perspective === "facing_facade"
        ? baseSign === 1
          ? "right"
          : "left"
        : baseSign === 1
          ? "left"
          : "right";
    const lowerSide: "left" | "right" = upperSide === "right" ? "left" : "right";
    return ok(deltaS >= 0 ? upperSide : lowerSide);
  }

  return ok(towardStreet > 0 ? "ahead" : "behind");
}

/** WGS-84 wrapper for `intrinsicDoorSidePlanar`. */
export function intrinsicDoorSide(
  doorPoint: GeoPoint,
  streetRun: GeoPolyline,
  targetPoint: GeoPoint,
  opts?: IntrinsicDoorOptions & { readonly plane?: TangentPlane },
): EpistemicResult<CoarseSector> {
  if (streetRun.length < 2) return noBasis("no_geometry");
  const plane = opts?.plane ?? createTangentPlane(doorPoint);
  return intrinsicDoorSidePlanar(
    project(plane, doorPoint),
    projectPolyline(plane, streetRun),
    project(plane, targetPoint),
    opts,
  );
}
