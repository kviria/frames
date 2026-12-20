/**
 * RCC-8 topological barrier separation checks via exact 2D segment-segment
 * intersection with endpoint trimming and fast AABB culling.
 */

import { createTangentPlane, isValidPlanarPoint, planarDistanceM, project, projectPolyline, type TangentPlane } from "./plane.js";
import type { GeoPoint, GeoPolyline, PlanarPoint, PlanarPolyline } from "./types.js";

/** Default trim margin applied to both ends of segment `a -> b` (meters). */
export const BARRIER_ENDPOINT_MARGIN_M = 2;

const EPS = 1e-9;

/** Semantic barrier categories for physical separation queries. */
export type BarrierKind = "highway" | "water" | "rail" | "median" | "fence";

/** WGS-84 linear or polygonal barrier feature. */
export type BarrierFeature = {
  readonly id: string;
  readonly kind: BarrierKind;
  readonly name?: string;
  readonly geometry: GeoPolyline;
  readonly isPolygon?: boolean;
};

/** Planar metric linear or polygonal barrier feature. */
export type PlanarBarrierFeature = {
  readonly id: string;
  readonly kind: BarrierKind;
  readonly name?: string;
  readonly geometry: PlanarPolyline;
  readonly isPolygon?: boolean;
};

/** Summary of a barrier crossed by segment `a -> b`. */
export type CrossedBarrier = {
  readonly id: string;
  readonly kind: BarrierKind;
  readonly name?: string;
};

/** Result of testing barrier separation between two points. */
export type BarrierSeparationResult = {
  readonly separated: boolean;
  readonly crossed: readonly CrossedBarrier[];
};

/** Options for `separatedByBarrier` / `separatedByBarrierPlanar`. */
export type BarrierOptions = {
  /** Margin trimmed off each endpoint of `a -> b` so edge-adjacent targets do not self-intersect (default `2` m). */
  readonly endpointMarginM?: number;
};

/** Pre-indexed planar barrier with cached AABB for fast repeated checks. */
export type IndexedPlanarBarrier = {
  readonly id: string;
  readonly kind: BarrierKind;
  readonly name?: string;
  readonly geometry: PlanarPolyline;
  readonly isPolygon: boolean;
  readonly minX: number;
  readonly maxX: number;
  readonly minY: number;
  readonly maxY: number;
};

function orient2D(a: PlanarPoint, b: PlanarPoint, c: PlanarPoint): number {
  return (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
}

function onSegment(a: PlanarPoint, b: PlanarPoint, p: PlanarPoint): boolean {
  return (
    p.x >= Math.min(a.x, b.x) - EPS &&
    p.x <= Math.max(a.x, b.x) + EPS &&
    p.y >= Math.min(a.y, b.y) - EPS &&
    p.y <= Math.max(a.y, b.y) + EPS
  );
}

/**
 * Exact 2D orientation-based segment-segment intersection test.
 * Symmetric in `(p1, p2)` and `(q1, q2)`.
 */
export function segmentsIntersectPlanar(
  p1: PlanarPoint,
  p2: PlanarPoint,
  q1: PlanarPoint,
  q2: PlanarPoint,
): boolean {
  if (
    Math.max(p1.x, p2.x) < Math.min(q1.x, q2.x) - EPS ||
    Math.max(q1.x, q2.x) < Math.min(p1.x, p2.x) - EPS ||
    Math.max(p1.y, p2.y) < Math.min(q1.y, q2.y) - EPS ||
    Math.max(q1.y, q2.y) < Math.min(p1.y, p2.y) - EPS
  ) {
    return false;
  }

  const d1 = orient2D(q1, q2, p1);
  const d2 = orient2D(q1, q2, p2);
  const d3 = orient2D(p1, p2, q1);
  const d4 = orient2D(p1, p2, q2);

  if (((d1 > EPS && d2 < -EPS) || (d1 < -EPS && d2 > EPS)) && ((d3 > EPS && d4 < -EPS) || (d3 < -EPS && d4 > EPS))) {
    return true;
  }

  if (Math.abs(d1) <= EPS && onSegment(q1, q2, p1)) return true;
  if (Math.abs(d2) <= EPS && onSegment(q1, q2, p2)) return true;
  if (Math.abs(d3) <= EPS && onSegment(p1, p2, q1)) return true;
  if (Math.abs(d4) <= EPS && onSegment(p1, p2, q2)) return true;

  return false;
}

/** Build an AABB-indexed planar barrier list for high-throughput scene queries. */
export function indexPlanarBarriers(barriers: readonly PlanarBarrierFeature[]): IndexedPlanarBarrier[] {
  const out: IndexedPlanarBarrier[] = [];
  for (let i = 0; i < barriers.length; i += 1) {
    const b = barriers[i]!;
    if (b.geometry.length < 2) continue;
    let minX = Infinity;
    let maxX = -Infinity;
    let minY = Infinity;
    let maxY = -Infinity;
    let valid = true;
    for (let j = 0; j < b.geometry.length; j += 1) {
      const pt = b.geometry[j]!;
      if (!isValidPlanarPoint(pt)) {
        valid = false;
        break;
      }
      if (pt.x < minX) minX = pt.x;
      if (pt.x > maxX) maxX = pt.x;
      if (pt.y < minY) minY = pt.y;
      if (pt.y > maxY) maxY = pt.y;
    }
    if (!valid) continue;
    out.push({
      id: b.id,
      kind: b.kind,
      ...(b.name !== undefined ? { name: b.name } : {}),
      geometry: b.geometry,
      isPolygon: b.isPolygon === true,
      minX,
      maxX,
      minY,
      maxY,
    });
  }
  return out;
}

function trimEndpoints(
  a: PlanarPoint,
  b: PlanarPoint,
  marginM: number,
): readonly [PlanarPoint, PlanarPoint] | null {
  if (!isValidPlanarPoint(a) || !isValidPlanarPoint(b)) return null;
  const dist = planarDistanceM(a, b);
  if (!Number.isFinite(dist) || dist <= 0) return null;
  const margin = Math.max(0, marginM);
  if (dist <= 2 * margin) return null;
  if (margin === 0) return [a, b];

  const frac = margin / dist;
  const dx = b.x - a.x;
  const dy = b.y - a.y;
  return [
    { x: a.x + dx * frac, y: a.y + dy * frac },
    { x: b.x - dx * frac, y: b.y - dy * frac },
  ];
}

function crossesGeometry(
  p1: PlanarPoint,
  p2: PlanarPoint,
  geometry: PlanarPolyline,
  isPolygon: boolean,
): boolean {
  const n = geometry.length;
  for (let i = 0; i + 1 < n; i += 1) {
    const q1 = geometry[i]!;
    const q2 = geometry[i + 1]!;
    if (q1.x === q2.x && q1.y === q2.y) continue;
    if (segmentsIntersectPlanar(p1, p2, q1, q2)) return true;
  }
  if (isPolygon && n >= 3) {
    const first = geometry[0]!;
    const last = geometry[n - 1]!;
    if (first.x !== last.x || first.y !== last.y) {
      if (segmentsIntersectPlanar(p1, p2, last, first)) return true;
    }
  }
  return false;
}

/** Fast barrier separation query against pre-indexed planar barriers. */
export function separatedByIndexedBarriers(
  a: PlanarPoint,
  b: PlanarPoint,
  barriers: readonly IndexedPlanarBarrier[],
  opts?: BarrierOptions,
): BarrierSeparationResult {
  if (barriers.length === 0) return { separated: false, crossed: [] };
  const margin = opts?.endpointMarginM ?? BARRIER_ENDPOINT_MARGIN_M;
  const trimmed = trimEndpoints(a, b, margin);
  if (!trimmed) return { separated: false, crossed: [] };

  const [p1, p2] = trimmed;
  const segMinX = Math.min(p1.x, p2.x);
  const segMaxX = Math.max(p1.x, p2.x);
  const segMinY = Math.min(p1.y, p2.y);
  const segMaxY = Math.max(p1.y, p2.y);

  const crossed: CrossedBarrier[] = [];
  for (let i = 0; i < barriers.length; i += 1) {
    const barrier = barriers[i]!;
    if (
      barrier.maxX < segMinX - EPS ||
      barrier.minX > segMaxX + EPS ||
      barrier.maxY < segMinY - EPS ||
      barrier.minY > segMaxY + EPS
    ) {
      continue;
    }
    if (crossesGeometry(p1, p2, barrier.geometry, barrier.isPolygon)) {
      crossed.push({
        id: barrier.id,
        kind: barrier.kind,
        ...(barrier.name !== undefined ? { name: barrier.name } : {}),
      });
    }
  }

  return { separated: crossed.length > 0, crossed };
}

/**
 * Determine whether two planar points `a` and `b` are separated by any linear
 * or polygonal barrier, trimming `endpointMarginM` (default `2` m) off each end.
 */
export function separatedByBarrierPlanar(
  a: PlanarPoint,
  b: PlanarPoint,
  barriers: readonly PlanarBarrierFeature[],
  opts?: BarrierOptions,
): BarrierSeparationResult {
  if (barriers.length === 0) return { separated: false, crossed: [] };
  const margin = opts?.endpointMarginM ?? BARRIER_ENDPOINT_MARGIN_M;
  const trimmed = trimEndpoints(a, b, margin);
  if (!trimmed) return { separated: false, crossed: [] };

  const [p1, p2] = trimmed;
  const segMinX = Math.min(p1.x, p2.x);
  const segMaxX = Math.max(p1.x, p2.x);
  const segMinY = Math.min(p1.y, p2.y);
  const segMaxY = Math.max(p1.y, p2.y);

  const crossed: CrossedBarrier[] = [];
  for (let i = 0; i < barriers.length; i += 1) {
    const barrier = barriers[i]!;
    if (barrier.geometry.length < 2) continue;
    let bMinX = Infinity;
    let bMaxX = -Infinity;
    let bMinY = Infinity;
    let bMaxY = -Infinity;
    let valid = true;
    for (let j = 0; j < barrier.geometry.length; j += 1) {
      const pt = barrier.geometry[j]!;
      if (!isValidPlanarPoint(pt)) {
        valid = false;
        break;
      }
      if (pt.x < bMinX) bMinX = pt.x;
      if (pt.x > bMaxX) bMaxX = pt.x;
      if (pt.y < bMinY) bMinY = pt.y;
      if (pt.y > bMaxY) bMaxY = pt.y;
    }
    if (
      !valid ||
      bMaxX < segMinX - EPS ||
      bMinX > segMaxX + EPS ||
      bMaxY < segMinY - EPS ||
      bMinY > segMaxY + EPS
    ) {
      continue;
    }
    if (crossesGeometry(p1, p2, barrier.geometry, barrier.isPolygon === true)) {
      crossed.push({
        id: barrier.id,
        kind: barrier.kind,
        ...(barrier.name !== undefined ? { name: barrier.name } : {}),
      });
    }
  }

  return { separated: crossed.length > 0, crossed };
}

/**
 * Determine whether two WGS-84 points `a` and `b` are separated by any linear
 * or polygonal barrier. Uses the symmetric midpoint tangent plane so
 * `separatedByBarrier(a, b, barriers)` is strictly identical to
 * `separatedByBarrier(b, a, barriers)`.
 */
export function separatedByBarrier(
  a: GeoPoint,
  b: GeoPoint,
  barriers: readonly BarrierFeature[],
  opts?: BarrierOptions & { readonly plane?: TangentPlane },
): BarrierSeparationResult {
  if (barriers.length === 0) return { separated: false, crossed: [] };
  const plane =
    opts?.plane ??
    createTangentPlane({
      lat: (a.lat + b.lat) * 0.5,
      lng: (a.lng + b.lng) * 0.5,
    });

  const planarBarriers: PlanarBarrierFeature[] = new Array(barriers.length);
  for (let i = 0; i < barriers.length; i += 1) {
    const barrier = barriers[i]!;
    planarBarriers[i] = {
      id: barrier.id,
      kind: barrier.kind,
      ...(barrier.name !== undefined ? { name: barrier.name } : {}),
      geometry: projectPolyline(plane, barrier.geometry),
      ...(barrier.isPolygon !== undefined ? { isPolygon: barrier.isPolygon } : {}),
    };
  }

  return separatedByBarrierPlanar(project(plane, a), project(plane, b), planarBarriers, opts);
}
