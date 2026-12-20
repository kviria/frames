/**
 * Tangent-plane metric projection, haversine/planar distances, bearings,
 * relative angles, and 8-way compass classification.
 */

import { COMPASS_8, type Compass8, type GeoPoint, type GeoPolyline, type PlanarPoint, type PlanarPolyline } from "./types.js";

/** Mean spherical Earth radius used for haversine distances (meters). */
export const EARTH_RADIUS_M = 6_371_000;

/** Equirectangular metric degree length on WGS-84 (`a * pi / 180`, rounded). */
export const METERS_PER_DEG_LAT = 111_320;

const DEG_TO_RAD = Math.PI / 180;
const RAD_TO_DEG = 180 / Math.PI;

/** Local equirectangular tangent plane centered on a WGS-84 origin. */
export type TangentPlane = {
  readonly origin: GeoPoint;
  readonly cosLat: number;
  readonly metersPerDegLat: number;
  readonly metersPerDegLng: number;
  project(point: GeoPoint): PlanarPoint;
  unproject(point: PlanarPoint): GeoPoint;
};

/** Longitude cosine scale factor at a given latitude in degrees. */
export function latScaleFor(lat: number): number {
  return Math.cos(lat * DEG_TO_RAD);
}

/** Check whether a WGS-84 geographic point has finite coordinates in valid bounds. */
export function isValidGeoPoint(point: GeoPoint): boolean {
  return (
    Number.isFinite(point.lat) &&
    Number.isFinite(point.lng) &&
    point.lat >= -90 &&
    point.lat <= 90 &&
    point.lng >= -180 &&
    point.lng <= 180
  );
}

/** Check whether a planar Cartesian point has finite coordinates. */
export function isValidPlanarPoint(point: PlanarPoint): boolean {
  return Number.isFinite(point.x) && Number.isFinite(point.y);
}

/**
 * Create a local equirectangular tangent plane centered at `origin`.
 *
 * Accurate to `< 0.01%` relative distance error across urban radii up to `2 km`,
 * with `+x` pointing East and `+y` pointing North.
 */
export function createTangentPlane(origin: GeoPoint): TangentPlane {
  if (!Number.isFinite(origin.lat) || !Number.isFinite(origin.lng)) {
    throw new RangeError(`tangent plane origin must be finite, got (${origin.lat}, ${origin.lng})`);
  }
  if (origin.lat < -89.9 || origin.lat > 89.9) {
    throw new RangeError(`tangent plane origin latitude must be within [-89.9, 89.9], got ${origin.lat}`);
  }
  if (origin.lng < -180 || origin.lng > 180) {
    throw new RangeError(`tangent plane origin longitude must be within [-180, 180], got ${origin.lng}`);
  }

  const cosLat = latScaleFor(origin.lat);
  const metersPerDegLng = METERS_PER_DEG_LAT * cosLat;

  return {
    origin,
    cosLat,
    metersPerDegLat: METERS_PER_DEG_LAT,
    metersPerDegLng,
    project(point: GeoPoint): PlanarPoint {
      return {
        x: (point.lng - origin.lng) * metersPerDegLng,
        y: (point.lat - origin.lat) * METERS_PER_DEG_LAT,
      };
    },
    unproject(point: PlanarPoint): GeoPoint {
      return {
        lat: origin.lat + point.y / METERS_PER_DEG_LAT,
        lng: origin.lng + point.x / metersPerDegLng,
      };
    },
  };
}

/** Project a WGS-84 point onto a tangent plane (meters East/North of origin). */
export function project(plane: TangentPlane, point: GeoPoint): PlanarPoint {
  return plane.project(point);
}

/** Unproject a planar metric point back to WGS-84 decimal degrees. */
export function unproject(plane: TangentPlane, point: PlanarPoint): GeoPoint {
  return plane.unproject(point);
}

/** Project a WGS-84 polyline onto a tangent plane. */
export function projectPolyline(plane: TangentPlane, line: GeoPolyline): PlanarPolyline {
  const out: PlanarPoint[] = new Array(line.length);
  for (let i = 0; i < line.length; i += 1) {
    out[i] = plane.project(line[i]!);
  }
  return out;
}

/** Unproject a planar polyline back to WGS-84 decimal degrees. */
export function unprojectPolyline(plane: TangentPlane, line: PlanarPolyline): GeoPolyline {
  const out: GeoPoint[] = new Array(line.length);
  for (let i = 0; i < line.length; i += 1) {
    out[i] = plane.unproject(line[i]!);
  }
  return out;
}

/** Great-circle haversine distance between two WGS-84 points in meters. */
export function distanceM(a: GeoPoint, b: GeoPoint): number {
  const dLat = (b.lat - a.lat) * DEG_TO_RAD;
  const dLng = (b.lng - a.lng) * DEG_TO_RAD;
  const sinLat = Math.sin(dLat * 0.5);
  const sinLng = Math.sin(dLng * 0.5);
  const h =
    sinLat * sinLat +
    Math.cos(a.lat * DEG_TO_RAD) * Math.cos(b.lat * DEG_TO_RAD) * sinLng * sinLng;
  return 2 * EARTH_RADIUS_M * Math.asin(Math.min(1, Math.sqrt(Math.max(0, h))));
}

/** Euclidean distance between two planar points in meters. */
export function planarDistanceM(a: PlanarPoint, b: PlanarPoint): number {
  return Math.hypot(b.x - a.x, b.y - a.y);
}

/**
 * Validate and normalize a compass heading in degrees clockwise from true North.
 *
 * Accepts finite values in `[0, 360]`, wrapping `360` to `0`.
 * Rejects `NaN`, `Infinity`, `< 0`, or `> 360` by returning `null`.
 */
export function normalizeHeading(deg: number): number | null {
  if (!Number.isFinite(deg) || deg < 0 || deg > 360) return null;
  if (deg === 360 || deg === 0) return 0;
  return deg;
}

/** Wrap any finite angle in degrees into `[0, 360)`. */
export function wrapDeg360(deg: number): number {
  const wrapped = ((deg % 360) + 360) % 360;
  return wrapped === 360 || wrapped === 0 ? 0 : wrapped;
}

/**
 * Initial great-circle bearing from `from` to `to` in `[0, 360)` degrees
 * clockwise from true North. Returns `0` when both points are identical.
 */
export function bearingDeg(from: GeoPoint, to: GeoPoint): number {
  if (from.lat === to.lat && from.lng === to.lng) return 0;
  const lat1 = from.lat * DEG_TO_RAD;
  const lat2 = to.lat * DEG_TO_RAD;
  const dLng = (to.lng - from.lng) * DEG_TO_RAD;
  const y = Math.sin(dLng) * Math.cos(lat2);
  const x = Math.cos(lat1) * Math.sin(lat2) - Math.sin(lat1) * Math.cos(lat2) * Math.cos(dLng);
  return wrapDeg360(Math.atan2(y, x) * RAD_TO_DEG);
}

/**
 * Planar azimuth from `from` to `to` in `[0, 360)` degrees clockwise from `+y` (North).
 * Returns `0` when both points are identical.
 */
export function planarBearingDeg(from: PlanarPoint, to: PlanarPoint): number {
  const dx = to.x - from.x;
  const dy = to.y - from.y;
  if (dx === 0 && dy === 0) return 0;
  return wrapDeg360(Math.atan2(dx, dy) * RAD_TO_DEG);
}

/**
 * Signed relative angle of `bearing` with respect to `heading` in `(-180, +180]`.
 *
 * Positive angles are clockwise (to the right of `heading`); negative angles
 * are counter-clockwise (to the left of `heading`); `+180` is directly behind.
 */
export function relativeAngleDeg(headingDeg: number, bearing: number): number {
  let diff = ((bearing - headingDeg) % 360 + 360) % 360;
  if (diff > 180) diff -= 360;
  return diff === 0 ? 0 : diff;
}

/** Map a compass bearing in degrees clockwise from North to its 8-way compass label. */
export function compass8(bearing: number): Compass8 {
  const wrapped = wrapDeg360(bearing);
  const idx = Math.floor(((wrapped + 22.5) % 360) / 45) % 8;
  return COMPASS_8[idx]!;
}
