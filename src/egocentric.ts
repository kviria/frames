/**
 * Egocentric (relative) reference frame based on Freksa's Double-Cross Calculus
 * and Frank's directional cone calculus with explicit boundary tolerance bands
 * and separate `stationary` vs `corridor` modes.
 */

import {
  bearingDeg,
  compass8,
  distanceM,
  isValidGeoPoint,
  isValidPlanarPoint,
  normalizeHeading,
  planarBearingDeg,
  planarDistanceM,
  relativeAngleDeg,
} from "./plane.js";
import type { CorridorFrame, PlanarCorridorFrame } from "./side.js";
import {
  ambiguous,
  illPosed,
  noBasis,
  ok,
  SECTORS_8,
  type CoarseSector,
  type Compass8,
  type EpistemicResult,
  type GeoPoint,
  type PlanarPoint,
  type Sector8,
} from "./types.js";

/** Minimum distance below which egocentric direction is refused as `too_close` (meters). */
export const RELATIVE_MIN_M = 10;

/** Default angular dead-zone (`ε`) around stationary cone boundaries (degrees). */
export const DEFAULT_BOUNDARY_TOLERANCE_DEG = 5;

/** Default maximum relative angle for `"on my right"` / `"on my left"` in corridor mode (degrees). */
export const CORRIDOR_RIGHT_MAX_DEG = 110;

/** Minimum `|cos Δθ|` between observer heading and street tangent for corridor-side alignment (`60°`). */
const CORRIDOR_HEADING_MIN_COS = 0.5;

const DEG_TO_RAD = Math.PI / 180;

/** Operating mode for egocentric directional framing. */
export type EgocentricMode = "stationary" | "corridor";

/** Options for WGS-84 egocentric classification and directional predicates. */
export type EgocentricOptions = {
  readonly mode?: EgocentricMode;
  readonly minDistM?: number;
  readonly boundaryToleranceDeg?: number;
  readonly corridorRightMaxDeg?: number;
  readonly corridorFrame?: CorridorFrame;
};

/** Options for planar egocentric classification and directional predicates. */
export type PlanarEgocentricOptions = {
  readonly mode?: EgocentricMode;
  readonly minDistM?: number;
  readonly boundaryToleranceDeg?: number;
  readonly corridorRightMaxDeg?: number;
  readonly corridorFrame?: PlanarCorridorFrame;
};

/** Resolved egocentric classification of a target seen from an oriented observer. */
export type EgocentricClassification = {
  readonly bearingDeg: number;
  readonly relativeAngleDeg: number;
  readonly distanceM: number;
  readonly compass: Compass8;
  readonly sector8: Sector8;
  readonly coarse: CoarseSector;
  readonly corridorAligned?: boolean;
};

const COARSE_SET: ReadonlySet<string> = new Set<CoarseSector>(["ahead", "right", "behind", "left"]);

function isCoarseSector(direction: CoarseSector | Sector8): direction is CoarseSector {
  return COARSE_SET.has(direction);
}

/**
 * Map a signed relative angle in `(-180, +180]` to one of 8 × 45° sectors
 * centered on `0°` (`ahead`).
 */
export function classifySector8(relativeDeg: number): Sector8 {
  const shifted = (((relativeDeg % 360) + 360 + 22.5) % 360);
  const idx = Math.floor(shifted / 45) % 8;
  return SECTORS_8[idx]!;
}

type CorridorAlignment =
  | { readonly aligned: false }
  | {
      readonly aligned: true;
      readonly corridorRightSign: -1 | 1;
      readonly corridorLeftSign: -1 | 1;
    };

function resolveCorridorAlignment(
  headingDeg: number,
  frame: PlanarCorridorFrame | undefined,
): CorridorAlignment {
  if (!frame) return { aligned: false };
  const rad = headingDeg * DEG_TO_RAD;
  // Heading 0° = North (+y), 90° = East (+x).
  const hx = Math.sin(rad);
  const hy = Math.cos(rad);
  const t = frame.band.localTangent;
  const dot = hx * t.x + hy * t.y;
  if (Math.abs(dot) < CORRIDOR_HEADING_MIN_COS) {
    return { aligned: false };
  }
  // JTS signedOffset is +1 on the left of `t`, -1 on the right of `t`.
  const corridorRightSign: -1 | 1 = dot > 0 ? -1 : 1;
  const corridorLeftSign: -1 | 1 = corridorRightSign === 1 ? -1 : 1;
  return { aligned: true, corridorRightSign, corridorLeftSign };
}

function classifyFromKinematics(
  dist: number,
  bearing: number,
  heading: number,
  mode: EgocentricMode,
  minDistM: number,
  boundaryToleranceDeg: number,
  corridorRightMaxDeg: number,
  corridorAligned: boolean | undefined,
): EpistemicResult<EgocentricClassification> {
  if (!Number.isFinite(dist)) {
    return noBasis("no_geometry");
  }
  if (dist < minDistM) {
    return ambiguous("too_close");
  }
  const rel = relativeAngleDeg(heading, bearing);
  const absRel = Math.abs(rel);
  const eps = Math.max(0, Math.min(22.5, boundaryToleranceDeg));
  const sector8 = classifySector8(rel);
  const compass = compass8(bearing);

  let coarse: CoarseSector;
  if (mode === "stationary") {
    if (eps > 0) {
      if (absRel < 45 - eps) {
        coarse = "ahead";
      } else if (absRel > 45 + eps && absRel < 135 - eps) {
        coarse = rel > 0 ? "right" : "left";
      } else if (absRel > 135 + eps) {
        coarse = "behind";
      } else {
        return ambiguous("cone_boundary");
      }
    } else if (absRel <= 45) {
      coarse = "ahead";
    } else if (absRel <= 135) {
      coarse = rel > 0 ? "right" : "left";
    } else {
      coarse = "behind";
    }
  } else {
    const maxSide = Math.max(45, Math.min(135, corridorRightMaxDeg));
    if (absRel > maxSide) {
      coarse = "behind";
    } else if (eps > 0) {
      if (absRel < 45 - eps) {
        coarse = "ahead";
      } else if (absRel > 45 + eps) {
        coarse = rel > 0 ? "right" : "left";
      } else {
        return ambiguous("cone_boundary");
      }
    } else if (absRel <= 45) {
      coarse = "ahead";
    } else {
      coarse = rel > 0 ? "right" : "left";
    }
  }

  return ok({
    bearingDeg: bearing,
    relativeAngleDeg: rel,
    distanceM: dist,
    compass,
    sector8,
    coarse,
    ...(corridorAligned !== undefined ? { corridorAligned } : {}),
  });
}

function evaluateDirectionFromKinematics(
  dist: number,
  bearing: number,
  heading: number,
  direction: CoarseSector | Sector8,
  mode: EgocentricMode,
  minDistM: number,
  boundaryToleranceDeg: number,
  corridorRightMaxDeg: number,
  alignment: CorridorAlignment,
  targetSign: -1 | 1 | null,
): EpistemicResult<boolean> {
  if (!Number.isFinite(dist)) {
    return noBasis("no_geometry");
  }
  if (dist < minDistM) {
    return ambiguous("too_close");
  }
  const rel = relativeAngleDeg(heading, bearing);
  const absRel = Math.abs(rel);
  const eps = Math.max(0, Math.min(22.5, boundaryToleranceDeg));

  // Diagonal 8-sector queries (`ahead-right`, `behind-left`, etc.).
  if (!isCoarseSector(direction)) {
    const sector8 = classifySector8(rel);
    if (sector8 !== direction) return ok(false);
    if (mode === "corridor" && alignment.aligned && targetSign !== null) {
      if (direction === "ahead-right" && targetSign === alignment.corridorLeftSign) return ok(false);
      if (direction === "ahead-left" && targetSign === alignment.corridorRightSign) return ok(false);
    }
    return ok(true);
  }

  if (mode === "stationary") {
    if (direction === "ahead") {
      if (eps > 0) {
        if (absRel < 45 - eps) return ok(true);
        if (absRel > 45 + eps) return ok(false);
        return ambiguous("cone_boundary");
      }
      return ok(absRel <= 45);
    }
    if (direction === "behind") {
      if (eps > 0) {
        if (absRel > 135 + eps) return ok(true);
        if (absRel < 135 - eps) return ok(false);
        return ambiguous("cone_boundary");
      }
      return ok(absRel > 135);
    }
    // `right` or `left`: strictly excludes |rel| > 135° regardless of tolerance.
    const wantPositive = direction === "right";
    if (rel === 0 || absRel === 180) return ok(false);
    if ((wantPositive && rel < 0) || (!wantPositive && rel > 0)) return ok(false);
    if (eps > 0) {
      if (absRel > 45 + eps && absRel < 135 - eps) return ok(true);
      if (absRel < 45 - eps || absRel > 135 + eps) return ok(false);
      return ambiguous("cone_boundary");
    }
    return ok(absRel > 45 && absRel <= 135);
  }

  // `corridor` mode: walking or driving along a street.
  const maxSide = Math.max(45, Math.min(135, corridorRightMaxDeg));
  if (direction === "ahead") {
    if (eps > 0) {
      if (absRel < 45 - eps) return ok(true);
      if (absRel > 45 + eps) return ok(false);
      return ambiguous("cone_boundary");
    }
    return ok(absRel <= 45);
  }
  if (direction === "behind") {
    return ok(absRel > maxSide);
  }
  if (direction === "right") {
    if (rel <= 0 || rel > maxSide) return ok(false);
    if (alignment.aligned && targetSign !== null && targetSign === alignment.corridorLeftSign) {
      return ok(false);
    }
    return ok(true);
  }
  // direction === "left"
  if (rel >= 0 || rel < -maxSide) return ok(false);
  if (alignment.aligned && targetSign !== null && targetSign === alignment.corridorRightSign) {
    return ok(false);
  }
  return ok(true);
}

/**
 * Classify a planar `target` relative to an observer at `observer` facing `headingDeg`
 * (degrees clockwise from `+y` / North).
 */
export function classifyEgocentricPlanar(
  observer: PlanarPoint,
  headingDeg: number,
  target: PlanarPoint,
  opts?: PlanarEgocentricOptions,
): EpistemicResult<EgocentricClassification> {
  const heading = normalizeHeading(headingDeg);
  if (heading === null) return illPosed("invalid_heading");
  if (!isValidPlanarPoint(observer) || !isValidPlanarPoint(target)) {
    return noBasis("no_geometry");
  }

  const mode = opts?.mode ?? "stationary";
  const minDistM = opts?.minDistM ?? RELATIVE_MIN_M;
  const eps = opts?.boundaryToleranceDeg ?? DEFAULT_BOUNDARY_TOLERANCE_DEG;
  const corridorRightMaxDeg = opts?.corridorRightMaxDeg ?? CORRIDOR_RIGHT_MAX_DEG;
  const alignment = mode === "corridor" ? resolveCorridorAlignment(heading, opts?.corridorFrame) : undefined;

  return classifyFromKinematics(
    planarDistanceM(observer, target),
    planarBearingDeg(observer, target),
    heading,
    mode,
    minDistM,
    eps,
    corridorRightMaxDeg,
    alignment?.aligned,
  );
}

/**
 * Classify a WGS-84 `target` relative to an observer at `observer` facing `headingDeg`
 * (degrees clockwise from true North).
 */
export function classifyEgocentric(
  observer: GeoPoint,
  headingDeg: number,
  target: GeoPoint,
  opts?: EgocentricOptions,
): EpistemicResult<EgocentricClassification> {
  const heading = normalizeHeading(headingDeg);
  if (heading === null) return illPosed("invalid_heading");
  if (!isValidGeoPoint(observer) || !isValidGeoPoint(target)) {
    return noBasis("no_geometry");
  }

  const mode = opts?.mode ?? "stationary";
  const minDistM = opts?.minDistM ?? RELATIVE_MIN_M;
  const eps = opts?.boundaryToleranceDeg ?? DEFAULT_BOUNDARY_TOLERANCE_DEG;
  const corridorRightMaxDeg = opts?.corridorRightMaxDeg ?? CORRIDOR_RIGHT_MAX_DEG;
  const alignment = mode === "corridor" ? resolveCorridorAlignment(heading, opts?.corridorFrame) : undefined;

  return classifyFromKinematics(
    distanceM(observer, target),
    bearingDeg(observer, target),
    heading,
    mode,
    minDistM,
    eps,
    corridorRightMaxDeg,
    alignment?.aligned,
  );
}

/**
 * Test whether a planar `target` lies in the requested egocentric `direction`
 * (`ahead`, `right`, `left`, `behind`, or any 8-way sector) from `observer`.
 *
 * In `"corridor"` mode, `"right"` spans `(0°, +corridorRightMaxDeg]` (default `+110°`)
 * and excludes targets sitting on the opposite (left) side of the corridor centerline;
 * `"left"` mirrors symmetrically on `[-corridorRightMaxDeg, 0°)`.
 */
export function inDirectionPlanar(
  observer: PlanarPoint,
  headingDeg: number,
  target: PlanarPoint,
  direction: CoarseSector | Sector8,
  opts?: PlanarEgocentricOptions,
): EpistemicResult<boolean> {
  const heading = normalizeHeading(headingDeg);
  if (heading === null) return illPosed("invalid_heading");
  if (!isValidPlanarPoint(observer) || !isValidPlanarPoint(target)) {
    return noBasis("no_geometry");
  }

  const mode = opts?.mode ?? "stationary";
  const minDistM = opts?.minDistM ?? RELATIVE_MIN_M;
  const eps = opts?.boundaryToleranceDeg ?? DEFAULT_BOUNDARY_TOLERANCE_DEG;
  const corridorRightMaxDeg = opts?.corridorRightMaxDeg ?? CORRIDOR_RIGHT_MAX_DEG;
  const alignment = mode === "corridor" ? resolveCorridorAlignment(heading, opts?.corridorFrame) : { aligned: false as const };

  let targetSign: -1 | 1 | null = null;
  if (alignment.aligned && opts?.corridorFrame) {
    const classified = opts.corridorFrame.classifyPlanar(target);
    if (classified.kind === "ok") targetSign = classified.value.sign;
  }

  return evaluateDirectionFromKinematics(
    planarDistanceM(observer, target),
    planarBearingDeg(observer, target),
    heading,
    direction,
    mode,
    minDistM,
    eps,
    corridorRightMaxDeg,
    alignment,
    targetSign,
  );
}

/**
 * Test whether a WGS-84 `target` lies in the requested egocentric `direction`
 * from an oriented observer.
 */
export function inDirection(
  observer: GeoPoint,
  headingDeg: number,
  target: GeoPoint,
  direction: CoarseSector | Sector8,
  opts?: EgocentricOptions,
): EpistemicResult<boolean> {
  const heading = normalizeHeading(headingDeg);
  if (heading === null) return illPosed("invalid_heading");
  if (!isValidGeoPoint(observer) || !isValidGeoPoint(target)) {
    return noBasis("no_geometry");
  }

  const mode = opts?.mode ?? "stationary";
  const minDistM = opts?.minDistM ?? RELATIVE_MIN_M;
  const eps = opts?.boundaryToleranceDeg ?? DEFAULT_BOUNDARY_TOLERANCE_DEG;
  const corridorRightMaxDeg = opts?.corridorRightMaxDeg ?? CORRIDOR_RIGHT_MAX_DEG;
  const alignment = mode === "corridor" ? resolveCorridorAlignment(heading, opts?.corridorFrame) : { aligned: false as const };

  let targetSign: -1 | 1 | null = null;
  if (alignment.aligned && opts?.corridorFrame) {
    const classified = opts.corridorFrame.classify(target);
    if (classified.kind === "ok") targetSign = classified.value.sign;
  }

  return evaluateDirectionFromKinematics(
    distanceM(observer, target),
    bearingDeg(observer, target),
    heading,
    direction,
    mode,
    minDistM,
    eps,
    corridorRightMaxDeg,
    alignment,
    targetSign,
  );
}
