/**
 * Oriented street-side classification (JTS `Orientation.index`),
 * divided-carriageway corridor bands, and linear corridor frames.
 *
 * Pure geometric algebra only: when centerline geometry is missing or out of
 * reach, functions return `{ kind: "no_basis" }`; when geometry proves the
 * side question is not well-defined (on the centerline, inside a median,
 * hairpin on both sides, or vertex disagreement), functions return
 * `{ kind: "ill_posed" }`.
 */

import {
  blockBounds,
  isWithinBlockBounds,
  locateOnRun,
  type BlockBounds,
  type GeoCrossingRef,
  type PlanarCrossingRef,
} from "./linear.js";
import { createTangentPlane, isValidPlanarPoint, project, projectPolyline, type TangentPlane } from "./plane.js";
import {
  illPosed,
  noBasis,
  ok,
  type EpistemicResult,
  type GeoPoint,
  type GeoPolyline,
  type PlanarPoint,
  type PlanarPolyline,
} from "./types.js";

/** Maximum perpendicular distance from a street centerline to assign a side (meters). */
export const MAX_CENTERLINE_OFFSET_M = 80;

/** Points closer than this to a street centerline return `ill_posed: "on_line"` (meters). */
export const ON_LINE_TOLERANCE_M = 1.5;

/** Maximum lateral separation to group parallel same-name runs into one divided corridor band (meters). */
export const DIVIDED_CARRIAGEWAY_MAX_SEP_M = 40;

/** Distance tie threshold below which two adjoining segments are treated as equally near (meters). */
export const SEGMENT_TIE_M = 0.75;

/** Maximum additional distance to a second opposite-direction segment before flagging `street_on_both_sides` (meters). */
export const OPPOSITE_CORRIDOR_M = 25;

/** Cosine threshold (`cos 135° ≈ -0.7071`) defining opposite-direction street segments. */
export const OPPOSITE_COS = Math.cos((135 * Math.PI) / 180);

/** Minimum absolute cosine between local tangents (`|cos Δθ| >= 0.85`) to align parallel carriageways. */
export const PARALLEL_ALIGNMENT_MIN_COS = 0.85;

/** Cosine threshold (`cos 120° = -0.5`) confirming a point lies strictly between two parallel band runs. */
const MEDIAN_OPPOSITE_COS = -0.5;

/** Closest-point query result against a planar segment `a -> b`. */
export type SegmentProjection = {
  readonly distanceM: number;
  readonly interior: boolean;
  readonly foot: PlanarPoint;
  readonly toFoot: PlanarPoint;
  readonly t: number;
  readonly tangent: PlanarPoint;
};

/** Options controlling street-side classification. */
export type SideOptions = {
  readonly maxOffsetM?: number;
  readonly onLineToleranceM?: number;
  readonly segmentTieM?: number;
  readonly checkSelfBothSides?: boolean;
};

/** Options controlling corridor band construction and corridor framing. */
export type CorridorOptions = {
  readonly maxOffsetM?: number;
  readonly onLineToleranceM?: number;
  readonly dividedMaxSepM?: number;
  readonly parallelMinCos?: number;
  readonly blockMarginM?: number;
};

/** Signed side classification against a single run or corridor band. */
export type RunSideClassification = {
  readonly sign: -1 | 1;
  readonly offsetM: number;
  readonly distanceM: number;
};

/** Aligned parallel carriageway runs sharing one consistent left (`+1`) / right (`-1`) axis. */
export type CorridorBand = {
  /** Primary reference run (closest to the origin). */
  readonly primaryRun: PlanarPolyline;
  /** All runs in the band (`primaryRun` first), logically oriented in `primaryRun`'s local direction. */
  readonly runs: readonly PlanarPolyline[];
  /** Non-band runs supplied alongside the street (used for non-parallel hairpin/both-sides guards). */
  readonly nonBandRuns: readonly PlanarPolyline[];
  /** True when two or more parallel carriageways were grouped into one divided corridor band. */
  readonly isDivided: boolean;
  /** Maximum lateral separation across the grouped carriageways in meters (`0` for a single run). */
  readonly bandWidthM: number;
  /** Unit tangent vector of `primaryRun` at the anchor foot. */
  readonly localTangent: PlanarPoint;
};

/** Target classification relative to an established corridor frame. */
export type CorridorClassification = {
  readonly side: "same" | "across";
  readonly sign: -1 | 1;
  readonly offsetM: number;
  readonly distanceM: number;
  readonly s: number;
  readonly sameBlock: boolean;
  readonly crossedDividedBand: boolean;
};

/** Linear ordering entry along a corridor frame. */
export type AlongOrderEntry<T> = {
  readonly item: T;
  readonly s: number;
  readonly distanceM: number;
  readonly sameBlock: boolean;
};

/** Corridor frame operating in planar metric coordinates. */
export type PlanarCorridorFrame = {
  readonly origin: PlanarPoint;
  readonly originSign: -1 | 1;
  readonly originOffsetM: number;
  readonly originDistanceM: number;
  readonly originS: number;
  readonly band: CorridorBand;
  readonly block: BlockBounds<PlanarCrossingRef>;
  readonly maxOffsetM: number;
  readonly onLineToleranceM: number;
  classifyPlanar(target: PlanarPoint): EpistemicResult<CorridorClassification>;
  alongOrderPlanar<T extends { readonly point: PlanarPoint }>(
    targets: readonly T[],
  ): AlongOrderEntry<T>[];
};

/** Corridor frame operating on WGS-84 coordinates (backed by a local tangent plane). */
export type CorridorFrame = PlanarCorridorFrame & {
  readonly plane: TangentPlane;
  readonly originGeo: GeoPoint;
  classify(target: GeoPoint): EpistemicResult<CorridorClassification>;
  alongOrder<T extends { readonly location: GeoPoint }>(
    targets: readonly T[],
  ): AlongOrderEntry<T>[];
};

/**
 * Signed perpendicular offset of `point` from the directed line `a -> b` in meters.
 *
 * Equivalent to GEOS/JTS `Orientation.index` scaled to meters: positive on the
 * left of `a -> b`, negative on the right. Returns `null` for degenerate segments.
 */
export function signedOffsetPlanar(
  point: PlanarPoint,
  a: PlanarPoint,
  b: PlanarPoint,
): number | null {
  if (!isValidPlanarPoint(point) || !isValidPlanarPoint(a) || !isValidPlanarPoint(b)) return null;
  const dx = b.x - a.x;
  const dy = b.y - a.y;
  const length = Math.hypot(dx, dy);
  if (length === 0) return null;
  const cross = dx * (point.y - a.y) - dy * (point.x - a.x);
  return cross / length;
}

/** Signed perpendicular offset of WGS-84 `point` from segment `a -> b` in meters. */
export function signedOffsetGeo(
  point: GeoPoint,
  a: GeoPoint,
  b: GeoPoint,
  plane?: TangentPlane,
): number | null {
  const p = plane ?? createTangentPlane(point);
  return signedOffsetPlanar(project(p, point), project(p, a), project(p, b));
}

/** Clamped perpendicular projection from planar `point` onto segment `a -> b`. */
export function projectToSegmentPlanar(
  point: PlanarPoint,
  a: PlanarPoint,
  b: PlanarPoint,
): SegmentProjection {
  const dx = b.x - a.x;
  const dy = b.y - a.y;
  const len2 = dx * dx + dy * dy;
  if (len2 === 0) {
    const toFoot = { x: a.x - point.x, y: a.y - point.y };
    return {
      distanceM: Math.hypot(toFoot.x, toFoot.y),
      interior: false,
      foot: a,
      toFoot,
      t: 0,
      tangent: { x: 0, y: 0 },
    };
  }
  const len = Math.sqrt(len2);
  const t = ((point.x - a.x) * dx + (point.y - a.y) * dy) / len2;
  const clamped = Math.max(0, Math.min(1, t));
  const foot = { x: a.x + clamped * dx, y: a.y + clamped * dy };
  const toFoot = { x: foot.x - point.x, y: foot.y - point.y };
  return {
    distanceM: Math.hypot(toFoot.x, toFoot.y),
    interior: t > 0 && t < 1,
    foot,
    toFoot,
    t: clamped,
    tangent: { x: dx / len, y: dy / len },
  };
}

/** Nearest non-degenerate segment projection on a planar polyline. */
function nearestSegmentOnRun(
  point: PlanarPoint,
  run: PlanarPolyline,
): SegmentProjection | null {
  let best: SegmentProjection | null = null;
  for (let i = 0; i + 1 < run.length; i += 1) {
    const a = run[i]!;
    const b = run[i + 1]!;
    if (!isValidPlanarPoint(a) || !isValidPlanarPoint(b)) continue;
    if (a.x === b.x && a.y === b.y) continue;
    const proj = projectToSegmentPlanar(point, a, b);
    if (!best || proj.distanceM < best.distanceM) {
      best = proj;
    }
  }
  return best;
}

/**
 * Direction-independent check for whether street geometry lies on opposite sides
 * of `point` (between hairpin legs, switchbacks, or ungrouped split runs).
 */
export function streetOnBothSidesPlanar(
  point: PlanarPoint,
  runs: readonly PlanarPolyline[],
  opts?: { readonly oppositeCorridorM?: number; readonly oppositeCos?: number },
): boolean {
  const corridorM = opts?.oppositeCorridorM ?? OPPOSITE_CORRIDOR_M;
  const oppositeCos = opts?.oppositeCos ?? OPPOSITE_COS;

  type Foot = { distanceM: number; x: number; y: number };
  const feet: Foot[] = [];
  for (let r = 0; r < runs.length; r += 1) {
    const run = runs[r]!;
    for (let i = 0; i + 1 < run.length; i += 1) {
      const a = run[i]!;
      const b = run[i + 1]!;
      if (!isValidPlanarPoint(a) || !isValidPlanarPoint(b)) continue;
      if (a.x === b.x && a.y === b.y) continue;
      const proj = projectToSegmentPlanar(point, a, b);
      feet.push({ distanceM: proj.distanceM, x: proj.toFoot.x, y: proj.toFoot.y });
    }
  }
  if (feet.length < 2) return false;

  feet.sort((a, b) => a.distanceM - b.distanceM);
  const nearest = feet[0]!;
  if (nearest.distanceM === 0) return false;

  for (let i = 1; i < feet.length; i += 1) {
    const other = feet[i]!;
    if (other.distanceM - nearest.distanceM > corridorM) break;
    if (other.distanceM === 0) continue;
    const cos = (nearest.x * other.x + nearest.y * other.y) / (nearest.distanceM * other.distanceM);
    if (cos < oppositeCos) return true;
  }
  return false;
}

/** WGS-84 wrapper for `streetOnBothSidesPlanar`. */
export function streetOnBothSidesGeo(
  point: GeoPoint,
  runs: readonly GeoPolyline[],
  opts?: { readonly plane?: TangentPlane; readonly oppositeCorridorM?: number; readonly oppositeCos?: number },
): boolean {
  if (runs.length === 0) return false;
  const plane = opts?.plane ?? createTangentPlane(point);
  const planarRuns = runs.map((r) => projectPolyline(plane, r));
  return streetOnBothSidesPlanar(project(plane, point), planarRuns, opts);
}

/**
 * Evaluate a planar point's signed side against a single oriented polyline run.
 */
export function sideAgainstRunPlanar(
  point: PlanarPoint,
  run: PlanarPolyline,
  opts?: SideOptions,
): EpistemicResult<RunSideClassification> {
  const n = run.length;
  if (n < 2 || !isValidPlanarPoint(point)) {
    return noBasis("no_geometry");
  }
  const maxOffsetM = opts?.maxOffsetM ?? MAX_CENTERLINE_OFFSET_M;
  const onLineToleranceM = opts?.onLineToleranceM ?? ON_LINE_TOLERANCE_M;

  // Fast path for a single 2-vertex segment: zero allocations, no vertex disagreement or self-hairpin possible.
  if (n === 2) {
    const a = run[0]!;
    const b = run[1]!;
    if (!isValidPlanarPoint(a) || !isValidPlanarPoint(b)) return noBasis("no_geometry");
    const dx = b.x - a.x;
    const dy = b.y - a.y;
    const len2 = dx * dx + dy * dy;
    if (len2 === 0) return noBasis("no_geometry");
    const len = Math.sqrt(len2);
    const t = ((point.x - a.x) * dx + (point.y - a.y) * dy) / len2;
    const clamped = t < 0 ? 0 : t > 1 ? 1 : t;
    const dist = Math.hypot(point.x - (a.x + clamped * dx), point.y - (a.y + clamped * dy));
    if (dist > maxOffsetM) return noBasis("out_of_reach");
    if (dist < onLineToleranceM) return illPosed("on_line");
    const offsetM = (dx * (point.y - a.y) - dy * (point.x - a.x)) / len;
    return ok({ sign: offsetM >= 0 ? 1 : -1, offsetM, distanceM: dist });
  }

  const segmentTieM = opts?.segmentTieM ?? SEGMENT_TIE_M;
  const checkSelfBothSides = opts?.checkSelfBothSides ?? true;

  type Hit = { distanceM: number; offsetM: number };
  const hits: Hit[] = [];
  for (let i = 0; i + 1 < n; i += 1) {
    const a = run[i]!;
    const b = run[i + 1]!;
    const offsetM = signedOffsetPlanar(point, a, b);
    if (offsetM === null) continue;
    const proj = projectToSegmentPlanar(point, a, b);
    hits.push({ distanceM: proj.distanceM, offsetM });
  }
  if (hits.length === 0) return noBasis("no_geometry");

  hits.sort((x, y) => x.distanceM - y.distanceM);
  const best = hits[0]!;
  if (best.distanceM > maxOffsetM) return noBasis("out_of_reach");
  if (best.distanceM < onLineToleranceM) return illPosed("on_line");

  const sign: -1 | 1 = best.offsetM >= 0 ? 1 : -1;
  for (let i = 1; i < hits.length; i += 1) {
    const other = hits[i]!;
    if (other.distanceM - best.distanceM > segmentTieM) break;
    const otherSign: -1 | 1 = other.offsetM >= 0 ? 1 : -1;
    if (otherSign !== sign) {
      return illPosed("vertex_disagreement");
    }
  }

  if (checkSelfBothSides && streetOnBothSidesPlanar(point, [run])) {
    return illPosed("street_on_both_sides");
  }

  return ok({ sign, offsetM: best.offsetM, distanceM: best.distanceM });
}

/** WGS-84 wrapper for `sideAgainstRunPlanar`. */
export function sideAgainstRunGeo(
  point: GeoPoint,
  run: GeoPolyline,
  opts?: SideOptions & { readonly plane?: TangentPlane },
): EpistemicResult<RunSideClassification> {
  if (run.length < 2) return noBasis("no_geometry");
  const plane = opts?.plane ?? createTangentPlane(point);
  return sideAgainstRunPlanar(project(plane, point), projectPolyline(plane, run), opts);
}

/** Pick the index of the planar run nearest to `point` within `maxOffsetM`, or `null`. */
export function nearestRunIndexPlanar(
  point: PlanarPoint,
  runs: readonly PlanarPolyline[],
  maxOffsetM = MAX_CENTERLINE_OFFSET_M,
): number | null {
  if (!isValidPlanarPoint(point)) return null;
  let bestIdx: number | null = null;
  let bestDist = Infinity;
  for (let r = 0; r < runs.length; r += 1) {
    const proj = nearestSegmentOnRun(point, runs[r]!);
    if (proj && proj.distanceM < bestDist) {
      bestDist = proj.distanceM;
      bestIdx = r;
    }
  }
  if (bestIdx === null || bestDist > maxOffsetM) return null;
  return bestIdx;
}

/** Pick the index of the WGS-84 run nearest to `point` within `maxOffsetM`, or `null`. */
export function nearestRunIndexGeo(
  point: GeoPoint,
  runs: readonly GeoPolyline[],
  opts?: { readonly maxOffsetM?: number; readonly plane?: TangentPlane },
): number | null {
  if (runs.length === 0) return null;
  const plane = opts?.plane ?? createTangentPlane(point);
  const planarRuns = runs.map((r) => projectPolyline(plane, r));
  return nearestRunIndexPlanar(project(plane, point), planarRuns, opts?.maxOffsetM);
}

function reversePolyline(run: PlanarPolyline): PlanarPolyline {
  const out: PlanarPoint[] = new Array(run.length);
  for (let i = 0; i < run.length; i += 1) {
    out[i] = run[run.length - 1 - i]!;
  }
  return out;
}

/**
 * Group parallel same-name runs near `anchor` into a single tangent-aligned
 * corridor band (handling divided boulevards whose carriageways may be digitized
 * in opposite directions).
 */
export function buildCorridorBandPlanar(
  anchor: PlanarPoint,
  runs: readonly PlanarPolyline[],
  opts?: CorridorOptions,
): EpistemicResult<CorridorBand> {
  if (runs.length === 0 || !isValidPlanarPoint(anchor)) {
    return noBasis("no_geometry");
  }
  const maxOffsetM = opts?.maxOffsetM ?? MAX_CENTERLINE_OFFSET_M;
  const onLineToleranceM = opts?.onLineToleranceM ?? ON_LINE_TOLERANCE_M;
  const dividedMaxSepM = opts?.dividedMaxSepM ?? DIVIDED_CARRIAGEWAY_MAX_SEP_M;
  const parallelMinCos = opts?.parallelMinCos ?? PARALLEL_ALIGNMENT_MIN_COS;

  let anyValid = false;
  let primaryIdx = -1;
  let primaryProj: SegmentProjection | null = null;

  for (let r = 0; r < runs.length; r += 1) {
    const proj = nearestSegmentOnRun(anchor, runs[r]!);
    if (!proj) continue;
    anyValid = true;
    if (!primaryProj || proj.distanceM < primaryProj.distanceM) {
      primaryProj = proj;
      primaryIdx = r;
    }
  }

  if (!anyValid || !primaryProj || primaryIdx < 0) {
    return noBasis("no_geometry");
  }
  if (primaryProj.distanceM > maxOffsetM) {
    return noBasis("out_of_reach");
  }

  const primaryRun = runs[primaryIdx]!;
  const tPrimary = primaryProj.tangent;
  const nPrimary: PlanarPoint = { x: -tPrimary.y, y: tPrimary.x };
  const originFoot = primaryProj.foot;

  const alignedRuns: PlanarPolyline[] = [primaryRun];
  const nonBandRuns: PlanarPolyline[] = [];
  let minLat = 0;
  let maxLat = 0;

  for (let r = 0; r < runs.length; r += 1) {
    if (r === primaryIdx) continue;
    const cand = runs[r]!;
    const candProj = nearestSegmentOnRun(originFoot, cand);
    if (!candProj) continue;

    const dot = tPrimary.x * candProj.tangent.x + tPrimary.y * candProj.tangent.y;
    const dx = candProj.foot.x - originFoot.x;
    const dy = candProj.foot.y - originFoot.y;
    const latOffset = dx * nPrimary.x + dy * nPrimary.y;
    const lonOffset = dx * tPrimary.x + dy * tPrimary.y;
    const absLat = Math.abs(latOffset);
    const absLon = Math.abs(lonOffset);

    const isParallelSibling =
      candProj.distanceM <= dividedMaxSepM &&
      Math.abs(dot) >= parallelMinCos &&
      absLat >= onLineToleranceM &&
      absLat <= dividedMaxSepM &&
      absLon <= Math.max(15, absLat);

    if (isParallelSibling) {
      alignedRuns.push(dot < 0 ? reversePolyline(cand) : cand);
      if (latOffset < minLat) minLat = latOffset;
      if (latOffset > maxLat) maxLat = latOffset;
    } else {
      nonBandRuns.push(cand);
    }
  }

  return ok({
    primaryRun,
    runs: alignedRuns,
    nonBandRuns,
    isDivided: alignedRuns.length > 1,
    bandWidthM: maxLat - minLat,
    localTangent: tPrimary,
  });
}

/**
 * Classify a planar point against a precomputed `CorridorBand`.
 *
 * - Single-run bands reduce identically to `sideAgainstRunPlanar` plus
 *   non-band opposite-side guards.
 * - Multi-run divided bands return `ill_posed: "on_line"` within
 *   `onLineToleranceM` of any carriageway, `ill_posed: "in_median"` when
 *   strictly between parallel carriageways, and a unified sign outside the band.
 */
export function classifyAgainstBandPlanar(
  point: PlanarPoint,
  band: CorridorBand,
  opts?: {
    readonly maxOffsetM?: number;
    readonly onLineToleranceM?: number;
    readonly checkNonBandBothSides?: boolean;
  },
): EpistemicResult<RunSideClassification> {
  if (!isValidPlanarPoint(point)) return noBasis("no_geometry");
  const maxOffsetM = opts?.maxOffsetM ?? MAX_CENTERLINE_OFFSET_M;
  const onLineToleranceM = opts?.onLineToleranceM ?? ON_LINE_TOLERANCE_M;
  const checkNonBandBothSides = opts?.checkNonBandBothSides ?? true;

  if (!band.isDivided) {
    const res = sideAgainstRunPlanar(point, band.primaryRun, {
      maxOffsetM,
      onLineToleranceM,
      checkSelfBothSides: true,
    });
    if (res.kind !== "ok") return res;
    if (
      checkNonBandBothSides &&
      band.nonBandRuns.length > 0 &&
      streetOnBothSidesPlanar(point, [band.primaryRun, ...band.nonBandRuns])
    ) {
      return illPosed("street_on_both_sides");
    }
    return res;
  }

  // Divided carriageway band: evaluate distance & aligned orientation against each run in the band.
  type BandEval = {
    readonly res: EpistemicResult<RunSideClassification>;
    readonly proj: SegmentProjection;
  };

  const evals: BandEval[] = [];
  let nearestIdx = -1;
  let minDist = Infinity;

  for (let i = 0; i < band.runs.length; i += 1) {
    const run = band.runs[i]!;
    const proj = nearestSegmentOnRun(point, run);
    if (!proj) continue;
    const res = sideAgainstRunPlanar(point, run, {
      maxOffsetM: Infinity,
      onLineToleranceM,
      checkSelfBothSides: false,
    });
    if (proj.distanceM < minDist) {
      minDist = proj.distanceM;
      nearestIdx = evals.length;
    }
    evals.push({ res, proj });
  }

  if (nearestIdx < 0) return noBasis("no_geometry");
  if (minDist > maxOffsetM) return noBasis("out_of_reach");

  // On-line against ANY carriageway in the band is ill-posed.
  for (let i = 0; i < evals.length; i += 1) {
    const e = evals[i]!;
    if (e.res.kind === "ill_posed" && e.res.reason === "on_line") {
      return illPosed("on_line");
    }
  }

  const nearest = evals[nearestIdx]!;
  if (nearest.res.kind !== "ok") return nearest.res;

  // Check whether `point` sits strictly between two aligned carriageways (median island).
  for (let i = 0; i < evals.length; i += 1) {
    const a = evals[i]!;
    if (a.res.kind !== "ok") continue;
    for (let j = i + 1; j < evals.length; j += 1) {
      const b = evals[j]!;
      if (b.res.kind !== "ok") continue;
      if (a.res.value.sign !== b.res.value.sign) {
        const da = a.proj.distanceM;
        const db = b.proj.distanceM;
        if (da > 0 && db > 0) {
          const cos =
            (a.proj.toFoot.x * b.proj.toFoot.x + a.proj.toFoot.y * b.proj.toFoot.y) / (da * db);
          if (cos < MEDIAN_OPPOSITE_COS) {
            return illPosed("in_median");
          }
        }
      }
    }
  }

  // Check self-hairpin on the nearest carriageway or non-band runs lying on the opposite side.
  if (streetOnBothSidesPlanar(point, [band.runs[nearestIdx]!])) {
    return illPosed("street_on_both_sides");
  }
  if (
    checkNonBandBothSides &&
    band.nonBandRuns.length > 0 &&
    streetOnBothSidesPlanar(point, [...band.runs, ...band.nonBandRuns])
  ) {
    return illPosed("street_on_both_sides");
  }

  return nearest.res;
}

/**
 * Establish a planar corridor frame at `origin` over a street's centerline runs
 * and optional crossings along that street.
 */
export function corridorFramePlanar(
  origin: PlanarPoint,
  streetRuns: readonly PlanarPolyline[],
  crossings: readonly PlanarCrossingRef[] = [],
  opts?: CorridorOptions,
): EpistemicResult<PlanarCorridorFrame> {
  const maxOffsetM = opts?.maxOffsetM ?? MAX_CENTERLINE_OFFSET_M;
  const onLineToleranceM = opts?.onLineToleranceM ?? ON_LINE_TOLERANCE_M;

  const bandRes = buildCorridorBandPlanar(origin, streetRuns, opts);
  if (bandRes.kind !== "ok") return bandRes;
  const band = bandRes.value;

  const originSide = classifyAgainstBandPlanar(origin, band, { maxOffsetM, onLineToleranceM });
  if (originSide.kind !== "ok") return originSide;

  const originLoc = locateOnRun(band.primaryRun, origin);
  if (!originLoc) return noBasis("no_geometry");

  const block = blockBounds(band.primaryRun, crossings, originLoc.s, {
    maxOffsetM: maxOffsetM + band.bandWidthM,
    ...(opts?.blockMarginM !== undefined ? { marginM: opts.blockMarginM } : {}),
  });

  const frame: PlanarCorridorFrame = {
    origin,
    originSign: originSide.value.sign,
    originOffsetM: originSide.value.offsetM,
    originDistanceM: originSide.value.distanceM,
    originS: originLoc.s,
    band,
    block,
    maxOffsetM,
    onLineToleranceM,
    classifyPlanar(target: PlanarPoint): EpistemicResult<CorridorClassification> {
      const targetSide = classifyAgainstBandPlanar(target, band, {
        maxOffsetM,
        onLineToleranceM,
        checkNonBandBothSides: false,
      });
      if (targetSide.kind !== "ok") return targetSide;
      const loc = locateOnRun(band.primaryRun, target);
      if (!loc) return noBasis("no_geometry");
      const side: "same" | "across" = targetSide.value.sign === originSide.value.sign ? "same" : "across";
      return ok({
        side,
        sign: targetSide.value.sign,
        offsetM: targetSide.value.offsetM,
        distanceM: targetSide.value.distanceM,
        s: loc.s,
        sameBlock: isWithinBlockBounds(block, loc.s),
        crossedDividedBand: side === "across" && band.isDivided,
      });
    },
    alongOrderPlanar<T extends { readonly point: PlanarPoint }>(
      targets: readonly T[],
    ): AlongOrderEntry<T>[] {
      const out: AlongOrderEntry<T>[] = [];
      for (let i = 0; i < targets.length; i += 1) {
        const item = targets[i]!;
        const loc = locateOnRun(band.primaryRun, item.point);
        if (!loc) continue;
        // Measure distance against the band so far-side targets on a divided avenue remain ordered.
        let minDist = loc.perpendicularDistM;
        if (band.isDivided) {
          for (let r = 1; r < band.runs.length; r += 1) {
            const p = nearestSegmentOnRun(item.point, band.runs[r]!);
            if (p && p.distanceM < minDist) minDist = p.distanceM;
          }
        }
        if (minDist > maxOffsetM) continue;
        out.push({
          item,
          s: loc.s,
          distanceM: minDist,
          sameBlock: isWithinBlockBounds(block, loc.s),
        });
      }
      out.sort((a, b) => a.s - b.s || a.distanceM - b.distanceM);
      return out;
    },
  };

  return ok(frame);
}

/**
 * Establish a WGS-84 corridor frame at `origin` over a street's centerline runs
 * and optional crossings along that street.
 */
export function corridorFrame(
  origin: GeoPoint,
  streetRuns: readonly GeoPolyline[],
  crossings: readonly GeoCrossingRef[] = [],
  opts?: CorridorOptions & { readonly plane?: TangentPlane },
): EpistemicResult<CorridorFrame> {
  if (streetRuns.length === 0) return noBasis("no_geometry");
  const plane = opts?.plane ?? createTangentPlane(origin);
  const planarOrigin = project(plane, origin);
  const planarRuns = streetRuns.map((r) => projectPolyline(plane, r));
  const planarCrossings: PlanarCrossingRef[] = crossings.map((c) => ({
    id: c.id,
    point: project(plane, c.location),
    ...(c.streets !== undefined ? { streets: c.streets } : {}),
  }));

  const planarRes = corridorFramePlanar(planarOrigin, planarRuns, planarCrossings, opts);
  if (planarRes.kind !== "ok") return planarRes;
  const inner = planarRes.value;

  const frame: CorridorFrame = {
    ...inner,
    plane,
    originGeo: origin,
    classify(target: GeoPoint): EpistemicResult<CorridorClassification> {
      return inner.classifyPlanar(project(plane, target));
    },
    alongOrder<T extends { readonly location: GeoPoint }>(
      targets: readonly T[],
    ): AlongOrderEntry<T>[] {
      const mapped = targets.map((item) => ({ item, point: project(plane, item.location) }));
      return inner.alongOrderPlanar(mapped).map((entry) => ({
        item: entry.item.item,
        s: entry.s,
        distanceM: entry.distanceM,
        sameBlock: entry.sameBlock,
      }));
    },
  };

  return ok(frame);
}
