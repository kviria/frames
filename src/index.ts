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

export {
  COMPASS_8,
  SECTORS_8,
  ambiguous,
  illPosed,
  noBasis,
  ok,
  type AmbiguousReason,
  type CoarseSector,
  type Compass8,
  type EpistemicResult,
  type GeoPoint,
  type GeoPolyline,
  type IllPosedReason,
  type NoBasisReason,
  type PlanarPoint,
  type PlanarPolyline,
  type Sector8,
} from "./types.js";

export {
  EARTH_RADIUS_M,
  METERS_PER_DEG_LAT,
  bearingDeg,
  compass8,
  createTangentPlane,
  distanceM,
  isValidGeoPoint,
  isValidPlanarPoint,
  latScaleFor,
  normalizeHeading,
  planarBearingDeg,
  planarDistanceM,
  project,
  projectPolyline,
  relativeAngleDeg,
  unproject,
  unprojectPolyline,
  wrapDeg360,
  type TangentPlane,
} from "./plane.js";

export {
  COLOCATED_DOORS_M,
  blockBounds,
  blockBoundsGeo,
  blockEnds,
  blockEndsGeo,
  groupRowPositions,
  isWithinBlockBounds,
  locateOnRun,
  locateOnRunGeo,
  polylineLengthGeoM,
  polylineLengthM,
  type BlockBounds,
  type BlockEndsResult,
  type BlockLinearOptions,
  type GeoCrossingRef,
  type LinearLocation,
  type PlanarCrossingRef,
  type RowGroup,
} from "./linear.js";

export {
  DIVIDED_CARRIAGEWAY_MAX_SEP_M,
  MAX_CENTERLINE_OFFSET_M,
  ON_LINE_TOLERANCE_M,
  OPPOSITE_CORRIDOR_M,
  OPPOSITE_COS,
  PARALLEL_ALIGNMENT_MIN_COS,
  SEGMENT_TIE_M,
  buildCorridorBandPlanar,
  classifyAgainstBandPlanar,
  corridorFrame,
  corridorFramePlanar,
  nearestRunIndexGeo,
  nearestRunIndexPlanar,
  projectToSegmentPlanar,
  sideAgainstRunGeo,
  sideAgainstRunPlanar,
  signedOffsetGeo,
  signedOffsetPlanar,
  streetOnBothSidesGeo,
  streetOnBothSidesPlanar,
  type AlongOrderEntry,
  type CorridorBand,
  type CorridorClassification,
  type CorridorFrame,
  type CorridorOptions,
  type PlanarCorridorFrame,
  type RunSideClassification,
  type SegmentProjection,
  type SideOptions,
} from "./side.js";

export {
  CORRIDOR_RIGHT_MAX_DEG,
  DEFAULT_BOUNDARY_TOLERANCE_DEG,
  RELATIVE_MIN_M,
  classifyEgocentric,
  classifyEgocentricPlanar,
  classifySector8,
  inDirection,
  inDirectionPlanar,
  type EgocentricClassification,
  type EgocentricMode,
  type EgocentricOptions,
  type PlanarEgocentricOptions,
} from "./egocentric.js";

export {
  CORNER_RADIUS_M,
  CORNER_ZONE_M,
  FRONTAGE_M,
  JUNCTION_MERGE_RADIUS_M,
  clusterCrossings,
  clusterCrossingsPlanar,
  facesStreetBbox,
  facesStreetBboxPlanar,
  hasJunctionArm,
  hasJunctionArmPlanar,
  intrinsicDoorSide,
  intrinsicDoorSidePlanar,
  isAtCorner,
  isAtCornerPlanar,
  type CornerOptions,
  type CrossingInput,
  type IntrinsicDoorOptions,
  type IntrinsicPerspective,
  type Junction,
  type PlanarCornerOptions,
  type PlanarCrossingInput,
  type PlanarJunction,
} from "./corner.js";

export {
  BARRIER_ENDPOINT_MARGIN_M,
  indexPlanarBarriers,
  segmentsIntersectPlanar,
  separatedByBarrier,
  separatedByBarrierPlanar,
  separatedByIndexedBarriers,
  type BarrierFeature,
  type BarrierKind,
  type BarrierOptions,
  type BarrierSeparationResult,
  type CrossedBarrier,
  type IndexedPlanarBarrier,
  type PlanarBarrierFeature,
} from "./barrier.js";

export {
  buildSceneGraph,
  createSceneGraph,
  distinguish,
  groundConstraints,
  type BuildSceneGraphInput,
  type BuildSceneGraphOptions,
  type DistinguishOptions,
  type DistinguishResult,
  type GroundOptions,
  type GroundedCandidate,
  type SceneConstraint,
  type SceneEdge,
  type SceneEdgeMeta,
  type SceneGraph,
  type SceneNode,
  type SceneNodeKind,
  type ScenePlaceInput,
  type SceneRelationType,
  type SceneStreetInput,
  type VisibilityInput,
  type VisibilityLabel,
} from "./scene.js";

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
