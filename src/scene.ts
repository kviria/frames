/**
 * Spatial Scene Graph, compositional multi-hop constraint grounding
 * (`groundConstraints`), and Dale-Reiter / Kelleher-Kruijff /
 * Krahmer-van Deemter minimal Graph-Based Referring Expression Generation
 * (`distinguish`).
 */

import {
  BARRIER_ENDPOINT_MARGIN_M,
  indexPlanarBarriers,
  separatedByIndexedBarriers,
  type BarrierFeature,
  type BarrierKind,
  type PlanarBarrierFeature,
} from "./barrier.js";
import {
  clusterCrossingsPlanar,
  CORNER_RADIUS_M,
  CORNER_ZONE_M,
  isAtCornerPlanar,
  JUNCTION_MERGE_RADIUS_M,
  type CrossingInput,
} from "./corner.js";
import {
  classifyEgocentricPlanar,
  inDirectionPlanar,
  type EgocentricMode,
  type PlanarEgocentricOptions,
} from "./egocentric.js";
import { groupRowPositions, locateOnRun, type PlanarCrossingRef } from "./linear.js";
import {
  createTangentPlane,
  distanceM,
  normalizeHeading,
  planarDistanceM,
  project,
  projectPolyline,
  unproject,
  type TangentPlane,
} from "./plane.js";
import {
  buildCorridorBandPlanar,
  classifyAgainstBandPlanar,
  corridorFramePlanar,
  DIVIDED_CARRIAGEWAY_MAX_SEP_M,
  MAX_CENTERLINE_OFFSET_M,
  type CorridorBand,
  type PlanarCorridorFrame,
} from "./side.js";
import type { CoarseSector, GeoPoint, GeoPolyline, PlanarPoint, PlanarPolyline, Sector8 } from "./types.js";

/** Entity kinds represented as nodes in a Spatial Scene Graph. */
export type SceneNodeKind = "observer" | "place" | "landmark" | "street" | "corner" | "barrier";

/** Typed node in a Spatial Scene Graph. */
export type SceneNode = {
  readonly id: string;
  readonly kind: SceneNodeKind;
  readonly location: GeoPoint;
  readonly name?: string;
  readonly tags?: readonly string[];
  readonly street?: string;
  /** Optional caller-supplied landmark prominence rank (lower = more salient). */
  readonly salienceRank?: number;
};

/** Qualitative spatial relation labels on scene graph edges. */
export type SceneRelationType =
  | "across"
  | "same_side"
  | "next_to"
  | "same_building"
  | "at_corner"
  | "on_street"
  | "in_sector"
  | "visible"
  | "separated_by_barrier";

/** Optional relational metadata carried on a `SceneEdge`. */
export type SceneEdgeMeta = {
  readonly street?: string;
  readonly sector?: Sector8;
  readonly coarse?: CoarseSector;
  readonly barrierKind?: BarrierKind;
  readonly barrierId?: string;
  readonly distanceM?: number;
  readonly visibility?: "directly_visible" | "visible_above_skyline";
  readonly crossedDividedBand?: boolean;
};

/** Directed qualitative relation edge in a Spatial Scene Graph. */
export type SceneEdge = {
  readonly from: string;
  readonly to: string;
  readonly rel: SceneRelationType;
  readonly meta?: SceneEdgeMeta;
};

/** Indexed Spatial Scene Graph. */
export type SceneGraph = {
  readonly nodes: ReadonlyMap<string, SceneNode>;
  readonly edges: readonly SceneEdge[];
  readonly outgoing: ReadonlyMap<string, readonly SceneEdge[]>;
  readonly incoming: ReadonlyMap<string, readonly SceneEdge[]>;
  readonly byTag: ReadonlyMap<string, readonly string[]>;
  readonly observerId?: string;
};

/** Visibility status string compatible with external 2D/2.5D visibility engines. */
export type VisibilityLabel = "directly_visible" | "visible_above_skyline" | "occluded";

/** Dependency-free visibility input: either a set of visible IDs or a lookup callback. */
export type VisibilityInput =
  | ReadonlySet<string>
  | ((id: string) => VisibilityLabel | null | undefined);

/** Street polyline input for `buildSceneGraph`. */
export type SceneStreetInput = {
  readonly id?: string;
  readonly name: string;
  readonly runs: readonly GeoPolyline[];
};

/** Place or landmark input for `buildSceneGraph`. */
export type ScenePlaceInput = {
  readonly id: string;
  readonly kind?: "place" | "landmark";
  readonly location: GeoPoint;
  readonly door?: GeoPoint;
  readonly name?: string;
  readonly tags?: readonly string[];
  readonly street?: string;
  readonly buildingId?: string;
  readonly salienceRank?: number;
};

/** Options for automatic `buildSceneGraph` construction. */
export type BuildSceneGraphOptions = {
  readonly maxCenterlineOffsetM?: number;
  readonly dividedMaxSepM?: number;
  readonly cornerRadiusM?: number;
  readonly cornerZoneM?: number;
  readonly junctionMergeRadiusM?: number;
  readonly barrierEndpointMarginM?: number;
  readonly maxAcrossPairDistM?: number;
  readonly maxAcrossAlongM?: number;
};

/** Input bundle for building an indexed `SceneGraph` from raw urban geometry. */
export type BuildSceneGraphInput = {
  readonly observer?: {
    readonly id?: string;
    readonly location: GeoPoint;
    readonly heading?: number;
    readonly mode?: EgocentricMode;
    readonly egocentricOptions?: Omit<PlanarEgocentricOptions, "corridorFrame" | "mode">;
  };
  readonly places: readonly ScenePlaceInput[];
  readonly streets?: readonly SceneStreetInput[];
  readonly crossings?: readonly CrossingInput[];
  readonly barriers?: readonly BarrierFeature[];
  readonly visibility?: VisibilityInput;
  readonly options?: BuildSceneGraphOptions;
};

/** Compositional constraint clause for `groundConstraints`. */
export type SceneConstraint =
  | { readonly type: "tag"; readonly tag: string }
  | { readonly type: "visible"; readonly fromNodeId?: string }
  | { readonly type: "sector"; readonly sector: CoarseSector | Sector8; readonly fromNodeId?: string }
  | {
      readonly type: "rel";
      readonly rel: SceneRelationType;
      readonly targetId?: string;
      readonly targetTag?: string;
      readonly street?: string;
      readonly barrierKind?: BarrierKind;
    }
  | { readonly type: "not"; readonly constraint: SceneConstraint };

/** Grounded candidate node returned by `groundConstraints`. */
export type GroundedCandidate = {
  readonly nodeId: string;
  readonly matchedEdges: readonly SceneEdge[];
  readonly distanceM?: number;
};

/** Options for `groundConstraints`. */
export type GroundOptions = {
  readonly limit?: number;
  readonly originId?: string;
};

/** Options for Graph-REG `distinguish`. */
export type DistinguishOptions = {
  readonly maxFacts?: number;
  readonly observerId?: string;
};

/** Minimal distinguishing relational fact set returned by `distinguish`. */
export type DistinguishResult = {
  readonly facts: readonly SceneEdge[];
  readonly unique: boolean;
};

const SYMMETRIC_RELS: ReadonlySet<SceneRelationType> = new Set([
  "across",
  "same_side",
  "next_to",
  "same_building",
  "separated_by_barrier",
]);

/** Fixed Graph-REG cost lattice (lower cost is preferred first). */
const FACT_COST: Readonly<Record<SceneRelationType, number>> = {
  at_corner: 1,
  across: 2,
  same_building: 3,
  next_to: 3,
  on_street: 4,
  same_side: 4,
  in_sector: 5,
  visible: 6,
  separated_by_barrier: 6,
};

function normStreetKey(name: string): string {
  return name.trim().toLowerCase().replace(/\s+/g, " ");
}

/** Resolve a visibility status from either a `ReadonlySet<string>` or a callback. */
export function resolveVisibility(
  visibility: VisibilityInput,
  id: string,
): VisibilityLabel {
  if (typeof visibility === "function") {
    return visibility(id) ?? "occluded";
  }
  return visibility.has(id) ? "directly_visible" : "occluded";
}

/** Construct an indexed `SceneGraph` from prebuilt nodes and edges. */
export function createSceneGraph(
  nodesList: readonly SceneNode[],
  edgesList: readonly SceneEdge[],
): SceneGraph {
  const nodes = new Map<string, SceneNode>();
  const outgoing = new Map<string, SceneEdge[]>();
  const incoming = new Map<string, SceneEdge[]>();
  const byTag = new Map<string, string[]>();
  let observerId: string | undefined;

  for (let i = 0; i < nodesList.length; i += 1) {
    const node = nodesList[i]!;
    nodes.set(node.id, node);
    if (node.kind === "observer" && observerId === undefined) {
      observerId = node.id;
    }
    if (node.tags) {
      for (let j = 0; j < node.tags.length; j += 1) {
        const tag = node.tags[j]!;
        let bucket = byTag.get(tag);
        if (!bucket) {
          bucket = [];
          byTag.set(tag, bucket);
        }
        bucket.push(node.id);
      }
    }
  }

  for (let i = 0; i < edgesList.length; i += 1) {
    const edge = edgesList[i]!;
    let out = outgoing.get(edge.from);
    if (!out) {
      out = [];
      outgoing.set(edge.from, out);
    }
    out.push(edge);

    let inc = incoming.get(edge.to);
    if (!inc) {
      inc = [];
      incoming.set(edge.to, inc);
    }
    inc.push(edge);
  }

  return {
    nodes,
    edges: edgesList,
    outgoing,
    incoming,
    byTag,
    ...(observerId !== undefined ? { observerId } : {}),
  };
}

type ProjectedStreet = {
  readonly id: string;
  readonly key: string;
  readonly name: string;
  readonly runs: readonly PlanarPolyline[];
  readonly minX: number;
  readonly maxX: number;
  readonly minY: number;
  readonly maxY: number;
  readonly center: PlanarPoint;
};

function projectStreets(
  streets: readonly SceneStreetInput[],
  plane: TangentPlane,
): ProjectedStreet[] {
  // Merge multiple inputs sharing the same canonical street name so divided carriageways unify cleanly.
  const byKey = new Map<string, { id: string; name: string; runs: PlanarPolyline[] }>();
  for (let i = 0; i < streets.length; i += 1) {
    const st = streets[i]!;
    const key = normStreetKey(st.name);
    if (!key) continue;
    let entry = byKey.get(key);
    if (!entry) {
      entry = { id: st.id ?? `street:${key}`, name: st.name, runs: [] };
      byKey.set(key, entry);
    }
    for (let r = 0; r < st.runs.length; r += 1) {
      const run = st.runs[r]!;
      if (run.length >= 2) {
        entry.runs.push(projectPolyline(plane, run));
      }
    }
  }

  const out: ProjectedStreet[] = [];
  for (const [key, entry] of byKey) {
    if (entry.runs.length === 0) continue;
    let minX = Infinity;
    let maxX = -Infinity;
    let minY = Infinity;
    let maxY = -Infinity;
    for (let r = 0; r < entry.runs.length; r += 1) {
      const run = entry.runs[r]!;
      for (let v = 0; v < run.length; v += 1) {
        const pt = run[v]!;
        if (pt.x < minX) minX = pt.x;
        if (pt.x > maxX) maxX = pt.x;
        if (pt.y < minY) minY = pt.y;
        if (pt.y > maxY) maxY = pt.y;
      }
    }
    out.push({
      id: entry.id,
      key,
      name: entry.name,
      runs: entry.runs,
      minX,
      maxX,
      minY,
      maxY,
      center: { x: (minX + maxX) * 0.5, y: (minY + maxY) * 0.5 },
    });
  }
  return out;
}

function pointToAabbDistSq(p: PlanarPoint, minX: number, maxX: number, minY: number, maxY: number): number {
  const dx = p.x < minX ? minX - p.x : p.x > maxX ? p.x - maxX : 0;
  const dy = p.y < minY ? minY - p.y : p.y > maxY ? p.y - maxY : 0;
  return dx * dx + dy * dy;
}

function nearestStreetForPoint(
  point: PlanarPoint,
  streets: readonly ProjectedStreet[],
  maxOffsetM: number,
): ProjectedStreet | null {
  const maxSq = maxOffsetM * maxOffsetM;
  let bestStreet: ProjectedStreet | null = null;
  let bestDist = maxOffsetM;

  for (let i = 0; i < streets.length; i += 1) {
    const st = streets[i]!;
    if (pointToAabbDistSq(point, st.minX, st.maxX, st.minY, st.maxY) > maxSq) continue;
    for (let r = 0; r < st.runs.length; r += 1) {
      const loc = locateOnRun(st.runs[r]!, point);
      if (loc && loc.perpendicularDistM < bestDist) {
        bestDist = loc.perpendicularDistM;
        bestStreet = st;
      }
    }
  }
  return bestStreet;
}

/**
 * Build a complete Spatial Scene Graph from local urban geometry (observer,
 * places/landmarks, streets, crossings, barriers, and optional visibility).
 */
export function buildSceneGraph(input: BuildSceneGraphInput): SceneGraph {
  const maxOffsetM = input.options?.maxCenterlineOffsetM ?? MAX_CENTERLINE_OFFSET_M;
  const dividedMaxSepM = input.options?.dividedMaxSepM ?? DIVIDED_CARRIAGEWAY_MAX_SEP_M;
  const cornerRadiusM = input.options?.cornerRadiusM ?? CORNER_RADIUS_M;
  const cornerZoneM = input.options?.cornerZoneM ?? CORNER_ZONE_M;
  const junctionMergeRadiusM = input.options?.junctionMergeRadiusM ?? JUNCTION_MERGE_RADIUS_M;
  const barrierMarginM = input.options?.barrierEndpointMarginM ?? BARRIER_ENDPOINT_MARGIN_M;
  const maxAcrossPairDistM = input.options?.maxAcrossPairDistM ?? 150;
  const maxAcrossAlongM = input.options?.maxAcrossAlongM ?? 80;

  const anchorGeo: GeoPoint =
    input.observer?.location ??
    input.places[0]?.location ??
    input.streets?.[0]?.runs[0]?.[0] ?? { lat: 0, lng: 0 };
  const plane = createTangentPlane(anchorGeo);

  const nodes: SceneNode[] = [];
  const edges: SceneEdge[] = [];

  const observerId = input.observer ? (input.observer.id ?? "observer") : undefined;
  const observerPlanar = input.observer ? project(plane, input.observer.location) : undefined;
  if (input.observer && observerId) {
    nodes.push({
      id: observerId,
      kind: "observer",
      location: input.observer.location,
      name: "Observer",
    });
  }

  // Project places once.
  type ProjectedPlace = {
    readonly input: ScenePlaceInput;
    readonly point: PlanarPoint;
    readonly doorPoint: PlanarPoint | null;
    readonly measurePoint: PlanarPoint;
  };
  const projPlaces: ProjectedPlace[] = new Array(input.places.length);
  const byBuilding = new Map<string, string[]>();

  for (let i = 0; i < input.places.length; i += 1) {
    const p = input.places[i]!;
    const point = project(plane, p.location);
    const doorPoint = p.door ? project(plane, p.door) : null;
    projPlaces[i] = { input: p, point, doorPoint, measurePoint: doorPoint ?? point };

    nodes.push({
      id: p.id,
      kind: p.kind ?? "place",
      location: p.location,
      ...(p.name !== undefined ? { name: p.name } : {}),
      ...(p.tags !== undefined ? { tags: p.tags } : {}),
      ...(p.street !== undefined ? { street: p.street } : {}),
      ...(p.salienceRank !== undefined ? { salienceRank: p.salienceRank } : {}),
    });

    if (p.buildingId) {
      let group = byBuilding.get(p.buildingId);
      if (!group) {
        group = [];
        byBuilding.set(p.buildingId, group);
      }
      group.push(p.id);
    }
  }

  // Same-building edges.
  for (const members of byBuilding.values()) {
    if (members.length < 2) continue;
    for (let i = 0; i < members.length; i += 1) {
      for (let j = i + 1; j < members.length; j += 1) {
        const a = members[i]!;
        const b = members[j]!;
        edges.push({ from: a, to: b, rel: "same_building" });
        edges.push({ from: b, to: a, rel: "same_building" });
      }
    }
  }

  // Project streets once.
  const projStreets = projectStreets(input.streets ?? [], plane);
  const streetByKey = new Map<string, ProjectedStreet>();
  for (let i = 0; i < projStreets.length; i += 1) {
    const st = projStreets[i]!;
    streetByKey.set(st.key, st);
    nodes.push({
      id: st.id,
      kind: "street",
      location: unproject(plane, st.center),
      name: st.name,
    });
  }

  // Project & cluster crossings once.
  const rawPlanarCrossings = (input.crossings ?? []).map((c) => ({
    id: c.id,
    point: project(plane, c.location),
    streets: c.streets,
  }));
  const junctions = clusterCrossingsPlanar(rawPlanarCrossings, junctionMergeRadiusM);
  const crossingsByStreetKey = new Map<string, PlanarCrossingRef[]>();

  for (let i = 0; i < junctions.length; i += 1) {
    const j = junctions[i]!;
    const cornerId = `corner:${j.id}`;
    nodes.push({
      id: cornerId,
      kind: "corner",
      location: unproject(plane, j.point),
      name: j.streets.join(" & "),
    });
    const ref: PlanarCrossingRef = { id: cornerId, point: j.point, streets: j.streets };
    for (let s = 0; s < j.streets.length; s += 1) {
      const sk = normStreetKey(j.streets[s]!);
      if (!sk) continue;
      let list = crossingsByStreetKey.get(sk);
      if (!list) {
        list = [];
        crossingsByStreetKey.set(sk, list);
      }
      list.push(ref);
    }
  }

  // Project & index barriers once.
  const planarBarriers: PlanarBarrierFeature[] = [];
  for (let i = 0; i < (input.barriers ?? []).length; i += 1) {
    const b = input.barriers![i]!;
    if (b.geometry.length < 2) continue;
    const geom = projectPolyline(plane, b.geometry);
    planarBarriers.push({
      id: b.id,
      kind: b.kind,
      ...(b.name !== undefined ? { name: b.name } : {}),
      geometry: geom,
      ...(b.isPolygon !== undefined ? { isPolygon: b.isPolygon } : {}),
    });
    const mid = geom[Math.floor(geom.length / 2)]!;
    nodes.push({
      id: `barrier:${b.id}`,
      kind: "barrier",
      location: unproject(plane, mid),
      ...(b.name !== undefined ? { name: b.name } : {}),
      tags: [b.kind],
    });
  }
  const indexedBarriers = indexPlanarBarriers(planarBarriers);

  // Assign each place to its street (explicit or nearest within maxOffsetM).
  const placesByStreetKey = new Map<string, ProjectedPlace[]>();
  const unassignedPlaces: ProjectedPlace[] = [];
  for (let i = 0; i < projPlaces.length; i += 1) {
    const pp = projPlaces[i]!;
    let st: ProjectedStreet | null = null;
    if (pp.input.street) {
      st = streetByKey.get(normStreetKey(pp.input.street)) ?? null;
    }
    if (!st && projStreets.length > 0) {
      st = nearestStreetForPoint(pp.measurePoint, projStreets, maxOffsetM);
    }
    if (st) {
      let list = placesByStreetKey.get(st.key);
      if (!list) {
        list = [];
        placesByStreetKey.set(st.key, list);
      }
      list.push(pp);
      edges.push({
        from: pp.input.id,
        to: st.id,
        rel: "on_street",
        meta: { street: st.name },
      });
    } else {
      unassignedPlaces.push(pp);
    }
  }

  // Build observer corridor frame (if observer is near a street).
  let observerStreet: ProjectedStreet | null = null;
  let observerCorridorFrame: PlanarCorridorFrame | undefined;
  if (observerPlanar && projStreets.length > 0) {
    observerStreet = nearestStreetForPoint(observerPlanar, projStreets, maxOffsetM);
    if (observerStreet) {
      const crossingsOnObsStreet = crossingsByStreetKey.get(observerStreet.key) ?? [];
      const frameRes = corridorFramePlanar(observerPlanar, observerStreet.runs, crossingsOnObsStreet, {
        maxOffsetM,
        dividedMaxSepM,
      });
      if (frameRes.kind === "ok") {
        observerCorridorFrame = frameRes.value;
      }
    }
  }

  // Street-level corridor bands: across, same_side, next_to, and corner edges.
  const streetBandCache = new Map<string, CorridorBand>();
  for (const [stKey, streetPlaces] of placesByStreetKey) {
    const st = streetByKey.get(stKey)!;
    const anchorPoint =
      observerStreet?.key === stKey && observerPlanar
        ? observerPlanar
        : streetPlaces[0]!.measurePoint;

    const bandRes = buildCorridorBandPlanar(anchorPoint, st.runs, {
      maxOffsetM,
      dividedMaxSepM,
    });
    if (bandRes.kind !== "ok") continue;
    const band = bandRes.value;
    streetBandCache.set(stKey, band);

    const crossingsOnStreet = crossingsByStreetKey.get(stKey) ?? [];
    type SidedPlace = {
      readonly pp: ProjectedPlace;
      readonly sign: -1 | 1;
      readonly s: number;
      readonly offsetM: number;
    };

    const posSide: SidedPlace[] = [];
    const negSide: SidedPlace[] = [];

    for (let i = 0; i < streetPlaces.length; i += 1) {
      const pp = streetPlaces[i]!;
      const cls = classifyAgainstBandPlanar(pp.measurePoint, band, { maxOffsetM });
      if (cls.kind !== "ok") continue;
      const loc = locateOnRun(band.primaryRun, pp.measurePoint);
      if (!loc) continue;
      const entry: SidedPlace = { pp, sign: cls.value.sign, s: loc.s, offsetM: cls.value.offsetM };
      if (cls.value.sign === 1) posSide.push(entry);
      else negSide.push(entry);
    }

    // Precompute crossing s positions on primaryRun once for block-boundary checks.
    const cutS: number[] = [];
    for (let c = 0; c < crossingsOnStreet.length; c += 1) {
      const cLoc = locateOnRun(band.primaryRun, crossingsOnStreet[c]!.point);
      if (cLoc && cLoc.perpendicularDistM <= maxOffsetM + band.bandWidthM) {
        cutS.push(cLoc.s);
      }
    }
    const crossesBlockBoundary = (s1: number, s2: number): boolean => {
      if (cutS.length === 0) return false;
      const lo = s1 < s2 ? s1 : s2;
      const hi = s1 < s2 ? s2 : s1;
      for (let c = 0; c < cutS.length; c += 1) {
        const cs = cutS[c]!;
        if (cs > lo + 0.5 && cs < hi - 0.5) return true;
      }
      return false;
    };

    // Emit next_to edges along each side within block bounds.
    const emitRowNextTo = (sideList: SidedPlace[]) => {
      if (sideList.length < 2) return;
      sideList.sort((a, b) => a.s - b.s || (a.pp.input.id < b.pp.input.id ? -1 : 1));
      const groups = groupRowPositions(sideList.map((entry) => ({ item: entry, s: entry.s })));

      for (let g = 0; g + 1 < groups.length; g += 1) {
        const leftG = groups[g]!;
        const rightG = groups[g + 1]!;
        if (crossesBlockBoundary(leftG.s, rightG.s)) continue;
        for (let aIdx = 0; aIdx < leftG.items.length; aIdx += 1) {
          const a = leftG.items[aIdx]!;
          for (let bIdx = 0; bIdx < rightG.items.length; bIdx += 1) {
            const b = rightG.items[bIdx]!;
            const dist = planarDistanceM(a.pp.measurePoint, b.pp.measurePoint);
            edges.push({
              from: a.pp.input.id,
              to: b.pp.input.id,
              rel: "next_to",
              meta: { street: st.name, distanceM: dist },
            });
            edges.push({
              from: b.pp.input.id,
              to: a.pp.input.id,
              rel: "next_to",
              meta: { street: st.name, distanceM: dist },
            });
          }
        }
      }
    };
    emitRowNextTo(posSide);
    emitRowNextTo(negSide);

    // Emit across edges between facing opposite-side places in the same block.
    if (posSide.length > 0 && negSide.length > 0) {
      const maxAcrossSq = maxAcrossPairDistM * maxAcrossPairDistM;
      for (let i = 0; i < posSide.length; i += 1) {
        const a = posSide[i]!;
        for (let j = 0; j < negSide.length; j += 1) {
          const b = negSide[j]!;
          if (Math.abs(a.s - b.s) > maxAcrossAlongM) continue;
          const dx = a.pp.measurePoint.x - b.pp.measurePoint.x;
          const dy = a.pp.measurePoint.y - b.pp.measurePoint.y;
          const distSq = dx * dx + dy * dy;
          if (distSq > maxAcrossSq) continue;
          if (crossesBlockBoundary(a.s, b.s)) continue;
          const dist = Math.sqrt(distSq);
          const meta: SceneEdgeMeta = {
            street: st.name,
            distanceM: dist,
            ...(band.isDivided ? { crossedDividedBand: true } : {}),
          };
          edges.push({ from: a.pp.input.id, to: b.pp.input.id, rel: "across", meta });
          edges.push({ from: b.pp.input.id, to: a.pp.input.id, rel: "across", meta });
          if (indexedBarriers.length > 0) {
            const pairBar = separatedByIndexedBarriers(
              a.pp.measurePoint,
              b.pp.measurePoint,
              indexedBarriers,
              { endpointMarginM: barrierMarginM },
            );
            if (pairBar.separated) {
              for (let bk = 0; bk < pairBar.crossed.length; bk += 1) {
                const crossed = pairBar.crossed[bk]!;
                const bMeta: SceneEdgeMeta = {
                  barrierKind: crossed.kind,
                  barrierId: crossed.id,
                  distanceM: dist,
                };
                edges.push({ from: a.pp.input.id, to: b.pp.input.id, rel: "separated_by_barrier", meta: bMeta });
                edges.push({ from: b.pp.input.id, to: a.pp.input.id, rel: "separated_by_barrier", meta: bMeta });
              }
            }
          }
        }
      }
    }

    // Emit observer-relative across / same_side edges when observer is on this street.
    if (observerId && observerStreet?.key === stKey && observerCorridorFrame) {
      for (let i = 0; i < streetPlaces.length; i += 1) {
        const pp = streetPlaces[i]!;
        const obsCls = observerCorridorFrame.classifyPlanar(pp.measurePoint);
        if (obsCls.kind !== "ok") continue;
        const dist = planarDistanceM(observerPlanar!, pp.measurePoint);
        const rel: SceneRelationType = obsCls.value.side === "across" ? "across" : "same_side";
        const meta: SceneEdgeMeta = {
          street: st.name,
          distanceM: dist,
          ...(obsCls.value.crossedDividedBand ? { crossedDividedBand: true } : {}),
        };
        edges.push({ from: pp.input.id, to: observerId, rel, meta });
        edges.push({ from: observerId, to: pp.input.id, rel, meta });
      }
    }
  }

  // Corner edges (`at_corner`): visit only places on each junction's touching streets (+ unassigned places).
  if (junctions.length > 0) {
    const prefilterRadius = cornerRadiusM + cornerZoneM + maxOffsetM;
    const prefilterSq = prefilterRadius * prefilterRadius;

    for (let jIdx = 0; jIdx < junctions.length; jIdx += 1) {
      const j = junctions[jIdx]!;
      const cornerId = `corner:${j.id}`;
      const jStreetKeys: string[] = [];
      for (let s = 0; s < j.streets.length; s += 1) {
        const sk = normStreetKey(j.streets[s]!);
        if (sk && !jStreetKeys.includes(sk)) jStreetKeys.push(sk);
      }

      const checkCandidates = (list: readonly ProjectedPlace[], ownStreetKey: string | undefined) => {
        const ownStreet = ownStreetKey ? streetByKey.get(ownStreetKey) : undefined;
        const primaryRun = ownStreetKey
          ? (streetBandCache.get(ownStreetKey)?.primaryRun ?? ownStreet?.runs[0] ?? [])
          : [];

        let crossRuns: PlanarPolyline[] | undefined;

        for (let pIdx = 0; pIdx < list.length; pIdx += 1) {
          const pp = list[pIdx]!;
          const dx = pp.measurePoint.x - j.point.x;
          const dy = pp.measurePoint.y - j.point.y;
          if (dx * dx + dy * dy > prefilterSq) continue;

          if (crossRuns === undefined && ownStreetKey) {
            crossRuns = [];
            for (let s = 0; s < jStreetKeys.length; s += 1) {
              const sk = jStreetKeys[s]!;
              if (sk === ownStreetKey) continue;
              const cs = streetByKey.get(sk);
              if (cs) {
                for (let r = 0; r < cs.runs.length; r += 1) crossRuns.push(cs.runs[r]!);
              }
            }
          }

          const atCorner = isAtCornerPlanar(pp.point, pp.doorPoint, j.point, primaryRun, {
            cornerRadiusM,
            cornerZoneM,
            maxCenterlineOffsetM: maxOffsetM,
            ...(crossRuns && crossRuns.length > 0 ? { crossStreetRuns: crossRuns } : {}),
          });

          if (atCorner) {
            edges.push({
              from: pp.input.id,
              to: cornerId,
              rel: "at_corner",
              meta: {
                distanceM: Math.sqrt(dx * dx + dy * dy),
                ...(ownStreet ? { street: ownStreet.name } : {}),
              },
            });
          }
        }
      };

      if (jStreetKeys.length > 0) {
        for (let s = 0; s < jStreetKeys.length; s += 1) {
          const sk = jStreetKeys[s]!;
          const list = placesByStreetKey.get(sk);
          if (list) checkCandidates(list, sk);
        }
        if (unassignedPlaces.length > 0) checkCandidates(unassignedPlaces, undefined);
      } else {
        checkCandidates(projPlaces, undefined);
      }
    }
  }

  // Observer-to-place edges: visibility, egocentric sector, and barrier separation.
  if (input.observer && observerId && observerPlanar) {
    const validHeading =
      input.observer.heading !== undefined ? normalizeHeading(input.observer.heading) : null;
    const mode: EgocentricMode =
      input.observer.mode ?? (observerCorridorFrame ? "corridor" : "stationary");
    const egoOpts: PlanarEgocentricOptions = {
      ...(input.observer.egocentricOptions ?? {}),
      mode,
      ...(observerCorridorFrame ? { corridorFrame: observerCorridorFrame } : {}),
    };

    for (let i = 0; i < projPlaces.length; i += 1) {
      const pp = projPlaces[i]!;
      const dist = planarDistanceM(observerPlanar, pp.point);

      if (input.visibility) {
        const vis = resolveVisibility(input.visibility, pp.input.id);
        if (vis !== "occluded") {
          edges.push({
            from: observerId,
            to: pp.input.id,
            rel: "visible",
            meta: { visibility: vis, distanceM: dist },
          });
        }
      }

      if (validHeading !== null) {
        const ego = classifyEgocentricPlanar(observerPlanar, validHeading, pp.point, egoOpts);
        if (ego.kind === "ok") {
          let allowPrimary = true;
          if (
            mode === "corridor" &&
            observerCorridorFrame &&
            (ego.value.coarse === "right" || ego.value.coarse === "left")
          ) {
            const sideCheck = inDirectionPlanar(
              observerPlanar,
              validHeading,
              pp.point,
              ego.value.coarse,
              egoOpts,
            );
            if (sideCheck.kind !== "ok" || !sideCheck.value) {
              allowPrimary = false;
            }
          }
          if (allowPrimary) {
            edges.push({
              from: observerId,
              to: pp.input.id,
              rel: "in_sector",
              meta: {
                sector: ego.value.sector8,
                coarse: ego.value.coarse,
                distanceM: ego.value.distanceM,
              },
            });
          }
          // In corridor mode, a target ahead-right / ahead-left in (0°, +45°) also satisfies corridor "right" / "left".
          if (mode === "corridor" && ego.value.coarse === "ahead") {
            const sideDir: CoarseSector | null =
              ego.value.relativeAngleDeg > 0
                ? "right"
                : ego.value.relativeAngleDeg < 0
                  ? "left"
                  : null;
            if (sideDir !== null) {
              const sideCheck = inDirectionPlanar(
                observerPlanar,
                validHeading,
                pp.point,
                sideDir,
                egoOpts,
              );
              if (sideCheck.kind === "ok" && sideCheck.value) {
                edges.push({
                  from: observerId,
                  to: pp.input.id,
                  rel: "in_sector",
                  meta: {
                    sector: ego.value.sector8,
                    coarse: sideDir,
                    distanceM: ego.value.distanceM,
                  },
                });
              }
            }
          }
        }
      }

      if (indexedBarriers.length > 0) {
        const barRes = separatedByIndexedBarriers(observerPlanar, pp.point, indexedBarriers, {
          endpointMarginM: barrierMarginM,
        });
        if (barRes.separated) {
          for (let b = 0; b < barRes.crossed.length; b += 1) {
            const crossed = barRes.crossed[b]!;
            edges.push({
              from: observerId,
              to: pp.input.id,
              rel: "separated_by_barrier",
              meta: {
                barrierKind: crossed.kind,
                barrierId: crossed.id,
                distanceM: dist,
              },
            });
          }
        }
      }
    }
  }

  return createSceneGraph(nodes, edges);
}

function evaluateConstraint(
  graph: SceneGraph,
  nodeId: string,
  constraint: SceneConstraint,
  originId: string | undefined,
): { readonly ok: boolean; readonly edges: SceneEdge[] } {
  const node = graph.nodes.get(nodeId);
  if (!node) return { ok: false, edges: [] };

  switch (constraint.type) {
    case "tag": {
      return {
        ok: node.tags !== undefined && node.tags.includes(constraint.tag),
        edges: [],
      };
    }
    case "visible": {
      const from = constraint.fromNodeId ?? originId ?? graph.observerId;
      const inc = graph.incoming.get(nodeId) ?? [];
      const matched: SceneEdge[] = [];
      for (let i = 0; i < inc.length; i += 1) {
        const e = inc[i]!;
        if (e.rel === "visible" && (from === undefined || e.from === from)) {
          matched.push(e);
        }
      }
      return { ok: matched.length > 0, edges: matched };
    }
    case "sector": {
      const from = constraint.fromNodeId ?? originId ?? graph.observerId;
      const inc = graph.incoming.get(nodeId) ?? [];
      const matched: SceneEdge[] = [];
      for (let i = 0; i < inc.length; i += 1) {
        const e = inc[i]!;
        if (
          e.rel === "in_sector" &&
          (from === undefined || e.from === from) &&
          (e.meta?.sector === constraint.sector || e.meta?.coarse === constraint.sector)
        ) {
          matched.push(e);
        }
      }
      return { ok: matched.length > 0, edges: matched };
    }
    case "rel": {
      const matched: SceneEdge[] = [];
      const streetKey = constraint.street ? normStreetKey(constraint.street) : undefined;
      // When querying barrier separation without an explicit target, evaluate relative to originId.
      const effectiveTargetId =
        constraint.targetId ??
        (constraint.rel === "separated_by_barrier" && constraint.targetTag === undefined
          ? originId
          : undefined);
      const matchesEdge = (e: SceneEdge, otherId: string): boolean => {
        if (e.rel !== constraint.rel) return false;
        if (effectiveTargetId !== undefined && otherId !== effectiveTargetId) return false;
        if (constraint.targetTag !== undefined) {
          const otherNode = graph.nodes.get(otherId);
          if (!otherNode?.tags || !otherNode.tags.includes(constraint.targetTag)) return false;
        }
        if (streetKey !== undefined) {
          const edgeStreet = e.meta?.street ? normStreetKey(e.meta.street) : undefined;
          const otherName = graph.nodes.get(otherId)?.name;
          const otherStreet = otherName ? normStreetKey(otherName) : undefined;
          if (edgeStreet !== streetKey && otherStreet !== streetKey) return false;
        }
        if (constraint.barrierKind !== undefined) {
          if (e.meta?.barrierKind !== constraint.barrierKind) return false;
        }
        return true;
      };

      const out = graph.outgoing.get(nodeId) ?? [];
      for (let i = 0; i < out.length; i += 1) {
        const e = out[i]!;
        if (matchesEdge(e, e.to)) matched.push(e);
      }

      if (SYMMETRIC_RELS.has(constraint.rel)) {
        const inc = graph.incoming.get(nodeId) ?? [];
        for (let i = 0; i < inc.length; i += 1) {
          const e = inc[i]!;
          if (matchesEdge(e, e.from) && !matched.includes(e)) {
            matched.push(e);
          }
        }
      }

      return { ok: matched.length > 0, edges: matched };
    }
    case "not": {
      const inner = evaluateConstraint(graph, nodeId, constraint.constraint, originId);
      return { ok: !inner.ok, edges: [] };
    }
  }
}

/**
 * Compositional multi-hop constraint grounding over a `SceneGraph`.
 *
 * Filters candidate `place`/`landmark` nodes sequentially across all positive
 * and negated constraints and ranks survivors deterministically by:
 * 1. Direct visibility (`directly_visible` > `visible_above_skyline` > non-visible)
 * 2. Not separated by a barrier from `originId` before barrier-separated
 * 3. Distance from `originId` ascending
 * 4. Lexical `nodeId` tie-break
 */
export function groundConstraints(
  graph: SceneGraph,
  constraints: readonly SceneConstraint[],
  opts?: GroundOptions,
): GroundedCandidate[] {
  const originId = opts?.originId ?? graph.observerId;
  const originNode = originId ? graph.nodes.get(originId) : undefined;

  // Candidate seed: intersect top-level positive tag constraints if present.
  let candidateIds: string[];
  const positiveTags: string[] = [];
  for (let i = 0; i < constraints.length; i += 1) {
    const c = constraints[i]!;
    if (c.type === "tag") positiveTags.push(c.tag);
  }

  if (positiveTags.length > 0) {
    const seedList = graph.byTag.get(positiveTags[0]!) ?? [];
    candidateIds = [];
    for (let i = 0; i < seedList.length; i += 1) {
      const id = seedList[i]!;
      const node = graph.nodes.get(id);
      if (node && (node.kind === "place" || node.kind === "landmark")) {
        candidateIds.push(id);
      }
    }
  } else {
    candidateIds = [];
    for (const node of graph.nodes.values()) {
      if (node.kind === "place" || node.kind === "landmark") {
        candidateIds.push(node.id);
      }
    }
  }

  type Scored = {
    readonly nodeId: string;
    readonly matchedEdges: SceneEdge[];
    readonly visRank: number;
    readonly barrierRank: number;
    readonly dist: number | undefined;
  };

  const survivors: Scored[] = [];
  for (let i = 0; i < candidateIds.length; i += 1) {
    const nodeId = candidateIds[i]!;
    const matchedEdges: SceneEdge[] = [];
    let passed = true;

    for (let c = 0; c < constraints.length; c += 1) {
      const res = evaluateConstraint(graph, nodeId, constraints[c]!, originId);
      if (!res.ok) {
        passed = false;
        break;
      }
      for (let e = 0; e < res.edges.length; e += 1) {
        matchedEdges.push(res.edges[e]!);
      }
    }
    if (!passed) continue;

    // Ranking keys from originId.
    let visRank = 2; // 0 = directly_visible, 1 = visible_above_skyline, 2 = not visible
    let barrierRank = 0; // 0 = no barrier, 1 = separated_by_barrier
    const inc = graph.incoming.get(nodeId) ?? [];
    for (let e = 0; e < inc.length; e += 1) {
      const edge = inc[e]!;
      if (originId !== undefined && edge.from !== originId) continue;
      if (edge.rel === "visible") {
        const rank = edge.meta?.visibility === "visible_above_skyline" ? 1 : 0;
        if (rank < visRank) visRank = rank;
      } else if (edge.rel === "separated_by_barrier") {
        barrierRank = 1;
      }
    }

    const node = graph.nodes.get(nodeId)!;
    const dist = originNode ? distanceM(originNode.location, node.location) : undefined;
    survivors.push({ nodeId, matchedEdges, visRank, barrierRank, dist });
  }

  survivors.sort((a, b) => {
    if (a.visRank !== b.visRank) return a.visRank - b.visRank;
    if (a.barrierRank !== b.barrierRank) return a.barrierRank - b.barrierRank;
    const da = a.dist ?? Infinity;
    const db = b.dist ?? Infinity;
    if (da !== db) return da - db;
    return a.nodeId < b.nodeId ? -1 : a.nodeId > b.nodeId ? 1 : 0;
  });

  const limited = opts?.limit !== undefined ? survivors.slice(0, Math.max(0, opts.limit)) : survivors;
  return limited.map((s) => ({
    nodeId: s.nodeId,
    matchedEdges: s.matchedEdges,
    ...(s.dist !== undefined ? { distanceM: s.dist } : {}),
  }));
}

type DistinguishingFact = {
  readonly sig: string;
  readonly edge: SceneEdge;
  readonly cost: number;
  readonly hasNamedRelatum: boolean;
  readonly relatumSalience: number;
};

function collectNodeFacts(
  graph: SceneGraph,
  nodeId: string,
  observerId: string | undefined,
): Map<string, DistinguishingFact> {
  const facts = new Map<string, DistinguishingFact>();

  const register = (sig: string, edge: SceneEdge, relatumId: string) => {
    if (facts.has(sig)) return;
    const relNode = graph.nodes.get(relatumId);
    facts.set(sig, {
      sig,
      edge,
      cost: FACT_COST[edge.rel],
      hasNamedRelatum: Boolean(relNode?.name && relNode.name.trim().length > 0),
      relatumSalience: relNode?.salienceRank ?? Infinity,
    });
  };

  const out = graph.outgoing.get(nodeId) ?? [];
  for (let i = 0; i < out.length; i += 1) {
    const e = out[i]!;
    if (e.to === nodeId) continue;
    if (e.rel === "at_corner") {
      register(`at_corner|${e.to}`, e, e.to);
    } else if (e.rel === "across") {
      register(`across|${e.to}|${e.meta?.street ?? ""}`, e, e.to);
    } else if (e.rel === "same_building") {
      register(`same_building|${e.to}`, e, e.to);
    } else if (e.rel === "next_to") {
      register(`next_to|${e.to}`, e, e.to);
    } else if (e.rel === "on_street") {
      register(`on_street|${e.to}`, e, e.to);
    } else if (e.rel === "same_side") {
      register(`same_side|${e.to}|${e.meta?.street ?? ""}`, e, e.to);
    }
  }

  const inc = graph.incoming.get(nodeId) ?? [];
  for (let i = 0; i < inc.length; i += 1) {
    const e = inc[i]!;
    if (e.from === nodeId) continue;
    if (e.rel === "in_sector" && (observerId === undefined || e.from === observerId)) {
      const sectorVal = e.meta?.sector ?? e.meta?.coarse;
      if (sectorVal) {
        register(`in_sector|${e.from}|${sectorVal}`, e, e.from);
      }
    } else if (
      e.rel === "across" ||
      e.rel === "same_building" ||
      e.rel === "next_to" ||
      e.rel === "same_side"
    ) {
      const normalized: SceneEdge = {
        from: nodeId,
        to: e.from,
        rel: e.rel,
        ...(e.meta !== undefined ? { meta: e.meta } : {}),
      };
      const sig =
        e.rel === "across" || e.rel === "same_side"
          ? `${e.rel}|${e.from}|${e.meta?.street ?? ""}`
          : `${e.rel}|${e.from}`;
      register(sig, normalized, e.from);
    }
  }

  return facts;
}

/**
 * Graph-Based Referring Expression Generation (Dale-Reiter / Kelleher-Kruijff /
 * Krahmer-van Deemter): greedily select the lowest-cost distinguishing
 * relational facts that separate `targetId` from `distractorIds`.
 *
 * Returns `{ facts, unique }` where `unique` is honestly `false` when two or
 * more targets remain geometrically indistinguishable within `maxFacts`.
 */
export function distinguish(
  graph: SceneGraph,
  targetId: string,
  distractorIds: readonly string[],
  opts?: DistinguishOptions,
): DistinguishResult {
  const maxFacts = opts?.maxFacts ?? 2;
  const observerId = opts?.observerId ?? graph.observerId;

  const remaining = new Set<string>();
  for (let i = 0; i < distractorIds.length; i += 1) {
    const id = distractorIds[i]!;
    if (id !== targetId) remaining.add(id);
  }
  if (remaining.size === 0) {
    return { facts: [], unique: true };
  }

  const targetFacts = collectNodeFacts(graph, targetId, observerId);
  const distractorFactSigs = new Map<string, ReadonlySet<string>>();
  for (const dId of remaining) {
    const dFacts = collectNodeFacts(graph, dId, observerId);
    distractorFactSigs.set(dId, new Set(dFacts.keys()));
  }

  const chosen: SceneEdge[] = [];
  const usedSigs = new Set<string>();

  while (remaining.size > 0 && chosen.length < maxFacts) {
    let bestFact: DistinguishingFact | null = null;
    let bestEliminated: string[] = [];

    for (const fact of targetFacts.values()) {
      if (usedSigs.has(fact.sig)) continue;
      const eliminated: string[] = [];
      for (const dId of remaining) {
        const dSigs = distractorFactSigs.get(dId);
        if (!dSigs || !dSigs.has(fact.sig)) {
          eliminated.push(dId);
        }
      }
      if (eliminated.length === 0) continue;

      if (!bestFact) {
        bestFact = fact;
        bestEliminated = eliminated;
        continue;
      }

      // Cost lattice ascending -> distractors eliminated descending -> named/salience -> lexical sig.
      const better =
        fact.cost !== bestFact.cost
          ? fact.cost < bestFact.cost
          : eliminated.length !== bestEliminated.length
            ? eliminated.length > bestEliminated.length
            : fact.hasNamedRelatum !== bestFact.hasNamedRelatum
              ? fact.hasNamedRelatum
              : fact.relatumSalience !== bestFact.relatumSalience
                ? fact.relatumSalience < bestFact.relatumSalience
                : fact.sig < bestFact.sig;

      if (better) {
        bestFact = fact;
        bestEliminated = eliminated;
      }
    }

    if (!bestFact) break;
    chosen.push(bestFact.edge);
    usedSigs.add(bestFact.sig);
    for (let i = 0; i < bestEliminated.length; i += 1) {
      remaining.delete(bestEliminated[i]!);
    }
  }

  return {
    facts: chosen,
    unique: remaining.size === 0,
  };
}
