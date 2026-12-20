import { describe, expect, it } from "vitest";

import {
  BARRIER_ENDPOINT_MARGIN_M,
  bearingDeg,
  classifyEgocentric,
  classifyEgocentricPlanar,
  classifySector8,
  clusterCrossings,
  clusterCrossingsPlanar,
  CORNER_RADIUS_M,
  CORNER_ZONE_M,
  corridorFramePlanar,
  facesStreetBboxPlanar,
  hasJunctionArmPlanar,
  indexPlanarBarriers,
  inDirection,
  inDirectionPlanar,
  intrinsicDoorSidePlanar,
  isAtCornerPlanar,
  JUNCTION_MERGE_RADIUS_M,
  METERS_PER_DEG_LAT,
  RELATIVE_MIN_M,
  separatedByBarrier,
  separatedByBarrierPlanar,
  separatedByIndexedBarriers,
} from "../src/index.js";

const SF = { lat: 37.76326, lng: -122.4152 };
const RITE_SPOT = { lat: 37.76377118, lng: -122.41501821 };
const ROBINS = { lat: 37.76350333, lng: -122.41631976 };

describe("egocentric — Freksa Double-Cross & Frank directional cones", () => {
  it("guards invalid headings and too-close targets in exact order", () => {
    expect(classifyEgocentricPlanar({ x: 0, y: 0 }, Number.NaN, { x: 0, y: 50 })).toEqual({
      kind: "ill_posed",
      reason: "invalid_heading",
    });
    expect(classifyEgocentricPlanar({ x: 0, y: 0 }, -10, { x: 0, y: 50 })).toEqual({
      kind: "ill_posed",
      reason: "invalid_heading",
    });
    expect(classifyEgocentricPlanar({ x: 0, y: 0 }, 361, { x: 0, y: 50 })).toEqual({
      kind: "ill_posed",
      reason: "invalid_heading",
    });
    // Heading 360 wraps to 0 cleanly
    expect(classifyEgocentricPlanar({ x: 0, y: 0 }, 360, { x: 0, y: 50 }).kind).toBe("ok");
    // Non-finite or out-of-range coordinates return no_basis: no_geometry (never too_close)
    expect(classifyEgocentricPlanar({ x: 0, y: 0 }, 0, { x: Number.NaN, y: 50 })).toEqual({
      kind: "no_basis",
      reason: "no_geometry",
    });
    expect(classifyEgocentric({ lat: 37.76, lng: -122.41 }, 0, { lat: 95, lng: -122.41 })).toEqual({
      kind: "no_basis",
      reason: "no_geometry",
    });
    expect(inDirectionPlanar({ x: 0, y: 0 }, 0, { x: Number.POSITIVE_INFINITY, y: 0 }, "ahead")).toEqual({
      kind: "no_basis",
      reason: "no_geometry",
    });
    // Under RELATIVE_MIN_M (10 m) -> too_close
    expect(
      classifyEgocentricPlanar({ x: 0, y: 0 }, 0, { x: 0, y: RELATIVE_MIN_M - 1 }),
    ).toEqual({
      kind: "ambiguous",
      reason: "too_close",
    });
  });

  it("enforces stationary non-overlapping cones with boundary tolerance dead-zones", () => {
    const atAngle = (deg: number, r = 50) => ({
      x: r * Math.sin((deg * Math.PI) / 180),
      y: r * Math.cos((deg * Math.PI) / 180),
    });

    // Clear interior angles (default ε = 5°)
    expect(classifyEgocentricPlanar({ x: 0, y: 0 }, 0, atAngle(0))).toMatchObject({
      kind: "ok",
      value: { coarse: "ahead", sector8: "ahead" },
    });
    expect(classifyEgocentricPlanar({ x: 0, y: 0 }, 0, atAngle(90))).toMatchObject({
      kind: "ok",
      value: { coarse: "right", sector8: "right" },
    });
    expect(classifyEgocentricPlanar({ x: 0, y: 0 }, 0, atAngle(-90))).toMatchObject({
      kind: "ok",
      value: { coarse: "left", sector8: "left" },
    });
    expect(classifyEgocentricPlanar({ x: 0, y: 0 }, 0, atAngle(175))).toMatchObject({
      kind: "ok",
      value: { coarse: "behind", sector8: "behind" },
    });

    // Boundary dead-zone at 45° and 135° (±5°)
    expect(classifyEgocentricPlanar({ x: 0, y: 0 }, 0, atAngle(45))).toEqual({
      kind: "ambiguous",
      reason: "cone_boundary",
    });
    expect(classifyEgocentricPlanar({ x: 0, y: 0 }, 0, atAngle(135))).toEqual({
      kind: "ambiguous",
      reason: "cone_boundary",
    });
    // classifySector8 still provides 8-way sector without refusal
    expect(classifySector8(45)).toBe("ahead-right");
    expect(classifySector8(135)).toBe("behind-right");

    // Deterministic tie-break when ε = 0
    expect(
      classifyEgocentricPlanar({ x: 0, y: 0 }, 0, atAngle(45), { boundaryToleranceDeg: 0 }),
    ).toMatchObject({ kind: "ok", value: { coarse: "ahead" } });
    expect(
      classifyEgocentricPlanar({ x: 0, y: 0 }, 0, atAngle(135), { boundaryToleranceDeg: 0 }),
    ).toMatchObject({ kind: "ok", value: { coarse: "right" } });

    // Hard invariant: |θ| > 135° NEVER matches "right" or "left"
    for (const deg of [136, 145, 160, 179, 180, -136, -150, -179]) {
      expect(
        inDirectionPlanar({ x: 0, y: 0 }, 0, atAngle(deg), "right", { boundaryToleranceDeg: 0 }),
      ).toEqual({ kind: "ok", value: false });
      expect(
        inDirectionPlanar({ x: 0, y: 0 }, 0, atAngle(deg), "left", { boundaryToleranceDeg: 0 }),
      ).toEqual({ kind: "ok", value: false });
    }
  });

  it("supports corridor mode with (0°, +110°] right cone and street-side filtering", () => {
    const run = [
      { x: 0, y: -200 },
      { x: 0, y: 200 },
    ];
    // Observer walking North (heading 0°) on west sidewalk (-12, 0)
    const obs = { x: -12, y: 0 };
    const frameRes = corridorFramePlanar(obs, [run]);
    expect(frameRes.kind).toBe("ok");
    if (frameRes.kind !== "ok") return;
    const opts = { mode: "corridor" as const, corridorFrame: frameRes.value };

    // Target on east (right) side ahead-right -> matches "right"
    expect(inDirectionPlanar(obs, 0, { x: 15, y: 60 }, "right", opts)).toEqual({
      kind: "ok",
      value: true,
    });
    // Target on east side slightly behind perpendicular (+105° <= 110°) -> still matches
    expect(inDirectionPlanar(obs, 0, { x: 30, y: -8 }, "right", opts)).toEqual({
      kind: "ok",
      value: true,
    });
    // Target southeast (+145° > 110°) -> behind, strictly excluded from "right"!
    expect(inDirectionPlanar(obs, 0, { x: 30, y: -50 }, "right", opts)).toEqual({
      kind: "ok",
      value: false,
    });
    // Target on west (left!) side of centerline even though slightly right of observer's raw bearing -> excluded!
    expect(inDirectionPlanar(obs, 0, { x: -6, y: 60 }, "right", opts)).toEqual({
      kind: "ok",
      value: false,
    });

    // Corridor mode without snapped corridor (e.g. open plaza) falls back to heading-only (0°, +110°]
    const plazaCls = classifyEgocentricPlanar(obs, 0, { x: 40, y: 5 }, { mode: "corridor" });
    expect(plazaCls).toMatchObject({ kind: "ok", value: { coarse: "right", corridorAligned: false } });
    expect(inDirectionPlanar(obs, 0, { x: 30, y: -50 }, "right", { mode: "corridor" })).toEqual({
      kind: "ok",
      value: false,
    });
  });

  it("matches San Francisco reference truth: facing Robin's Cafe, Rite Spot Cafe is on the right", () => {
    const h = bearingDeg(SF, ROBINS);
    const res = classifyEgocentric(SF, h, RITE_SPOT);
    expect(res.kind).toBe("ok");
    if (res.kind !== "ok") return;
    expect(res.value.sector8).toBe("right");
    expect(res.value.coarse).toBe("right");
    expect(inDirection(SF, h, RITE_SPOT, "right")).toEqual({ kind: "ok", value: true });
  });
});

describe("corner — junction clustering, NYC 12-10 corners, T-junction arm & Levinson intrinsic door", () => {
  it("clusters split junctions deterministically independent of input order and enforces 45 m radius", () => {
    const pin = { lat: 37.7633, lng: -122.4148 };
    const mLat = 1 / 111_195;

    // Split renaming junction (~14 m apart)
    const a = { id: "c-b", location: pin, streets: ["East Pikes Peak Ave", "North Nevada Ave", "South Nevada Ave"] };
    const b = { id: "c-a", location: { lat: pin.lat + 0.000126, lng: pin.lng }, streets: ["East Pikes Peak Ave", "South Nevada Ave"] };
    const merged1 = clusterCrossings([a, b]);
    const merged2 = clusterCrossings([b, a]);
    expect(merged1).toEqual(merged2);
    expect(merged1).toHaveLength(1);
    expect(merged1[0]!.id).toBe("c-a");
    expect(merged1[0]!.streets).toEqual(["East Pikes Peak Ave", "South Nevada Ave", "North Nevada Ave"]);

    // Exact 45 m boundary
    const inside = clusterCrossings([
      { id: "x", location: pin, streets: ["A St", "B St"] },
      { id: "y", location: { lat: pin.lat + (JUNCTION_MERGE_RADIUS_M - 1) * mLat, lng: pin.lng }, streets: ["A St", "B St"] },
    ]);
    const outside = clusterCrossings([
      { id: "x", location: pin, streets: ["A St", "B St"] },
      { id: "y", location: { lat: pin.lat + (JUNCTION_MERGE_RADIUS_M + 1) * mLat, lng: pin.lng }, streets: ["A St", "B St"] },
    ]);
    expect(inside).toHaveLength(1);
    expect(outside).toHaveLength(2);

    // Planar clustering avoids chaining along avenues
    const chain = clusterCrossingsPlanar([
      { id: "c1", point: { x: 0, y: 0 }, streets: ["A", "1"] },
      { id: "c2", point: { x: 35, y: 0 }, streets: ["A", "2"] },
      { id: "c3", point: { x: 70, y: 0 }, streets: ["A", "3"] },
    ]);
    expect(chain).toHaveLength(2);
    expect(chain[0]!.memberIds).toEqual(["c1", "c2"]);
    expect(chain[1]!.memberIds).toEqual(["c3"]);
  });

  it("classifies corners by 30 m radius, NYC 12-10 first-door 30.48 m zone, and T-junction arms", () => {
    const folsom = [
      { x: 0, y: -200 },
      { x: 0, y: 200 },
    ];
    const seventeenthPlus = [
      { x: -200, y: 0 },
      { x: 200, y: 0 },
    ];
    const seventeenthT = [
      { x: 0, y: 0 },
      { x: 200, y: 0 },
    ];
    const junction = { x: 0, y: 0 };

    // Within 30 m radius
    expect(CORNER_RADIUS_M).toBe(30);
    expect(CORNER_ZONE_M).toBe(30.48);
    expect(isAtCornerPlanar({ x: 18, y: -15 }, { x: 18, y: -15 }, junction, folsom)).toBe(true);

    // Beyond 30 m straight-line (hypot(22, -26) = 34.06 m > 30 m), but 26 m <= 30.48 m along Folsom and first door!
    const farDoor = { x: 22, y: -26 };
    expect(
      isAtCornerPlanar(farDoor, farDoor, junction, folsom, {
        sameSideDoors: [{ x: 22, y: -55 }],
      }),
    ).toBe(true);

    // Blocked when another door sits closer to the crossing on the same side
    expect(
      isAtCornerPlanar(farDoor, farDoor, junction, folsom, {
        sameSideDoors: [{ x: 22, y: -12 }, { x: 22, y: -55 }],
      }),
    ).toBe(false);

    // T-junction: east side (stem) qualifies, west side (flat side of T) does NOT!
    expect(hasJunctionArmPlanar(junction, [folsom], [seventeenthT], { x: 18, y: -15 })).toBe(true);
    expect(hasJunctionArmPlanar(junction, [folsom], [seventeenthT], { x: -18, y: -15 })).toBe(false);
    expect(
      isAtCornerPlanar({ x: -18, y: -15 }, { x: -18, y: -15 }, junction, folsom, {
        crossStreetRuns: [seventeenthT],
      }),
    ).toBe(false);
    // At a full '+' crossing, west side DOES qualify
    expect(
      isAtCornerPlanar({ x: -18, y: -15 }, { x: -18, y: -15 }, junction, folsom, {
        crossStreetRuns: [seventeenthPlus],
      }),
    ).toBe(true);
  });

  it("checks building frontage bounding boxes within FRONTAGE_M (12 m)", () => {
    const run = [
      { x: 0, y: -100 },
      { x: 0, y: 100 },
    ];
    expect(facesStreetBboxPlanar([10, -10, 30, 10], run)).toBe(true);
    expect(facesStreetBboxPlanar([15, -10, 35, 10], run)).toBe(false);
  });

  it("computes Levinson intrinsic door side invariant to street polyline reversal", () => {
    const eastRun = [
      { x: -20, y: 0 },
      { x: 80, y: 0 },
    ];
    const westRun = [...eastRun].reverse();

    // Door 103 north of Main St at (20, 12); facing the door (north): 101 (west) is left, 105 (east) is right
    const door103 = { x: 20, y: 12 };
    expect(intrinsicDoorSidePlanar(door103, eastRun, { x: 0, y: 12 })).toEqual({ kind: "ok", value: "left" });
    expect(intrinsicDoorSidePlanar(door103, eastRun, { x: 40, y: 12 })).toEqual({ kind: "ok", value: "right" });
    expect(intrinsicDoorSidePlanar(door103, westRun, { x: 0, y: 12 })).toEqual({ kind: "ok", value: "left" });
    expect(intrinsicDoorSidePlanar(door103, westRun, { x: 40, y: 12 })).toEqual({ kind: "ok", value: "right" });

    // Door 102 south of Main St at (30, -12); facing south: 100 (west) is right, 104 (east) is left
    const door102 = { x: 30, y: -12 };
    expect(intrinsicDoorSidePlanar(door102, eastRun, { x: 10, y: -12 })).toEqual({ kind: "ok", value: "right" });
    expect(intrinsicDoorSidePlanar(door102, eastRun, { x: 50, y: -12 })).toEqual({ kind: "ok", value: "left" });

    // Across the street is in front ("ahead") of the facade; further north is "behind" the building
    expect(intrinsicDoorSidePlanar(door103, eastRun, { x: 20, y: -12 })).toEqual({ kind: "ok", value: "ahead" });
    expect(intrinsicDoorSidePlanar(door103, eastRun, { x: 20, y: 35 })).toEqual({ kind: "ok", value: "behind" });

    // Perspective "from_facade" flips left/right for someone looking out of the doorway
    expect(
      intrinsicDoorSidePlanar(door103, eastRun, { x: 40, y: 12 }, { perspective: "from_facade" }),
    ).toEqual({ kind: "ok", value: "left" });
  });
});

describe("barrier — RCC-8 topological separation with endpoint trimming", () => {
  it("detects linear and polygon barriers and trims 2 m endpoint margin", () => {
    const highway = {
      id: "i95",
      kind: "highway" as const,
      name: "I-95",
      geometry: [
        { x: 0, y: -100 },
        { x: 0, y: 100 },
      ],
    };
    const lagoon = {
      id: "bay",
      kind: "water" as const,
      name: "Biscayne Bay",
      isPolygon: true,
      geometry: [
        { x: 50, y: -40 },
        { x: 120, y: -40 },
        { x: 120, y: 40 },
        { x: 50, y: 40 },
      ],
    };

    expect(BARRIER_ENDPOINT_MARGIN_M).toBe(2);

    // Crossing I-95
    const hitHwy = separatedByBarrierPlanar({ x: -30, y: 0 }, { x: 30, y: 0 }, [highway, lagoon]);
    expect(hitHwy.separated).toBe(true);
    expect(hitHwy.crossed).toEqual([{ id: "i95", kind: "highway", name: "I-95" }]);

    // Crossing both I-95 and the bay polygon
    const hitBoth = separatedByBarrierPlanar({ x: -30, y: 0 }, { x: 80, y: 0 }, [highway, lagoon]);
    expect(hitBoth.crossed.map((c) => c.id)).toEqual(["i95", "bay"]);

    // Cafe sitting right ON the bay seawall (x = 50) talking to a point inland (x = 20): trimmed 2 m prevents false self-crossing!
    const seawallCafe = separatedByBarrierPlanar({ x: 20, y: 0 }, { x: 50, y: 0 }, [lagoon]);
    expect(seawallCafe.separated).toBe(false);

    // Indexed barrier parity
    const indexed = indexPlanarBarriers([highway, lagoon]);
    expect(separatedByIndexedBarriers({ x: -30, y: 0 }, { x: 80, y: 0 }, indexed)).toEqual(hitBoth);

    // WGS-84 barrier separation
    const mLat = 1 / METERS_PER_DEG_LAT;
    const geoRes = separatedByBarrier(
      { lat: 25.774, lng: -80.19 },
      { lat: 25.774 + 100 * mLat, lng: -80.19 },
      [
        {
          id: "rail-1",
          kind: "rail",
          geometry: [
            { lat: 25.774 + 50 * mLat, lng: -80.195 },
            { lat: 25.774 + 50 * mLat, lng: -80.185 },
          ],
        },
      ],
    );
    expect(geoRes.separated).toBe(true);
    expect(geoRes.crossed[0]?.kind).toBe("rail");
  });
});
