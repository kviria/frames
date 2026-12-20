import { describe, expect, it } from "vitest";

import {
  bearingDeg,
  blockBounds,
  blockBoundsGeo,
  blockEnds,
  blockEndsGeo,
  COLOCATED_DOORS_M,
  compass8,
  createTangentPlane,
  distanceM,
  groupRowPositions,
  isWithinBlockBounds,
  locateOnRun,
  locateOnRunGeo,
  METERS_PER_DEG_LAT,
  normalizeHeading,
  planarBearingDeg,
  planarDistanceM,
  polylineLengthGeoM,
  polylineLengthM,
  project,
  relativeAngleDeg,
  unproject,
} from "../src/index.js";

describe("plane — tangent plane, distances, bearings, compass8", () => {
  const SF = { lat: 37.7635, lng: -122.415 };

  it("projects and unprojects round-trip within sub-millimeter precision", () => {
    const plane = createTangentPlane(SF);
    const target = { lat: 37.7725, lng: -122.404 };
    const pt = project(plane, target);
    const back = unproject(plane, pt);
    expect(back.lat).toBeCloseTo(target.lat, 10);
    expect(back.lng).toBeCloseTo(target.lng, 10);
    // Relative accuracy vs haversine within 2 km (< 0.5% due to WGS-84 vs mean sphere)
    const hav = distanceM(SF, target);
    const euc = planarDistanceM({ x: 0, y: 0 }, pt);
    expect(Math.abs(euc - hav) / hav).toBeLessThan(0.005);
  });

  it("rejects invalid tangent plane origins", () => {
    expect(() => createTangentPlane({ lat: Number.NaN, lng: 0 })).toThrow(RangeError);
    expect(() => createTangentPlane({ lat: 90, lng: 0 })).toThrow(RangeError);
    expect(() => createTangentPlane({ lat: 0, lng: 181 })).toThrow(RangeError);
  });

  it("validates and normalizes headings cleanly", () => {
    expect(normalizeHeading(0)).toBe(0);
    expect(normalizeHeading(-0)).toBe(0);
    expect(normalizeHeading(360)).toBe(0);
    expect(normalizeHeading(180.5)).toBe(180.5);
    expect(normalizeHeading(-0.01)).toBeNull();
    expect(normalizeHeading(360.01)).toBeNull();
    expect(normalizeHeading(Number.NaN)).toBeNull();
    expect(normalizeHeading(Number.POSITIVE_INFINITY)).toBeNull();
  });

  it("computes clockwise bearings and signed relative angles in (-180, +180]", () => {
    const north = { lat: SF.lat + 50 / METERS_PER_DEG_LAT, lng: SF.lng };
    const east = {
      lat: SF.lat,
      lng: SF.lng + 50 / (METERS_PER_DEG_LAT * Math.cos((SF.lat * Math.PI) / 180)),
    };
    expect(bearingDeg(SF, north)).toBeCloseTo(0, 3);
    expect(bearingDeg(SF, east)).toBeCloseTo(90, 1);
    expect(bearingDeg(east, SF)).toBeCloseTo(270, 1);
    expect(bearingDeg(SF, SF)).toBe(0);

    expect(planarBearingDeg({ x: 0, y: 0 }, { x: 0, y: 10 })).toBeCloseTo(0, 9);
    expect(planarBearingDeg({ x: 0, y: 0 }, { x: 10, y: 0 })).toBeCloseTo(90, 9);
    expect(planarBearingDeg({ x: 0, y: 0 }, { x: 0, y: -10 })).toBeCloseTo(180, 9);
    expect(planarBearingDeg({ x: 0, y: 0 }, { x: -10, y: 0 })).toBeCloseTo(270, 9);

    expect(relativeAngleDeg(10, 350)).toBeCloseTo(-20, 9);
    expect(relativeAngleDeg(350, 10)).toBeCloseTo(20, 9);
    expect(relativeAngleDeg(0, 180)).toBe(180);
    expect(relativeAngleDeg(90, 0)).toBe(-90);
    expect(relativeAngleDeg(45, 45)).toBe(0);
  });

  it("maps bearings to 8-way compass labels", () => {
    expect(compass8(0)).toBe("north");
    expect(compass8(22.4)).toBe("north");
    expect(compass8(22.5)).toBe("northeast");
    expect(compass8(90)).toBe("east");
    expect(compass8(135)).toBe("southeast");
    expect(compass8(180)).toBe("south");
    expect(compass8(225)).toBe("southwest");
    expect(compass8(270)).toBe("west");
    expect(compass8(315)).toBe("northwest");
    expect(compass8(359.9)).toBe("north");
  });
});

describe("linear — ISO 19148 locateOnRun, blockBounds, blockEnds", () => {
  const straight = [
    { x: 0, y: 0 },
    { x: 100, y: 0 },
  ];

  it("reports perpendicular foot, distance, and segment index", () => {
    const loc = locateOnRun(straight, { x: 30, y: 12 })!;
    expect(loc.s).toBeCloseTo(30, 6);
    expect(loc.totalLengthM).toBeCloseTo(100, 6);
    expect(loc.perpendicularDistM).toBeCloseTo(12, 6);
    expect(loc.segmentIndex).toBe(0);
    expect(loc.extrapolated).toBe(false);
    expect(loc.projected.x).toBeCloseTo(30, 6);
    expect(loc.projected.y).toBeCloseTo(0, 6);
  });

  it("accumulates length across vertices and stays continuous at interior corners", () => {
    const bent = [
      { x: 0, y: 0 },
      { x: 50, y: 0 },
      { x: 50, y: 50 },
    ];
    expect(polylineLengthM(bent)).toBeCloseTo(100, 6);
    expect(locateOnRun(bent, { x: 58, y: 20 })!.s).toBeCloseTo(70, 6);
    expect(locateOnRun(bent, { x: 60, y: -10 })!.s).toBeCloseTo(50, 6);
    expect(locateOnRun(bent, { x: 60, y: -10 })!.extrapolated).toBe(false);
  });

  it("extrapolates past clipped start and end vertices cleanly", () => {
    const before = locateOnRun(straight, { x: -20, y: 8 })!;
    const after = locateOnRun(straight, { x: 130, y: 8 })!;
    expect(before.s).toBeCloseTo(-20, 6);
    expect(before.extrapolated).toBe(true);
    expect(after.s).toBeCloseTo(130, 6);
    expect(after.extrapolated).toBe(true);
    expect(locateOnRun(straight, { x: 135, y: 8 })!.s).toBeGreaterThan(after.s);
  });

  it("skips repeated vertices and returns null on degenerate runs", () => {
    const withDup = [
      { x: 0, y: 0 },
      { x: 0, y: 0 },
      { x: 100, y: 0 },
    ];
    const loc = locateOnRun(withDup, { x: 30, y: 5 })!;
    expect(loc.s).toBeCloseTo(30, 6);
    expect(loc.totalLengthM).toBeCloseTo(100, 6);
    expect(locateOnRun([{ x: 10, y: 10 }, { x: 10, y: 10 }], { x: 30, y: 5 })).toBeNull();
  });

  it("orders a 270-degree loop street monotonically by walking distance", () => {
    const run: Array<{ x: number; y: number }> = [];
    for (let deg = 0; deg <= 270; deg += 5) {
      const r = (deg * Math.PI) / 180;
      run.push({ x: 100 * Math.cos(r), y: 100 * Math.sin(r) });
    }
    const buildings: Array<{ deg: number; x: number; y: number }> = [];
    for (let deg = 0; deg <= 270; deg += 15) {
      const r = (deg * Math.PI) / 180;
      buildings.push({ deg, x: 110 * Math.cos(r), y: 110 * Math.sin(r) });
    }
    const ordered = [...buildings]
      .sort((a, b) => locateOnRun(run, a)!.s - locateOnRun(run, b)!.s)
      .map((b) => b.deg);
    expect(ordered).toEqual(buildings.map((b) => b.deg));
  });

  it("computes blockBounds and blockEnds in both planar and WGS-84 coordinates", () => {
    const crossings = [
      { id: "c-west", point: { x: 10, y: 0 }, streets: ["Main St", "1st Ave"] },
      { id: "c-east", point: { x: 80, y: 0 }, streets: ["Main St", "2nd Ave"] },
      { id: "c-far", point: { x: 200, y: 0 }, streets: ["Main St", "3rd Ave"] },
    ];
    const bounds = blockBounds(straight, crossings, 45);
    expect(bounds.lowerS).toBeCloseTo(10, 6);
    expect(bounds.upperS).toBeCloseTo(80, 6);
    expect(bounds.lowerCrossing?.id).toBe("c-west");
    expect(bounds.upperCrossing?.id).toBe("c-east");
    expect(isWithinBlockBounds(bounds, 50)).toBe(true);
    expect(isWithinBlockBounds(bounds, 5)).toBe(false);
    expect(isWithinBlockBounds(bounds, 90)).toBe(false);

    const ends = blockEnds(straight, crossings, 45);
    expect(ends.behind?.crossing.id).toBe("c-west");
    expect(ends.behind?.distanceAlongM).toBeCloseTo(35, 6);
    expect(ends.ahead?.crossing.id).toBe("c-east");
    expect(ends.ahead?.distanceAlongM).toBeCloseTo(35, 6);

    // WGS-84 wrapper parity
    const origin = { lat: 0, lng: 0 };
    const plane = createTangentPlane(origin);
    const geoRun = straight.map((p) => unproject(plane, p));
    const geoCrossings = crossings.map((c) => ({
      id: c.id,
      location: unproject(plane, c.point),
      streets: c.streets,
    }));
    expect(polylineLengthGeoM(geoRun, plane)).toBeCloseTo(100, 4);
    expect(locateOnRunGeo(geoRun, unproject(plane, { x: 30, y: 12 }), plane)!.s).toBeCloseTo(30, 4);
    const gBounds = blockBoundsGeo(geoRun, geoCrossings, unproject(plane, { x: 45, y: 5 }), { plane })!;
    expect(gBounds.lowerCrossing?.id).toBe("c-west");
    expect(gBounds.upperCrossing?.id).toBe("c-east");
    const gEnds = blockEndsGeo(geoRun, geoCrossings, unproject(plane, { x: 45, y: 5 }), { plane })!;
    expect(gEnds.behind?.crossing.id).toBe("c-west");
    expect(gEnds.ahead?.crossing.id).toBe("c-east");
  });

  it("groups co-located positions without chaining past tolerance", () => {
    const groups = groupRowPositions(
      [
        { item: "a", s: 10 },
        { item: "b", s: 10 + COLOCATED_DOORS_M * 0.6 },
        { item: "c", s: 10 + COLOCATED_DOORS_M * 1.1 },
      ],
      COLOCATED_DOORS_M,
    );
    expect(groups).toHaveLength(2);
    expect(groups[0]!.items).toEqual(["a", "b"]);
    expect(groups[1]!.items).toEqual(["c"]);
  });
});
