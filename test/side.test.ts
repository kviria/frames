import { describe, expect, it } from "vitest";

import {
  buildCorridorBandPlanar,
  corridorFrame,
  corridorFramePlanar,
  createTangentPlane,
  MAX_CENTERLINE_OFFSET_M,
  METERS_PER_DEG_LAT,
  ON_LINE_TOLERANCE_M,
  sideAgainstRunGeo,
  sideAgainstRunPlanar,
  signedOffsetGeo,
  signedOffsetPlanar,
  unproject,
} from "../src/index.js";

const LAT = 37.7635;
const LNG = -122.415;
const M_LAT = 1 / METERS_PER_DEG_LAT;
const M_LNG = M_LAT / Math.cos((LAT * Math.PI) / 180);

const EAST_WEST_GEO = [
  { lat: LAT, lng: LNG - 200 * M_LNG },
  { lat: LAT, lng: LNG + 200 * M_LNG },
];
const WEST_EAST_GEO = [...EAST_WEST_GEO].reverse();

describe("side — JTS Orientation.index single-run classification", () => {
  it("separates opposite sides and flips sign when polyline direction reverses", () => {
    const north = { lat: LAT + 10 * M_LAT, lng: LNG };
    const south = { lat: LAT - 10 * M_LAT, lng: LNG };
    const oN = signedOffsetGeo(north, EAST_WEST_GEO[0]!, EAST_WEST_GEO[1]!)!;
    const oS = signedOffsetGeo(south, EAST_WEST_GEO[0]!, EAST_WEST_GEO[1]!)!;
    expect(Math.sign(oN)).toBe(-Math.sign(oS));
    expect(Math.abs(oN)).toBeCloseTo(10, 1);

    const oRev = signedOffsetGeo(north, WEST_EAST_GEO[0]!, WEST_EAST_GEO[1]!)!;
    expect(Math.sign(oRev)).toBe(-Math.sign(oN));
    expect(signedOffsetPlanar({ x: 0, y: 10 }, { x: 0, y: 0 }, { x: 0, y: 0 })).toBeNull();
  });

  it("enforces strict epistemic split between no_basis and ill_posed", () => {
    // On centerline -> ill_posed: on_line
    expect(sideAgainstRunGeo({ lat: LAT, lng: LNG }, EAST_WEST_GEO)).toEqual({
      kind: "ill_posed",
      reason: "on_line",
    });
    expect(ON_LINE_TOLERANCE_M).toBe(1.5);

    // Out of reach (> 80 m) -> no_basis: out_of_reach
    expect(
      sideAgainstRunGeo({ lat: LAT + (MAX_CENTERLINE_OFFSET_M + 20) * M_LAT, lng: LNG }, EAST_WEST_GEO),
    ).toEqual({
      kind: "no_basis",
      reason: "out_of_reach",
    });

    // Degenerate -> no_basis: no_geometry
    expect(sideAgainstRunPlanar({ x: 0, y: 10 }, [{ x: 0, y: 0 }])).toEqual({
      kind: "no_basis",
      reason: "no_geometry",
    });
  });

  it("refuses between hairpin legs but answers outside them and inside an L-corner", () => {
    const hairpin = [
      { x: -50, y: 0 },
      { x: 50, y: 0 },
      { x: -50, y: 20 },
    ];
    // Between the two legs -> street_on_both_sides
    expect(sideAgainstRunPlanar({ x: 0, y: 5 }, hairpin)).toEqual({
      kind: "ill_posed",
      reason: "street_on_both_sides",
    });
    // Outside the legs -> ok
    expect(sideAgainstRunPlanar({ x: 0, y: -8 }, hairpin).kind).toBe("ok");
    expect(sideAgainstRunPlanar({ x: 0, y: 25 }, hairpin).kind).toBe("ok");

    // Ordinary right-angle L-corner -> ok on inside
    const corner = [
      { x: -100, y: 0 },
      { x: 0, y: 0 },
      { x: 0, y: 100 },
    ];
    expect(sideAgainstRunPlanar({ x: -10, y: 10 }, corner).kind).toBe("ok");
  });

  it("follows a curved street rather than a straight chord", () => {
    const bend = [
      { x: -100, y: 0 },
      { x: 0, y: 0 },
      { x: 100, y: 40 },
    ];
    const chord = [bend[0]!, bend[2]!];
    const probe = { x: 50, y: 25 };
    const withBend = sideAgainstRunPlanar(probe, bend);
    const withChord = sideAgainstRunPlanar(probe, chord);
    expect(withBend.kind).toBe("ok");
    expect(withChord.kind).toBe("ok");
    if (withBend.kind !== "ok" || withChord.kind !== "ok") return;
    expect(withBend.value.sign).toBe(-withChord.value.sign);
  });

  it("detects vertex disagreement on a sharp bend where adjoining segments tie and disagree", () => {
    // 150° bend at (0, 0): seg 0 goes East (-100,0)->(0,0); seg 1 goes WNW (0,0)->(-86.6,50).
    // Probe at 75° (r = 5 m) sits 5.00 m from seg 0 (sign +1) and 4.83 m from seg 1 (sign -1).
    const sharpBend = [
      { x: -100, y: 0 },
      { x: 0, y: 0 },
      { x: -86.60254, y: 50 },
    ];
    const res = sideAgainstRunPlanar({ x: 1.294, y: 4.83 }, sharpBend);
    expect(res).toEqual({ kind: "ill_posed", reason: "vertex_disagreement" });
  });
});

describe("side — divided-carriageway corridor bands & corridorFrame", () => {
  const nb = [
    { x: 6, y: -200 },
    { x: 6, y: 200 },
  ];
  const sb = [
    { x: -6, y: 200 },
    { x: -6, y: -200 },
  ];

  it("aligns oppositely digitized parallel carriageways <= 40 m apart into one band", () => {
    const bandRes = buildCorridorBandPlanar({ x: -20, y: 0 }, [nb, sb]);
    expect(bandRes.kind).toBe("ok");
    if (bandRes.kind !== "ok") return;
    expect(bandRes.value.isDivided).toBe(true);
    expect(bandRes.value.runs).toHaveLength(2);
    expect(bandRes.value.bandWidthM).toBeCloseTo(12, 6);
  });

  it("classifies same-side, across, deep setback, in_median, and on_line on a divided boulevard", () => {
    const frameRes = corridorFramePlanar({ x: -20, y: 0 }, [nb, sb], [
      { id: "c-south", point: { x: 0, y: -80 } },
      { id: "c-north", point: { x: 0, y: 80 } },
    ]);
    expect(frameRes.kind).toBe("ok");
    if (frameRes.kind !== "ok") return;
    const frame = frameRes.value;

    // West side (same side as origin)
    const westSame = frame.classifyPlanar({ x: -35, y: 20 });
    expect(westSame.kind).toBe("ok");
    if (westSame.kind === "ok") {
      expect(westSame.value.side).toBe("same");
      expect(westSame.value.crossedDividedBand).toBe(false);
      expect(westSame.value.sameBlock).toBe(true);
    }

    // East side (across divided boulevard)
    const eastAcross = frame.classifyPlanar({ x: 30, y: 15 });
    expect(eastAcross.kind).toBe("ok");
    if (eastAcross.kind === "ok") {
      expect(eastAcross.value.side).toBe("across");
      expect(eastAcross.value.crossedDividedBand).toBe(true);
      expect(eastAcross.value.sameBlock).toBe(true);
    }

    // Deep setback on far side of a 30 m wide boulevard: 65 m from far carriageway = 95 m from near carriageway
    const wideFrameRes = corridorFramePlanar(
      { x: -20, y: 0 },
      [
        [{ x: 0, y: -200 }, { x: 0, y: 200 }],
        [{ x: 30, y: 200 }, { x: 30, y: -200 }],
      ],
    );
    expect(wideFrameRes.kind).toBe("ok");
    if (wideFrameRes.kind === "ok") {
      const deepBank = wideFrameRes.value.classifyPlanar({ x: 95, y: 10 });
      expect(deepBank.kind).toBe("ok");
      if (deepBank.kind === "ok") {
        expect(deepBank.value.side).toBe("across");
        expect(deepBank.value.crossedDividedBand).toBe(true);
      }
    }

    // Past the north crossing -> sameBlock = false
    const nextBlock = frame.classifyPlanar({ x: 30, y: 120 });
    expect(nextBlock.kind).toBe("ok");
    if (nextBlock.kind === "ok") {
      expect(nextBlock.value.sameBlock).toBe(false);
    }

    // Strictly between the two carriageways -> ill_posed: in_median
    expect(frame.classifyPlanar({ x: 0, y: 0 })).toEqual({
      kind: "ill_posed",
      reason: "in_median",
    });

    // Directly on either carriageway -> ill_posed: on_line
    expect(frame.classifyPlanar({ x: 6, y: 10 })).toEqual({
      kind: "ill_posed",
      reason: "on_line",
    });
    expect(frame.classifyPlanar({ x: -6, y: 10 })).toEqual({
      kind: "ill_posed",
      reason: "on_line",
    });
  });

  it("refuses corridorFrame when origin itself sits in the median of a divided road", () => {
    expect(corridorFramePlanar({ x: 0, y: 0 }, [nb, sb])).toEqual({
      kind: "ill_posed",
      reason: "in_median",
    });
  });

  it("does not treat end-to-end collinear street chunks as a divided carriageway", () => {
    const chunkA = [{ x: 0, y: 0 }, { x: 0, y: 100 }];
    const chunkB = [{ x: 0, y: 100 }, { x: 0, y: 200 }];
    const bandRes = buildCorridorBandPlanar({ x: 15, y: 95 }, [chunkA, chunkB]);
    expect(bandRes.kind).toBe("ok");
    if (bandRes.kind !== "ok") return;
    expect(bandRes.value.isDivided).toBe(false);
    expect(bandRes.value.runs).toHaveLength(1);
  });

  it("refuses urban-square origin as street_on_both_sides while allowing outer storefronts to see the square island across", () => {
    // 90 m x 90 m named civic square loop (e.g., courthouse or park island surrounded on 4 sides).
    const northLeg = [{ x: 45, y: 45 }, { x: -45, y: 45 }];
    const westLeg = [{ x: -45, y: 45 }, { x: -45, y: -45 }];
    const southLeg = [{ x: -45, y: -45 }, { x: 45, y: -45 }];
    const eastLeg = [{ x: 45, y: -45 }, { x: 45, y: 45 }];
    const squareRuns = [northLeg, westLeg, southLeg, eastLeg];

    // Standing inside the square surrounded on all sides -> ill_posed: street_on_both_sides.
    expect(corridorFramePlanar({ x: 0, y: 0 }, squareRuns)).toEqual({
      kind: "ill_posed",
      reason: "street_on_both_sides",
    });

    // Standing on the outer north sidewalk -> cleanly establishes frame on northLeg;
    // the central building (0, 0) sits directly across northLeg from the storefront.
    const outerFrame = corridorFramePlanar({ x: 0, y: 65 }, squareRuns);
    expect(outerFrame.kind).toBe("ok");
    if (outerFrame.kind !== "ok") return;
    const island = outerFrame.value.classifyPlanar({ x: 0, y: 0 });
    expect(island.kind).toBe("ok");
    if (island.kind === "ok") {
      expect(island.value.side).toBe("across");
    }
  });

  it("supports WGS-84 corridorFrame and alongOrder cleanly", () => {
    const plane = createTangentPlane({ lat: LAT, lng: LNG });
    const geoNb = nb.map((p) => unproject(plane, p));
    const geoSb = sb.map((p) => unproject(plane, p));
    const origin = unproject(plane, { x: -20, y: 0 });
    const frameRes = corridorFrame(origin, [geoNb, geoSb], [], { plane });
    expect(frameRes.kind).toBe("ok");
    if (frameRes.kind !== "ok") return;

    const p1 = { id: "north", location: unproject(plane, { x: 25, y: 40 }) };
    const p2 = { id: "south", location: unproject(plane, { x: 25, y: -40 }) };
    const ordered = frameRes.value.alongOrder([p1, p2]);
    // Primary run is sb (southbound), so y=40 has smaller s than y=-40
    expect(ordered).toHaveLength(2);
    expect(ordered[0]!.s).toBeLessThan(ordered[1]!.s);
  });
});
