import { describe, expect, it } from "vitest";

import {
  buildSceneGraph,
  composeWithVisibility,
  corridorFrame,
  createTangentPlane,
  groundConstraints,
  inDirection,
  separatedByBarrier,
  unproject,
  type BarrierFeature,
  type GeoPolyline,
} from "../src/index.js";

/**
 * Downtown Miami & Brickell Avenue real-world regression fixtures:
 * - Anchor A: Biscayne Blvd N (25.7782, -80.1886), heading 0° (North)
 * - Anchor B: Brickell Ave S  (25.7672, -80.1936), heading 180° (South)
 * - Anchor C: Biscayne / Bayfront (25.7743, -80.1886)
 */

describe("Miami / Brickell real-world spatial frame fixtures", () => {
  it("Anchor A (Biscayne Blvd N, heading 0°): 'coffee on my right' excludes behind-observer southeast cafe", () => {
    const anchorA = { lat: 25.7782, lng: -80.1886 };
    const plane = createTangentPlane(anchorA);

    // Divided Biscayne Blvd: northbound east carriageway & southbound west carriageway (~24 m apart)
    const biscayneNB: GeoPolyline = [
      unproject(plane, { x: 12, y: -300 }),
      unproject(plane, { x: 12, y: 400 }),
    ];
    const biscayneSB: GeoPolyline = [
      unproject(plane, { x: -12, y: 400 }),
      unproject(plane, { x: -12, y: -300 }),
    ];

    // Observer standing on west sidewalk of Biscayne Blvd facing North (0°)
    const observer = unproject(plane, { x: -20, y: 0 });
    const frameRes = corridorFrame(observer, [biscayneNB, biscayneSB], [], { plane });
    expect(frameRes.kind).toBe("ok");
    if (frameRes.kind !== "ok") return;

    // Measured southeast cafe (~175 m SE, bearing ~142° -> behind observer!)
    const miamiArtsCafe = unproject(plane, { x: 108, y: -138 });
    // East-side coffee kiosk ahead-right across Biscayne (~45 m E, 70 m N, bearing ~33°)
    const bayfrontCoffee = unproject(plane, { x: 35, y: 70 });
    // West-side coffee shop ahead-left on same west blockface (~24 m W, 55 m N)
    const westSideCoffee = unproject(plane, { x: -24, y: 55 });

    const opts = { mode: "corridor" as const, corridorFrame: frameRes.value };
    expect(inDirection(observer, 0, miamiArtsCafe, "right", opts)).toEqual({ kind: "ok", value: false });
    expect(inDirection(observer, 0, bayfrontCoffee, "right", opts)).toEqual({ kind: "ok", value: true });
    expect(inDirection(observer, 0, westSideCoffee, "right", opts)).toEqual({ kind: "ok", value: false });
    expect(inDirection(observer, 0, westSideCoffee, "left", opts)).toEqual({ kind: "ok", value: true });
  });

  it("Anchor A (Biscayne Blvd N, heading 0°): 'what is in front of me' / 'ahead-right' composes with visibility", () => {
    const anchorA = { lat: 25.7782, lng: -80.1886 };
    const plane = createTangentPlane(anchorA);

    const landmarks = [
      { id: "kaseya-center", name: "Kaseya Center", location: unproject(plane, { x: 10, y: 357 }) },
      { id: "freedom-tower", name: "Freedom Tower", location: unproject(plane, { x: -95, y: 241 }) },
      { id: "elser-hotel", name: "The Elser Hotel", location: unproject(plane, { x: -45, y: 71 }) },
      { id: "bayfront-park", name: "Bayfront Park", location: unproject(plane, { x: 72, y: 5 }) },
      { id: "occluded-tower", name: "Occluded Building", location: unproject(plane, { x: 5, y: 200 }) },
      { id: "behind-cafe", name: "Miami Arts Cafe", location: unproject(plane, { x: 108, y: -138 }) },
    ];

    const visibility = (id: string) => {
      if (id === "occluded-tower") return "occluded" as const;
      if (id === "kaseya-center") return "visible_above_skyline" as const;
      return "directly_visible" as const;
    };

    // Visible landmarks ahead of observer (heading 0°)
    const aheadRes = composeWithVisibility(
      landmarks,
      { observer: anchorA, headingDeg: 0, options: { mode: "corridor" } },
      visibility,
      { direction: "ahead" },
    );
    expect(aheadRes.kind).toBe("ok");
    if (aheadRes.kind !== "ok") return;
    // Directly visible ahead ranked before visible_above_skyline; occluded & behind & pure-east excluded
    expect(aheadRes.value.map((x) => x.id)).toEqual(["elser-hotel", "freedom-tower", "kaseya-center"]);

    // Visible landmarks on right in corridor mode
    const rightRes = composeWithVisibility(
      landmarks,
      { observer: anchorA, headingDeg: 0, options: { mode: "corridor" } },
      visibility,
      { direction: "right" },
    );
    expect(rightRes.kind).toBe("ok");
    if (rightRes.kind !== "ok") return;
    expect(rightRes.value.map((x) => x.id)).toEqual(["bayfront-park", "kaseya-center"]);
    expect(rightRes.value.map((x) => x.id)).not.toContain("behind-cafe");
    expect(rightRes.value.map((x) => x.id)).not.toContain("occluded-tower");
  });

  it("Anchor B (Brickell Ave S, heading 180°): 'banks on my right' handles divided carriageways and deep setbacks", () => {
    const anchorB = { lat: 25.7672, lng: -80.1936 };
    const plane = createTangentPlane(anchorB);

    // Brickell Ave dual carriageways (20 m separation, oppositely digitized)
    const brickellNB: GeoPolyline = [
      unproject(plane, { x: 10, y: -300 }),
      unproject(plane, { x: 10, y: 300 }),
    ];
    const brickellSB: GeoPolyline = [
      unproject(plane, { x: -10, y: 300 }),
      unproject(plane, { x: -10, y: -300 }),
    ];

    // Observer heading South (180°) on west sidewalk -> right is WEST, left is EAST
    const observer = unproject(plane, { x: -16, y: 0 });
    const places = [
      // Deep-setback west-side banks ahead-right (x = -65 m = 55 m from SB carriageway, 75 m from NB)
      { id: "bank-west-1", name: "Brickell West Bank", tags: ["bank"], street: "Brickell Avenue", location: unproject(plane, { x: -45, y: -60 }) },
      { id: "bank-west-deep", name: "Tower Financial Plaza", tags: ["bank"], street: "Brickell Avenue", location: unproject(plane, { x: -68, y: -25 }) },
      // East-side bank (on the observer's LEFT when heading South)
      { id: "bank-east", name: "Bayfront Trust Bank", tags: ["bank"], street: "Brickell Avenue", location: unproject(plane, { x: 35, y: -50 }) },
      // Bank behind observer to the northwest (heading 180°, north is behind!)
      { id: "bank-behind", name: "North Brickell Bank", tags: ["bank"], street: "Brickell Avenue", location: unproject(plane, { x: -40, y: 120 }) },
    ];

    const graph = buildSceneGraph({
      observer: { location: observer, heading: 180, mode: "corridor" },
      streets: [{ name: "Brickell Avenue", runs: [brickellNB, brickellSB] }],
      places,
    });

    const banksRight = groundConstraints(graph, [
      { type: "tag", tag: "bank" },
      { type: "sector", sector: "right" },
    ]);

    expect(banksRight.map((r) => r.nodeId)).toEqual(["bank-west-deep", "bank-west-1"]);
  });

  it("Anchor C (Biscayne / Bayfront): 'across from Kaseya Center' grounds facing west-side blockface and flags barriers", () => {
    const anchorC = { lat: 25.7743, lng: -80.1886 };
    const plane = createTangentPlane(anchorC);

    // Divided Biscayne Blvd (~26 m between carriageways)
    const biscayneNB: GeoPolyline = [
      unproject(plane, { x: 13, y: -250 }),
      unproject(plane, { x: 13, y: 450 }),
    ];
    const biscayneSB: GeoPolyline = [
      unproject(plane, { x: -13, y: 450 }),
      unproject(plane, { x: -13, y: -250 }),
    ];
    // Biscayne Bay waterfront barrier east of Kaseya Center
    const bayBarrier: BarrierFeature = {
      id: "biscayne-bay",
      kind: "water",
      name: "Biscayne Bay",
      geometry: [
        unproject(plane, { x: 85, y: -250 }),
        unproject(plane, { x: 85, y: 450 }),
      ],
    };

    const kaseyaLoc = unproject(plane, { x: 45, y: 100 });
    const kaseyaDoor = unproject(plane, { x: 25, y: 100 }); // Biscayne-facing west entrance of arena

    const places = [
      { id: "kaseya", kind: "landmark" as const, name: "Kaseya Center", tags: ["arena"], street: "Biscayne Blvd", location: kaseyaLoc, door: kaseyaDoor, salienceRank: 1 },
      // True facing west-side places across Biscayne Blvd from Kaseya Center's frontage
      { id: "facing-bistro", name: "Biscayne Bistro", tags: ["restaurant"], street: "Biscayne Blvd", location: unproject(plane, { x: -32, y: 95 }) },
      { id: "facing-hotel", name: "Gale Miami Hotel", tags: ["hotel"], street: "Biscayne Blvd", location: unproject(plane, { x: -35, y: 120 }) },
      // Far away non-facing salon 2 blocks north past crossing
      { id: "far-salon", name: "Far Salon", tags: ["beauty_salon"], street: "Biscayne Blvd", location: unproject(plane, { x: -35, y: 280 }) },
      // Waterfront marina across the bay barrier on the east side
      { id: "marina-east", name: "Island Marina", tags: ["marina"], location: unproject(plane, { x: 130, y: 100 }) },
    ];

    const graph = buildSceneGraph({
      observer: { location: kaseyaDoor },
      streets: [{ name: "Biscayne Blvd", runs: [biscayneNB, biscayneSB] }],
      crossings: [
        { id: "ne-6th", location: unproject(plane, { x: 0, y: 30 }), streets: ["Biscayne Blvd", "NE 6th St"] },
        { id: "ne-8th", location: unproject(plane, { x: 0, y: 190 }), streets: ["Biscayne Blvd", "NE 8th St"] },
      ],
      barriers: [bayBarrier],
      places,
    });

    const acrossKaseya = groundConstraints(
      graph,
      [
        { type: "rel", rel: "across", targetId: "kaseya", street: "Biscayne Blvd" },
        { type: "not", constraint: { type: "rel", rel: "separated_by_barrier", barrierKind: "water" } },
      ],
      { originId: "kaseya" },
    );

    expect(acrossKaseya.map((c) => c.nodeId)).toEqual(["facing-bistro", "facing-hotel"]);
    expect(acrossKaseya[0]!.matchedEdges[0]?.meta?.crossedDividedBand).toBe(true);

    // Direct barrier check flags the bay crossing to the east marina
    const bayCheck = separatedByBarrier(kaseyaLoc, places[4]!.location, [bayBarrier]);
    expect(bayCheck.separated).toBe(true);
    expect(bayCheck.crossed[0]?.kind).toBe("water");
  });
});
