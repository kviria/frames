import { createRequire } from "node:module";
import { describe, expect, it } from "vitest";

import {
  buildSceneGraph,
  composeWithVisibility,
  composeWithVisibilityPlanar,
  corridorFrame,
  createSceneGraph,
  createTangentPlane,
  distinguish,
  groundConstraints,
  inDirection,
  unproject,
  type BarrierFeature,
  type GeoPolyline,
  type SceneEdge,
  type SceneNode,
} from "../src/index.js";

describe("scene — multi-hop compositional constraint grounding", () => {
  it("grounds compound query 'cafe across from a park at the corner'", () => {
    const origin = { lat: 40.717, lng: -73.96 };
    const plane = createTangentPlane(origin);

    const wythe: GeoPolyline = [
      unproject(plane, { x: 0, y: -150 }),
      unproject(plane, { x: 0, y: 150 }),
    ];
    const grand: GeoPolyline = [
      unproject(plane, { x: -150, y: 0 }),
      unproject(plane, { x: 150, y: 0 }),
    ];

    const graph = buildSceneGraph({
      observer: { location: unproject(plane, { x: -18, y: -40 }), heading: 0, mode: "corridor" },
      streets: [
        { name: "Wythe Ave", runs: [wythe] },
        { name: "Grand St", runs: [grand] },
      ],
      crossings: [{ id: "grand-wythe", location: unproject(plane, { x: 0, y: 0 }), streets: ["Wythe Ave", "Grand St"] }],
      places: [
        // Corner cafe on east side of Wythe, across from park on west side
        { id: "corner-cafe", name: "Corner Roasters", tags: ["coffee_shop"], street: "Wythe Ave", location: unproject(plane, { x: 15, y: -14 }) },
        // Mid-block cafe across from park, NOT at corner
        { id: "midblock-cafe", name: "Midblock Espresso", tags: ["coffee_shop"], street: "Wythe Ave", location: unproject(plane, { x: 15, y: -65 }) },
        // Park on west side of Wythe
        { id: "wythe-park", kind: "landmark", name: "Wythe Pocket Park", tags: ["park"], street: "Wythe Ave", location: unproject(plane, { x: -18, y: -25 }) },
        // Corner cafe on west side (same side as park, NOT across from park)
        { id: "same-side-cafe", name: "West Corner Cafe", tags: ["coffee_shop"], street: "Wythe Ave", location: unproject(plane, { x: -15, y: 14 }) },
      ],
    });

    const results = groundConstraints(graph, [
      { type: "tag", tag: "coffee_shop" },
      { type: "rel", rel: "across", targetTag: "park" },
      { type: "rel", rel: "at_corner" },
    ]);

    expect(results.map((r) => r.nodeId)).toEqual(["corner-cafe"]);
  });

  it("handles negation constraints ('not across highway' and 'not across street') and visibility/barrier ranking", () => {
    const origin = { lat: 37.775, lng: -122.418 };
    const plane = createTangentPlane(origin);

    const highway: BarrierFeature = {
      id: "us101",
      kind: "highway",
      name: "US-101",
      geometry: [
        unproject(plane, { x: 40, y: -200 }),
        unproject(plane, { x: 40, y: 200 }),
      ],
    };
    const mainSt: GeoPolyline = [
      unproject(plane, { x: 0, y: -200 }),
      unproject(plane, { x: 0, y: 200 }),
    ];

    const graph = buildSceneGraph({
      observer: { location: unproject(plane, { x: -15, y: 0 }), heading: 0, mode: "corridor" },
      streets: [{ name: "Main St", runs: [mainSt] }],
      barriers: [highway],
      visibility: new Set(["cafe-vis"]),
      places: [
        { id: "cafe-behind-hwy", name: "Far Hwy Cafe", tags: ["coffee_shop"], location: unproject(plane, { x: 75, y: 50 }) },
        { id: "cafe-across", name: "Across Main Cafe", tags: ["coffee_shop"], street: "Main St", location: unproject(plane, { x: 18, y: 30 }) },
        { id: "cafe-vis", name: "Visible Same-Side Cafe", tags: ["coffee_shop"], street: "Main St", location: unproject(plane, { x: -18, y: 60 }) },
        { id: "cafe-near-occluded", name: "Closer Hidden Cafe", tags: ["coffee_shop"], street: "Main St", location: unproject(plane, { x: -18, y: 25 }) },
      ],
    });

    // Exclude barrier-separated highway places
    const noHighway = groundConstraints(graph, [
      { type: "tag", tag: "coffee_shop" },
      { type: "not", constraint: { type: "rel", rel: "separated_by_barrier", barrierKind: "highway" } },
    ]);
    // Visible ranks first even though slightly farther than closer occluded cafe
    expect(noHighway.map((r) => r.nodeId)).toEqual(["cafe-vis", "cafe-near-occluded", "cafe-across"]);

    // Exclude places across Main St from observer
    const sameSideOnly = groundConstraints(graph, [
      { type: "tag", tag: "coffee_shop" },
      { type: "not", constraint: { type: "rel", rel: "across", targetId: "observer", street: "Main St" } },
      { type: "not", constraint: { type: "rel", rel: "separated_by_barrier", barrierKind: "highway" } },
    ]);
    expect(sameSideOnly.map((r) => r.nodeId)).toEqual(["cafe-vis", "cafe-near-occluded"]);
  });

  it("enforces corridor-side exclusion for scene-graph 'right' queries and checks barriers on across pairs", () => {
    const origin = { lat: 25.7782, lng: -80.1886 };
    const plane = createTangentPlane(origin);
    const avenue: GeoPolyline = [
      unproject(plane, { x: 0, y: -200 }),
      unproject(plane, { x: 0, y: 200 }),
    ];
    const medianFence: BarrierFeature = {
      id: "rail-median",
      kind: "rail",
      geometry: [
        unproject(plane, { x: 2, y: -200 }),
        unproject(plane, { x: 2, y: 200 }),
      ],
    };

    // Observer is deep on the west side (-40, 0) facing North (0°):
    // (-10, +8) sits at +75° bearing from observer's body, yet still on the WEST (left) side of the street!
    const graph = buildSceneGraph({
      observer: { location: unproject(plane, { x: -40, y: 0 }), heading: 0, mode: "corridor" },
      streets: [{ name: "Main Ave", runs: [avenue] }],
      barriers: [medianFence],
      places: [
        { id: "west-inboard", name: "West Inboard Cafe", tags: ["coffee_shop"], street: "Main Ave", location: unproject(plane, { x: -10, y: 8 }) },
        { id: "east-across", name: "East Across Cafe", tags: ["coffee_shop"], street: "Main Ave", location: unproject(plane, { x: 20, y: 12 }) },
      ],
    });

    const onRight = groundConstraints(graph, [
      { type: "tag", tag: "coffee_shop" },
      { type: "sector", sector: "right" },
    ]);
    expect(onRight.map((r) => r.nodeId)).toEqual(["east-across"]);

    // Non-observer across pair also records barrier separation
    const separatedFromWest = groundConstraints(
      graph,
      [
        { type: "rel", rel: "across", targetId: "west-inboard" },
        { type: "rel", rel: "separated_by_barrier", targetId: "west-inboard", barrierKind: "rail" },
      ],
      { originId: "west-inboard" },
    );
    expect(separatedFromWest.map((r) => r.nodeId)).toEqual(["east-across"]);
  });
});

describe("scene — Graph-REG minimal distinguishing fact selection (distinguish)", () => {
  it("picks the lowest-cost distinguishing fact along the cost lattice for duplicate Starbucks", () => {
    const loc = { lat: 40.717, lng: -73.96 };
    const nodes: SceneNode[] = [
      { id: "observer", kind: "observer", location: loc, name: "Observer" },
      { id: "sbux-1", kind: "place", location: loc, name: "Starbucks", tags: ["coffee_shop"] },
      { id: "sbux-2", kind: "place", location: loc, name: "Starbucks", tags: ["coffee_shop"] },
      { id: "sbux-3", kind: "place", location: loc, name: "Starbucks", tags: ["coffee_shop"] },
      { id: "corner-gw", kind: "corner", location: loc, name: "Grand St & Wythe Ave" },
      { id: "kaseya", kind: "landmark", location: loc, name: "Kaseya Center", salienceRank: 1 },
      { id: "minor-shop", kind: "place", location: loc, name: "Dry Cleaner", salienceRank: 50 },
      { id: "hotel", kind: "place", location: loc, name: "The Elser Hotel", salienceRank: 5 },
      { id: "wythe", kind: "street", location: loc, name: "Wythe Ave" },
    ];

    const edges: SceneEdge[] = [
      // All three on Wythe Ave (cannot distinguish)
      { from: "sbux-1", to: "wythe", rel: "on_street" },
      { from: "sbux-2", to: "wythe", rel: "on_street" },
      { from: "sbux-3", to: "wythe", rel: "on_street" },
      // sbux-1 is at Grand & Wythe (cost 1) AND next to hotel (cost 3) AND ahead-right (cost 5)
      { from: "sbux-1", to: "corner-gw", rel: "at_corner" },
      { from: "sbux-1", to: "hotel", rel: "next_to" },
      { from: "observer", to: "sbux-1", rel: "in_sector", meta: { sector: "ahead-right", coarse: "ahead" } },
      // sbux-2 is across from BOTH Kaseya Center (salienceRank 1) and Dry Cleaner (salienceRank 50)
      { from: "sbux-2", to: "kaseya", rel: "across", meta: { street: "Wythe Ave" } },
      { from: "sbux-2", to: "minor-shop", rel: "across", meta: { street: "Wythe Ave" } },
      { from: "observer", to: "sbux-2", rel: "in_sector", meta: { sector: "ahead-left", coarse: "ahead" } },
      // sbux-3 is only distinguishable by sector
      { from: "observer", to: "sbux-3", rel: "in_sector", meta: { sector: "right", coarse: "right" } },
    ];

    const graph = createSceneGraph(nodes, edges);

    // sbux-1 prefers cost-1 `at_corner` alone (eliminates both distractors in 1 fact!)
    const r1 = distinguish(graph, "sbux-1", ["sbux-2", "sbux-3"]);
    expect(r1.unique).toBe(true);
    expect(r1.facts).toHaveLength(1);
    expect(r1.facts[0]!.rel).toBe("at_corner");
    expect(r1.facts[0]!.to).toBe("corner-gw");

    // sbux-2 prefers cost-2 `across` famous Kaseya Center (salienceRank 1 beats salienceRank 50)
    const r2 = distinguish(graph, "sbux-2", ["sbux-1", "sbux-3"]);
    expect(r2.unique).toBe(true);
    expect(r2.facts).toHaveLength(1);
    expect(r2.facts[0]!.rel).toBe("across");
    expect(r2.facts[0]!.to).toBe("kaseya");

    // sbux-3 falls back cleanly to cost-5 `in_sector`
    const r3 = distinguish(graph, "sbux-3", ["sbux-1", "sbux-2"]);
    expect(r3.unique).toBe(true);
    expect(r3.facts).toHaveLength(1);
    expect(r3.facts[0]!.rel).toBe("in_sector");
  });

  it("honestly reports unique: false when two targets are geometrically indistinguishable", () => {
    const loc = { lat: 40.717, lng: -73.96 };
    const graph = createSceneGraph(
      [
        { id: "observer", kind: "observer", location: loc },
        { id: "dup-a", kind: "place", location: loc, name: "Starbucks" },
        { id: "dup-b", kind: "place", location: loc, name: "Starbucks" },
        { id: "wythe", kind: "street", location: loc, name: "Wythe Ave" },
      ],
      [
        { from: "dup-a", to: "wythe", rel: "on_street" },
        { from: "dup-b", to: "wythe", rel: "on_street" },
        { from: "observer", to: "dup-a", rel: "in_sector", meta: { sector: "ahead", coarse: "ahead" } },
        { from: "observer", to: "dup-b", rel: "in_sector", meta: { sector: "ahead", coarse: "ahead" } },
      ],
    );

    const res = distinguish(graph, "dup-a", ["dup-b"]);
    expect(res.unique).toBe(false);
    expect(res.facts).toEqual([]);
  });
});

describe("composeWithVisibility & dual ESM/CJS bundle parity", () => {
  it("composes planar targets with visibility and rejects invalid headings", () => {
    const targets = [
      { id: "near-direct", point: { x: 20, y: 40 } },
      { id: "skyline-tower", point: { x: 15, y: 20 } },
      { id: "occluded", point: { x: 10, y: 30 } },
    ];
    const vis = (id: string) =>
      id === "near-direct"
        ? "directly_visible"
        : id === "skyline-tower"
          ? "visible_above_skyline"
          : "occluded";

    const both = composeWithVisibilityPlanar(
      targets,
      { observer: { x: 0, y: 0 }, headingDeg: 0, options: { mode: "corridor" } },
      vis,
      { direction: "right" },
    );
    expect(both.kind).toBe("ok");
    if (both.kind === "ok") {
      expect(both.value.map((x) => x.id)).toEqual(["near-direct", "skyline-tower"]);
    }

    const directOnly = composeWithVisibilityPlanar(
      targets,
      { observer: { x: 0, y: 0 }, headingDeg: 0, options: { mode: "corridor" } },
      vis,
      { direction: "right", includeAboveSkyline: false },
    );
    expect(directOnly.kind).toBe("ok");
    if (directOnly.kind === "ok") {
      expect(directOnly.value.map((x) => x.id)).toEqual(["near-direct"]);
    }

    expect(
      composeWithVisibility(
        [],
        { observer: { lat: 0, lng: 0 }, headingDeg: -5 },
        new Set(),
      ),
    ).toEqual({ kind: "ill_posed", reason: "invalid_heading" });
  });

  it("executes README Quick Start examples cleanly", () => {
    const observer = { lat: 25.7782, lng: -80.1888 };
    const biscayneRuns: readonly GeoPolyline[] = [
      [
        { lat: 25.7755, lng: -80.1885 },
        { lat: 25.7815, lng: -80.1885 },
      ],
      [
        { lat: 25.7815, lng: -80.1887 },
        { lat: 25.7755, lng: -80.1887 },
      ],
    ];
    const frame = corridorFrame(observer, biscayneRuns);
    expect(frame.kind).toBe("ok");
    if (frame.kind === "ok") {
      const target = { lat: 25.7788, lng: -80.1882 };
      expect(frame.value.classify(target)).toMatchObject({
        kind: "ok",
        value: { side: "across", crossedDividedBand: true },
      });
      expect(
        inDirection(observer, 0, target, "right", {
          mode: "corridor",
          corridorFrame: frame.value,
        }),
      ).toEqual({ kind: "ok", value: true });
    }

    const graph = buildSceneGraph({
      observer: { location: { lat: 40.7166, lng: -73.9602 }, heading: 0, mode: "corridor" },
      streets: [
        {
          name: "Wythe Ave",
          runs: [
            [
              { lat: 40.7155, lng: -73.96 },
              { lat: 40.7185, lng: -73.96 },
            ],
          ],
        },
      ],
      crossings: [
        {
          id: "grand-wythe",
          location: { lat: 40.717, lng: -73.96 },
          streets: ["Wythe Ave", "Grand St"],
        },
      ],
      places: [
        {
          id: "cafe-corner",
          name: "Starbucks",
          tags: ["coffee_shop"],
          street: "Wythe Ave",
          location: { lat: 40.7169, lng: -73.9598 },
        },
        {
          id: "cafe-midblock",
          name: "Starbucks",
          tags: ["coffee_shop"],
          street: "Wythe Ave",
          location: { lat: 40.7163, lng: -73.9598 },
        },
        {
          id: "pocket-park",
          kind: "landmark",
          name: "Wythe Park",
          tags: ["park"],
          street: "Wythe Ave",
          location: { lat: 40.7168, lng: -73.9602 },
        },
      ],
    });
    const matches = groundConstraints(graph, [
      { type: "tag", tag: "coffee_shop" },
      { type: "rel", rel: "across", targetTag: "park" },
      { type: "rel", rel: "at_corner" },
    ]);
    expect(matches.map((m) => m.nodeId)).toEqual(["cafe-corner"]);
    const ref = distinguish(graph, "cafe-corner", ["cafe-midblock"]);
    expect(ref.unique).toBe(true);
    expect(ref.facts[0]?.rel).toBe("at_corner");
  });

  it("ships identical public API symbols across built ESM and CJS bundles", async () => {
    const esmUrl = new URL("../dist/esm/index.js", import.meta.url).href;
    const esm = (await import(esmUrl)) as Record<string, unknown>;
    const require = createRequire(import.meta.url);
    const cjs = require("../dist/cjs/index.js") as Record<string, unknown>;

    const esmKeys = Object.keys(esm).sort();
    const cjsKeys = Object.keys(cjs).sort();
    expect(cjsKeys).toEqual(esmKeys);
    expect(esm["MAX_CENTERLINE_OFFSET_M"]).toBe(80);
    expect(cjs["MAX_CENTERLINE_OFFSET_M"]).toBe(80);
    expect(typeof esm["buildSceneGraph"]).toBe("function");
    expect(typeof cjs["buildSceneGraph"]).toBe("function");
  });
});
