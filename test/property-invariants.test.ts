import { describe, expect, it } from "vitest";

import {
  classifyEgocentricPlanar,
  corridorFrame,
  corridorFramePlanar,
  createTangentPlane,
  intrinsicDoorSidePlanar,
  separatedByBarrier,
  separatedByBarrierPlanar,
  unproject,
  wrapDeg360,
  type BarrierFeature,
  type PlanarBarrierFeature,
  type PlanarPoint,
  type PlanarPolyline,
} from "../src/index.js";

function seededRng(seed: number): () => number {
  let state = seed >>> 0;
  return () => {
    state = (Math.imul(state, 1664525) + 1013904223) >>> 0;
    return state / 0x100000000;
  };
}

function rotateCW(pt: PlanarPoint, deg: number): PlanarPoint {
  const rad = (deg * Math.PI) / 180;
  const c = Math.cos(rad);
  const s = Math.sin(rad);
  // Clockwise rotation in (+x East, +y North): x' = x*cos + y*sin, y' = -x*sin + y*cos
  return {
    x: pt.x * c + pt.y * s,
    y: -pt.x * s + pt.y * c,
  };
}

describe("property invariants", () => {
  it("rotational invariance: rotating heading and target by +Δ preserves sector8 and coarse", () => {
    const rand = seededRng(20261216);
    const deltas = [15, 37, 90, 143, 180, 227, 311];

    for (let i = 0; i < 120; i += 1) {
      const heading = rand() * 360;
      const dist = 15 + rand() * 300;
      const azDeg = rand() * 360;
      const target = rotateCW({ x: 0, y: dist }, azDeg);

      const base = classifyEgocentricPlanar({ x: 0, y: 0 }, heading, target, {
        boundaryToleranceDeg: 5,
      });
      // Skip points landing within 0.01° of a dead-zone boundary where FP rounding could straddle.
      const absRel =
        base.kind === "ok"
          ? Math.abs(base.value.relativeAngleDeg)
          : Math.abs(((azDeg - heading + 540) % 360) - 180);
      if (
        Math.abs(absRel - 40) < 0.01 ||
        Math.abs(absRel - 50) < 0.01 ||
        Math.abs(absRel - 130) < 0.01 ||
        Math.abs(absRel - 140) < 0.01 ||
        Math.abs((absRel + 22.5) % 45) < 0.01
      ) {
        continue;
      }

      for (const delta of deltas) {
        const rotatedHeading = wrapDeg360(heading + delta);
        const rotatedTarget = rotateCW(target, delta);
        const next = classifyEgocentricPlanar({ x: 0, y: 0 }, rotatedHeading, rotatedTarget, {
          boundaryToleranceDeg: 5,
        });
        expect(next.kind).toBe(base.kind);
        if (base.kind === "ok" && next.kind === "ok") {
          expect(next.value.sector8).toBe(base.value.sector8);
          expect(next.value.coarse).toBe(base.value.coarse);
        } else if (base.kind === "ambiguous" && next.kind === "ambiguous") {
          expect(next.reason).toBe(base.reason);
        }
      }
    }
  });

  it("antipodal symmetry: isAcross(a, b) === isAcross(b, a) on single and divided boulevards", () => {
    const rand = seededRng(7711);
    const singleRun: PlanarPolyline = [
      { x: -150, y: -50 },
      { x: 0, y: 0 },
      { x: 150, y: 40 },
    ];
    const dividedRuns: readonly PlanarPolyline[] = [
      [
        { x: -150, y: -10 },
        { x: 150, y: -10 },
      ],
      [
        { x: 150, y: 12 },
        { x: -150, y: 12 },
      ],
    ];

    for (const runs of [[singleRun], dividedRuns]) {
      for (let i = 0; i < 80; i += 1) {
        const a: PlanarPoint = { x: (rand() - 0.5) * 160, y: (rand() - 0.5) * 110 };
        const b: PlanarPoint = { x: (rand() - 0.5) * 160, y: (rand() - 0.5) * 110 };
        const fa = corridorFramePlanar(a, runs);
        const fb = corridorFramePlanar(b, runs);
        if (fa.kind !== "ok" || fb.kind !== "ok") continue;
        const ab = fa.value.classifyPlanar(b);
        const ba = fb.value.classifyPlanar(a);
        if (ab.kind !== "ok" || ba.kind !== "ok") continue;
        expect(ab.value.side).toBe(ba.value.side);
        expect(ab.value.crossedDividedBand).toBe(ba.value.crossedDividedBand);
      }
    }
  });

  it("corridor-band reversal invariance: reversing either or both carriageways preserves all side classifications", () => {
    const straightA: PlanarPolyline = [
      { x: -10, y: -200 },
      { x: -10, y: 200 },
    ];
    const straightB: PlanarPolyline = [
      { x: 12, y: -200 },
      { x: 12, y: 200 },
    ];
    // Curved divided boulevard (two concentric arcs 18 m apart)
    const arcA: PlanarPoint[] = [];
    const arcB: PlanarPoint[] = [];
    for (let deg = -30; deg <= 30; deg += 5) {
      const r = (deg * Math.PI) / 180;
      arcA.push({ x: 200 * Math.cos(r) - 200, y: 200 * Math.sin(r) });
      arcB.push({ x: 218 * Math.cos(r) - 200, y: 218 * Math.sin(r) });
    }

    const scenarios: Array<{ origin: PlanarPoint; a: PlanarPolyline; b: PlanarPolyline; probes: PlanarPoint[] }> = [
      {
        origin: { x: -30, y: 0 },
        a: straightA,
        b: straightB,
        probes: [
          { x: -45, y: 50 },
          { x: 35, y: 40 },
          { x: 1, y: 0 }, // median
          { x: -10, y: 20 }, // on_line
          { x: 12, y: -15 }, // on_line
          { x: 80, y: 10 }, // deep setback on far side
        ],
      },
      {
        origin: { x: -20, y: 0 },
        a: arcA,
        b: arcB,
        probes: [
          { x: -30, y: 25 },
          { x: 40, y: 20 },
          { x: 9, y: 0 }, // median
          { x: 35, y: -25 },
        ],
      },
    ];

    for (const s of scenarios) {
      const combos: Array<[PlanarPolyline, PlanarPolyline]> = [
        [s.a, s.b],
        [s.a, [...s.b].reverse()],
        [[...s.a].reverse(), s.b],
        [[...s.a].reverse(), [...s.b].reverse()],
      ];
      const frames = combos.map(([r1, r2]) => corridorFramePlanar(s.origin, [r1, r2]));
      for (const f of frames) {
        expect(f.kind).toBe("ok");
      }
      const baseFrame = frames[0]!;
      if (baseFrame.kind !== "ok") continue;

      for (const probe of s.probes) {
        const expected = baseFrame.value.classifyPlanar(probe);
        for (let k = 1; k < frames.length; k += 1) {
          const fk = frames[k]!;
          if (fk.kind !== "ok") continue;
          const actual = fk.value.classifyPlanar(probe);
          expect(actual.kind).toBe(expected.kind);
          if (expected.kind === "ok" && actual.kind === "ok") {
            expect(actual.value.side).toBe(expected.value.side);
            expect(actual.value.crossedDividedBand).toBe(expected.value.crossedDividedBand);
          } else if (expected.kind !== "ok" && actual.kind !== "ok") {
            expect(actual.reason).toBe(expected.reason);
          }
        }
      }
    }

    // Also verify WGS-84 reversal invariance
    const plane = createTangentPlane({ lat: 25.7672, lng: -80.1936 });
    const geoA = straightA.map((p) => unproject(plane, p));
    const geoB = straightB.map((p) => unproject(plane, p));
    const geoOrigin = unproject(plane, { x: -30, y: 0 });
    const f1 = corridorFrame(geoOrigin, [geoA, geoB]);
    const f2 = corridorFrame(geoOrigin, [geoA, [...geoB].reverse()]);
    expect(f1.kind).toBe("ok");
    expect(f2.kind).toBe("ok");
    if (f1.kind === "ok" && f2.kind === "ok") {
      const target = unproject(plane, { x: 40, y: 20 });
      const c1 = f1.value.classify(target);
      const c2 = f2.value.classify(target);
      expect(c1.kind).toBe("ok");
      expect(c2.kind).toBe("ok");
      if (c1.kind === "ok" && c2.kind === "ok") {
        expect(c1.value.side).toBe(c2.value.side);
        expect(c1.value.crossedDividedBand).toBe(c2.value.crossedDividedBand);
      }
    }
  });

  it("barrier symmetry: separatedByBarrier(a, b) equals separatedByBarrier(b, a) in planar and WGS-84", () => {
    const rand = seededRng(9001);
    const planarBarriers: PlanarBarrierFeature[] = [
      { id: "hwy", kind: "highway", geometry: [{ x: 0, y: -120 }, { x: 10, y: 120 }] },
      { id: "rail", kind: "rail", geometry: [{ x: -120, y: 20 }, { x: 120, y: -15 }] },
      {
        id: "water",
        kind: "water",
        isPolygon: true,
        geometry: [
          { x: 40, y: 30 },
          { x: 90, y: 30 },
          { x: 90, y: 80 },
          { x: 40, y: 80 },
        ],
      },
    ];

    const plane = createTangentPlane({ lat: 25.7743, lng: -80.1886 });
    const geoBarriers: BarrierFeature[] = planarBarriers.map((b) => ({
      id: b.id,
      kind: b.kind,
      ...(b.isPolygon !== undefined ? { isPolygon: b.isPolygon } : {}),
      geometry: b.geometry.map((pt) => unproject(plane, pt)),
    }));

    for (let i = 0; i < 100; i += 1) {
      const a: PlanarPoint = { x: (rand() - 0.5) * 200, y: (rand() - 0.5) * 200 };
      const b: PlanarPoint = { x: (rand() - 0.5) * 200, y: (rand() - 0.5) * 200 };
      const pAB = separatedByBarrierPlanar(a, b, planarBarriers);
      const pBA = separatedByBarrierPlanar(b, a, planarBarriers);
      expect(pAB).toEqual(pBA);

      const gA = unproject(plane, a);
      const gB = unproject(plane, b);
      const gAB = separatedByBarrier(gA, gB, geoBarriers);
      const gBA = separatedByBarrier(gB, gA, geoBarriers);
      expect(gAB).toEqual(gBA);
    }
  });

  it("intrinsic door side is invariant to street polyline digitization reversal", () => {
    const rand = seededRng(31415);
    const run: PlanarPolyline = [
      { x: -100, y: 0 },
      { x: 100, y: 0 },
    ];
    const revRun = [...run].reverse();
    const door = { x: 10, y: 14 };

    for (let i = 0; i < 60; i += 1) {
      const target = { x: (rand() - 0.5) * 120, y: (rand() - 0.5) * 100 };
      expect(intrinsicDoorSidePlanar(door, run, target)).toEqual(
        intrinsicDoorSidePlanar(door, revRun, target),
      );
    }
  });
});
