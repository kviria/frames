import { cpus, platform, arch } from "node:os";
import {
  buildSceneGraph,
  createTangentPlane,
  distinguish,
  groundConstraints,
  unproject,
} from "../dist/esm/index.js";

function seededRng(seed) {
  let state = seed >>> 0;
  return () => {
    state = (Math.imul(state, 1664525) + 1013904223) >>> 0;
    return state / 0x100000000;
  };
}

function stats(samples) {
  const sorted = [...samples].sort((a, b) => a - b);
  return {
    min: sorted[0],
    p50: sorted[Math.floor(sorted.length * 0.5)],
    p95: sorted[Math.floor(sorted.length * 0.95)],
  };
}

function makeUrbanScene(seed, numPlaces, numStreets, numBarriers) {
  const rand = seededRng(seed);
  const origin = { lat: 25.7743, lng: -80.1886 };
  const plane = createTangentPlane(origin);

  const halfStreets = Math.floor(numStreets / 2);
  const streets = [];
  const crossings = [];

  // North-South avenues (every 80 m; first two are divided dual-carriageway boulevards)
  const nsX = [];
  for (let i = 0; i < halfStreets; i += 1) {
    const x = (i - Math.floor(halfStreets / 2)) * 80;
    nsX.push(x);
    const name = `Ave ${i + 1}`;
    if (i < 2) {
      streets.push({
        name,
        runs: [
          [unproject(plane, { x: x - 9, y: -400 }), unproject(plane, { x: x - 9, y: 400 })],
          [unproject(plane, { x: x + 9, y: 400 }), unproject(plane, { x: x + 9, y: -400 })],
        ],
      });
    } else {
      streets.push({
        name,
        runs: [[unproject(plane, { x, y: -400 }), unproject(plane, { x, y: 400 })]],
      });
    }
  }

  // East-West cross streets (every 80 m)
  const ewY = [];
  for (let j = 0; j < numStreets - halfStreets; j += 1) {
    const y = (j - Math.floor((numStreets - halfStreets) / 2)) * 80;
    ewY.push(y);
    const name = `St ${j + 1}`;
    streets.push({
      name,
      runs: [[unproject(plane, { x: -400, y }), unproject(plane, { x: 400, y })]],
    });
  }

  // Grid intersections near core
  let cid = 0;
  for (let i = 0; i < nsX.length; i += 1) {
    for (let j = 0; j < ewY.length; j += 1) {
      if (Math.hypot(nsX[i], ewY[j]) > 260) continue;
      crossings.push({
        id: `c-${String(cid++).padStart(3, "0")}`,
        location: unproject(plane, { x: nsX[i], y: ewY[j] }),
        streets: [`Ave ${i + 1}`, `St ${j + 1}`],
      });
    }
  }

  // Barriers (highways, rail, water)
  const barrierKinds = ["highway", "water", "rail", "median", "fence"];
  const barriers = [];
  for (let b = 0; b < numBarriers; b += 1) {
    const angle = (b / numBarriers) * Math.PI;
    const offset = 120 + (b % 4) * 55;
    const cx = Math.cos(angle) * offset;
    const cy = Math.sin(angle) * offset;
    const dx = -Math.sin(angle) * 200;
    const dy = Math.cos(angle) * 200;
    barriers.push({
      id: `bar-${b}`,
      kind: barrierKinds[b % barrierKinds.length],
      name: `Barrier ${b}`,
      geometry: [
        unproject(plane, { x: cx - dx, y: cy - dy }),
        unproject(plane, { x: cx + dx, y: cy + dy }),
      ],
    });
  }

  // Places distributed along streets
  const tagPool = ["coffee_shop", "park", "restaurant", "bank", "hotel", "pharmacy"];
  const places = [];
  const visibleIds = new Set();
  for (let p = 0; p < numPlaces; p += 1) {
    const useNS = p % 2 === 0;
    let x;
    let y;
    let street;
    if (useNS) {
      const idx = p % nsX.length;
      const side = p % 4 < 2 ? -1 : 1;
      x = nsX[idx] + side * (16 + rand() * 14);
      y = (rand() - 0.5) * 440;
      street = `Ave ${idx + 1}`;
    } else {
      const idx = p % ewY.length;
      const side = p % 4 < 2 ? -1 : 1;
      x = (rand() - 0.5) * 440;
      y = ewY[idx] + side * (14 + rand() * 14);
      street = `St ${idx + 1}`;
    }
    const id = `p-${p}`;
    const tag = tagPool[p % tagPool.length];
    if (p % 3 === 0) visibleIds.add(id);
    places.push({
      id,
      kind: tag === "park" ? "landmark" : "place",
      name: p < 8 ? "Starbucks" : `Place ${p}`,
      tags: [tag],
      street,
      location: unproject(plane, { x, y }),
      salienceRank: tag === "park" ? 2 : 20 + (p % 10),
    });
  }

  return {
    observer: {
      location: unproject(plane, { x: nsX[0] - 16, y: 0 }),
      heading: 0,
      mode: "corridor",
    },
    places,
    streets,
    crossings,
    barriers,
    visibility: visibleIds,
  };
}

const scenarios = [
  { label: "Local urban scene (100 places, 20 streets, 15 barriers)", places: 100, streets: 20, barriers: 15, iters: 150 },
  { label: "Dense urban core  (250 places, 30 streets, 25 barriers)", places: 250, streets: 30, barriers: 25, iters: 80 },
];

console.log(
  `@kviria/frames benchmark — Node ${process.version} (${platform()} ${arch()}, ${cpus()[0]?.model ?? "unknown CPU"})\n`,
);
console.log(
  `${"Scenario".padEnd(58)} | ${"Build p50".padStart(10)} | ${"Ground+REG".padStart(10)} | ${"Total p50".padStart(10)} | ${"Total p95".padStart(10)}`,
);
console.log("-".repeat(110));

for (const s of scenarios) {
  const scene = makeUrbanScene(4242 + s.places, s.places, s.streets, s.barriers);
  const constraints = [
    { type: "tag", tag: "coffee_shop" },
    { type: "sector", sector: "right" },
    { type: "not", constraint: { type: "rel", rel: "separated_by_barrier", barrierKind: "highway" } },
  ];
  const distractors = ["p-1", "p-2", "p-3", "p-4", "p-5", "p-6", "p-7"];

  // Warm up JIT
  for (let w = 0; w < 20; w += 1) {
    const g = buildSceneGraph(scene);
    groundConstraints(g, constraints, { limit: 5 });
    distinguish(g, "p-0", distractors);
  }

  const buildSamples = [];
  const querySamples = [];
  const totalSamples = [];

  for (let i = 0; i < s.iters; i += 1) {
    const t0 = performance.now();
    const g = buildSceneGraph(scene);
    const t1 = performance.now();
    groundConstraints(g, constraints, { limit: 5 });
    distinguish(g, "p-0", distractors);
    const t2 = performance.now();
    buildSamples.push(t1 - t0);
    querySamples.push(t2 - t1);
    totalSamples.push(t2 - t0);
  }

  const b = stats(buildSamples);
  const q = stats(querySamples);
  const tot = stats(totalSamples);

  console.log(
    `${s.label.padEnd(58)} | ${(b.p50.toFixed(3) + " ms").padStart(10)} | ${(q.p50.toFixed(3) + " ms").padStart(10)} | ${(tot.p50.toFixed(3) + " ms").padStart(10)} | ${(tot.p95.toFixed(3) + " ms").padStart(10)}`,
  );
}
