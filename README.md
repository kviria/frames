# @kviria/frames

Zero-dependency qualitative spatial reference frames, divided-carriageway street-side geometry, Freksa/Frank directional cones, RCC-8 barrier separation, and Spatial Scene Graph / Graph-REG algebra in TypeScript.

Runs identically in Node.js, browsers, Bun, Deno, and edge runtimes. Turns raw coordinates, headings, street centerlines, intersections, and physical barriers into truthful qualitative spatial relations (`across`, `same_side`, `next_to`, `at_corner`, `ahead`/`left`/`right`/`behind`, `separated_by_barrier`, multi-hop scene grounding, minimal distinguishing descriptions, and honest `ambiguous`/`ill_posed`/`no_basis` refusals).

## Features

- **Zero runtime dependencies** — pure standard ES2022 TypeScript with strict typing (`ESM` + `CJS` + `.d.ts` + source maps).
- **4-way epistemic truthfulness (`EpistemicResult<T>`)** — cleanly separates grounded answers (`ok`), proximity/boundary uncertainty (`ambiguous`), geometric impossibility (`ill_posed`: `on_line`, `in_median`, `street_on_both_sides`, `vertex_disagreement`, `invalid_heading`), and missing/distant geometry (`no_basis`).
- **Dual WGS-84 & planar Cartesian API** — every geometric primitive works on `{ lat, lng }` geographic coordinates (via local equirectangular tangent-plane projection) as well as metric `{ x, y }` coordinates for robotics, indoor mapping, and simulation.
- **Divided-carriageway corridor bands** — unifies parallel same-name carriageways (`<= 40 m` apart) regardless of polyline digitization direction, handling deep setbacks and flagging median islands (`ill_posed: "in_median"`).
- **Freksa Double-Cross & Frank directional cones** — explicit `stationary` (non-overlapping open cones with configurable boundary tolerance `ε`) and `corridor` (`(0°, +110°]` street-aligned) modes that never return behind-observer targets for `"on my right"` or `"on my left"`.
- **ISO 19148 linear referencing & NYC 12-10 corners** — run-scoped linear measures with deliberate endpoint extrapolation, deterministic ID-seeded junction clustering, T-junction arm checks, and Levinson's intrinsic doorway frame.
- **RCC-8 topological barrier separation** — symmetric segment-vs-barrier intersection across highways, water, rail, medians, and fences with `2 m` endpoint trimming.
- **Spatial Scene Graph & Graph-REG (`< 1 ms` p50)** — compositional multi-hop constraint grounding (`"cafe across from a park at the corner"`, negation `"not across highway"`) and greedy minimal-cost distinguishing reference selection (`distinguish`), plus a dependency-free visibility composition hook (`composeWithVisibility`).

## Architecture

```text
  Inputs (WGS-84 { lat, lng } or Planar { x, y })
  ┌────────────────────────────────────────────────────────────────────────────┐
  │  • Observer (location, heading)   • Street centerlines & crossings         │
  │  • Places, doors, landmarks       • Linear/polygon barriers & visibility   │
  └─────────────────────────────────────┬──────────────────────────────────────┘
                                        │
                                        v
  ┌────────────────────────────────────────────────────────────────────────────┐
  │  Qualitative Spatial Primitives (4-Way Epistemic Union)                    │
  │  • plane.ts      Tangent-plane projection, distances, bearings, compass8   │
  │  • linear.ts     ISO 19148 locateOnRun, blockBounds, blockEnds             │
  │  • side.ts       JTS Orientation.index + divided-carriageway bands         │
  │  • egocentric.ts Freksa/Frank cones (stationary vs street-aligned corridor)│
  │  • corner.ts     Seeded junction clusters, NYC 12-10 corners, doorway side │
  │  • barrier.ts    Symmetric RCC-8 barrier intersection with 2 m trim        │
  └──────────────────────────┬─────────────────────────────┬───────────────────┘
                             │                             │
                             v                             v
  ┌─────────────────────────────────────────┐ ┌────────────────────────────────┐
  │ Spatial Scene Graph (scene.ts)          │ │ Visibility Bridge (index.ts)   │
  ├─────────────────────────────────────────┤ ├────────────────────────────────┤
  │ • buildSceneGraph() / createSceneGraph()│ │ • composeWithVisibility()      │
  │ • groundConstraints() (multi-hop + not) │ │ • Zero-dep hook for 2D/2.5D    │
  │ • distinguish() (Graph-REG cost lattice)│ │   visibility engines           │
  └─────────────────────────────────────────┘ └────────────────────────────────┘
```

## Installation

```bash
npm install @kviria/frames
```

## Quick Start

### 1. Divided-Carriageway Corridor Framing & Egocentric Cones

```ts
import { corridorFrame, inDirection } from "@kviria/frames";

const observer = { lat: 25.7782, lng: -80.1888 };
const biscayneRuns = [
  // Northbound carriageway (south -> north)
  [
    { lat: 25.7755, lng: -80.1885 },
    { lat: 25.7815, lng: -80.1885 },
  ],
  // Southbound carriageway (digitized north -> south, aligned automatically)
  [
    { lat: 25.7815, lng: -80.1887 },
    { lat: 25.7755, lng: -80.1887 },
  ],
];

const frame = corridorFrame(observer, biscayneRuns);
if (frame.kind === "ok") {
  const target = { lat: 25.7788, lng: -80.1882 };
  const across = frame.value.classify(target);
  const onRight = inDirection(observer, 0, target, "right", {
    mode: "corridor",
    corridorFrame: frame.value,
  });
  console.log({ across, onRight });
}
```

### 2. Spatial Scene Graph Grounding & Minimal Graph-REG

```ts
import { buildSceneGraph, distinguish, groundConstraints } from "@kviria/frames";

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

// Multi-hop compositional grounding: "coffee shop across from a park at the corner"
const matches = groundConstraints(graph, [
  { type: "tag", tag: "coffee_shop" },
  { type: "rel", rel: "across", targetTag: "park" },
  { type: "rel", rel: "at_corner" },
]);

// Minimal distinguishing relational facts between duplicate names
const ref = distinguish(graph, "cafe-corner", ["cafe-midblock"]);
console.log({ matches, ref });
```

### 3. Composing Directional Framing with External Visibility Engines

```ts
import { composeWithVisibility } from "@kviria/frames";

const visibleAhead = composeWithVisibility(
  landmarks,
  { observer, headingDeg: 0, options: { mode: "corridor" } },
  (id) => visibilityById.get(id) ?? "occluded",
  { direction: "ahead" },
);
```

## Performance

Measured on Node.js 24 (`Intel Core i5-7300HQ @ 2.50 GHz`) via `npm run bench`:

| Scenario | Scene Build p50 | Ground + Graph-REG p50 | Total p50 |
|---|---:|---:|---:|
| Local urban scene (`100` places, `20` streets, `15` barriers) | `0.74 ms` | `0.07 ms` | `0.81 ms` |
| Dense urban core (`250` places, `30` streets, `25` barriers) | `2.12 ms` | `0.10 ms` | `2.20 ms` |

## Specification

Full mathematical definitions, epistemic refusal contracts, calibrated constants, and Graph-REG cost lattice details are documented in [SPEC.md](./SPEC.md).

## License

MIT
