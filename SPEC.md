# `@kviria/frames` Formal Specification (v0.1)

Status: **v0.1.0**  
Scope: Qualitative spatial reference frames, linear referencing, divided-carriageway street-side algebra, topological barrier separation, Spatial Scene Graph grounding, and minimal Graph-Based Referring Expression Generation (Graph-REG).

---

## 1. Design Principles

1. **First-Class Reference Frame Separation (Levinson 2003):** Relative (egocentric), intrinsic (facade/doorway), and absolute/corridor frames are distinct mathematical types. Raw polyline digitization signs never leak to callers as `"left"` or `"right"`.
2. **4-Way Epistemic Truthfulness:** Every spatial decision distinguishes four mutually exclusive outcomes via `EpistemicResult<T>`:
   - `ok` — grounded geometric answer.
   - `ambiguous` (`too_close`, `cone_boundary`, `tie`) — valid question inside a noise or angular tolerance dead-zone.
   - `ill_posed` (`on_line`, `in_median`, `street_on_both_sides`, `vertex_disagreement`, `invalid_heading`) — geometry positively proves the question has no well-defined answer at this position. Callers MUST NOT override `ill_posed` with non-geometric heuristics.
   - `no_basis` (`no_geometry`, `out_of_reach`, `no_crossings`, `no_corridor`) — required geometry is missing or beyond reach.
3. **Dual Coordinate Support:** Every geometric primitive ships in both WGS-84 `{ lat, lng }` and local Cartesian planar `{ x, y }` meters, with zero runtime dependencies.
4. **Invariance & Determinism:** All algorithms are pure, deterministic, and satisfy rotational invariance, antipodal symmetry, corridor-band reversal invariance, and barrier symmetry.

---

## 2. Calibrated Default Constants

| Constant | Default | Role |
|---|---:|---|
| `EARTH_RADIUS_M` | `6_371_000` m | Mean spherical Earth radius for great-circle haversine distances |
| `METERS_PER_DEG_LAT` | `111_320` m | Local equirectangular tangent-plane degree scale |
| `MAX_CENTERLINE_OFFSET_M` | `80` m | Maximum perpendicular offset from a street centerline to assign a side |
| `ON_LINE_TOLERANCE_M` | `1.5` m | Minimum clearance from a centerline below which side is `ill_posed: "on_line"` |
| `DIVIDED_CARRIAGEWAY_MAX_SEP_M` | `40` m | Maximum lateral separation to unify parallel same-name runs into one corridor band |
| `SEGMENT_TIE_M` | `0.75` m | Distance tie tolerance for adjoining-segment `vertex_disagreement` detection |
| `OPPOSITE_CORRIDOR_M` | `25` m | Opposite-direction segment margin for `street_on_both_sides` |
| `RELATIVE_MIN_M` | `10` m | Minimum distance guard returning `ambiguous: "too_close"` for egocentric queries |
| `DEFAULT_BOUNDARY_TOLERANCE_DEG` | `5` deg | Frank cone boundary dead-zone (`ε`); `0` enables tie-breaking |
| `CORRIDOR_RIGHT_MAX_DEG` | `110` deg | Upper angular ceiling for corridor-mode `"right"` / `"left"` |
| `JUNCTION_MERGE_RADIUS_M` | `45` m | Deterministic ID-seeded crossing cluster radius |
| `CORNER_RADIUS_M` | `30` m | Direct distance threshold around a junction for corner classification |
| `CORNER_ZONE_M` | `30.48` m | NYC Zoning Resolution 12-10 (`100 ft`) first-door corner zone along a street |
| `FRONTAGE_M` | `12` m | Building bounding-box distance to centerline qualifying frontage |
| `COLOCATED_DOORS_M` | `1` m | Along-street threshold grouping co-located doors into one row position |
| `BARRIER_ENDPOINT_MARGIN_M` | `2` m | Segment endpoint trim preventing edge-adjacent points from self-intersecting barriers |

---

## 3. Tangent Plane & Angular Conventions (`plane.ts`)

Given origin $O = (\phi_0, \lambda_0)$ with $|\phi_0| \le 89.9^\circ$, the local equirectangular tangent plane maps any $P = (\phi, \lambda)$ to metric Cartesian coordinates (`+x` East, `+y` North):

$$x = (\lambda - \lambda_0) \cdot M_{\text{lat}} \cdot \cos(\phi_0), \qquad y = (\phi - \phi_0) \cdot M_{\text{lat}}$$

where $M_{\text{lat}} = 111{,}320\text{ m/deg}$.

- **Heading (`normalizeHeading`):** Clockwise from true North in $[0^\circ, 360^\circ]$; $360^\circ \mapsto 0^\circ$; non-finite or out-of-range values return `null`.
- **Bearing (`bearingDeg` / `planarBearingDeg`):** Clockwise azimuth from North (`+y`) in $[0^\circ, 360^\circ)$.
- **Signed Relative Angle (`relativeAngleDeg`):** $\theta \in (-180^\circ, +180^\circ]$, positive clockwise (right), negative counter-clockwise (left), $+180^\circ$ directly behind.
- **Compass (`compass8`):** Eight $45^\circ$ sectors centered on multiples of $45^\circ$ starting at `north` ($[-22.5^\circ, +22.5^\circ)$).

---

## 4. ISO 19148 Linear Referencing (`linear.ts`)

Given a polyline $R = (v_0, \dots, v_n)$ with segment lengths $\ell_i = \|v_{i+1} - v_i\|$:

1. For each non-degenerate segment $i$, compute projected parameter $u_i = \frac{(P - v_i)\cdot(v_{i+1} - v_i)}{\ell_i^2}$, clamped parameter $c_i = \operatorname{clamp}(u_i, 0, 1)$, and clamped foot $F_i = v_i + c_i (v_{i+1} - v_i)$.
2. Pick the segment $i^*$ minimizing Euclidean distance $d = \|P - F_i\|$.
3. Let $i_{\text{first}}, i_{\text{last}}$ be the first and last non-degenerate segments. Linear measure $s$ is:

$$s = \sum_{k < i^*} \ell_k + \alpha \cdot \ell_{i^*}, \qquad \alpha = \begin{cases} u_{i^*} & \text{if } (i^* = i_{\text{first}} \land u_{i^*} < 0) \lor (i^* = i_{\text{last}} \land u_{i^*} > 1) \\ c_{i^*} & \text{otherwise} \end{cases}$$

Endpoint extrapolation keeps points beyond clipped tile or corridor ends strictly ordered along the street's end tangent.

Block bounds around measure $s$ locate the nearest crossing measures $s_{\text{low}} < s - m$ and $s_{\text{high}} > s + m$ within `maxOffsetM`.

---

## 5. Street-Side Geometry & Divided-Carriageway Bands (`side.ts`)

### 5.1 Single-Run Orientation (`sideAgainstRunPlanar`)

For segment $a \to b$ of length $\ell > 0$, signed perpendicular offset (GEOS/JTS `Orientation.index` scaled to meters) is:

$$o(P; a, b) = \frac{(b_x - a_x)(P_y - a_y) - (b_y - a_y)(P_x - a_x)}{\ell}$$

Positive values lie to the left of $a \to b$, negative values to the right. Evaluation order:
1. Empty / degenerate run $\to$ `no_basis("no_geometry")`.
2. Minimum clamped distance $d_{\min} > \text{MAX\_CENTERLINE\_OFFSET\_M}$ $\to$ `no_basis("out_of_reach")`.
3. $d_{\min} < \text{ON\_LINE\_TOLERANCE\_M}$ $\to$ `ill_posed("on_line")`.
4. Any competing segment within `SEGMENT_TIE_M` ($0.75\text{ m}$) of $d_{\min}$ with opposite sign $\to$ `ill_posed("vertex_disagreement")`.
5. Direction-independent opposite-side check (`streetOnBothSidesPlanar`: two nearest feet within `OPPOSITE_CORRIDOR_M` whose direction cosine $< \cos 135^\circ$) $\to$ `ill_posed("street_on_both_sides")`.

### 5.2 Divided-Carriageway Corridor Band (`buildCorridorBandPlanar`)

Divided boulevards are frequently digitized as two parallel carriageways with opposite orientations. Given anchor $A$ and same-name street runs $\{R_k\}$:

1. Select primary run $R_p$ minimizing clamped distance to $A$ within `MAX_CENTERLINE_OFFSET_M`. Let $F_p$, $\hat{t}_p$, $\hat{n}_p$ be the foot, unit tangent, and unit left normal at $A$'s projection.
2. Any sibling run $R_j$ whose nearest foot $F_j$ to $F_p$ satisfies:
   - $\|F_j - F_p\| \le \text{DIVIDED\_CARRIAGEWAY\_MAX\_SEP\_M}$ ($40\text{ m}$),
   - $|\hat{t}_p \cdot \hat{t}_j| \ge 0.85$,
   - $\text{ON\_LINE\_TOLERANCE\_M} \le |(F_j - F_p)\cdot \hat{n}_p| \le 40\text{ m}$ (excluding end-to-end collinear continuations),
   - $|(F_j - F_p)\cdot \hat{t}_p| \le \max(15, |(F_j - F_p)\cdot \hat{n}_p|)$,
   joins the corridor band. If $\hat{t}_p \cdot \hat{t}_j < 0$, $R_j$ is logically reversed so all band runs share one consistent left (`+1`) / right (`-1`) axis.
3. For any point $P$ evaluated against a multi-run band:
   - Minimum distance to band $> 80\text{ m}$ $\to$ `no_basis("out_of_reach")`.
   - Distance to ANY carriageway $< 1.5\text{ m}$ $\to$ `ill_posed("on_line")`.
   - Opposite signs against two band carriageways whose vectors from $P$ satisfy $\cos(\vec{v}_i, \vec{v}_j) < -0.5$ $\to$ `ill_posed("in_median")`.
   - Consistent signs outside the band yield a unified `sign` invariant to reversing either or both carriageways.
4. **Origin vs. target asymmetry on non-band runs (urban squares / loops):** Establishing a `CorridorFrame` at `origin` checks `streetOnBothSidesPlanar` against ALL same-name runs (so standing inside a civic square or loop road refuses `ill_posed("street_on_both_sides")`). Classifying a `target` via `frame.classify(target)` checks `on_line`, `in_median`, `vertex_disagreement`, and self-hairpin against the established corridor `band` only, so an outer storefront facing a named square can still resolve the central park or civic building as `"across"`.

---

## 6. Egocentric Reference Frame (`egocentric.ts`)

Based on Freksa (1992) Double-Cross Calculus and Frank (1992) cone calculus:

1. **Guards:** Invalid heading $\to$ `ill_posed("invalid_heading")`; distance $< \text{RELATIVE\_MIN\_M}$ ($10\text{ m}$) $\to$ `ambiguous("too_close")`.
2. **Stationary mode (`mode: "stationary"`):** With tolerance $\varepsilon \in [0^\circ, 22.5^\circ]$ (default $5^\circ$):
   - `ahead`: $|\theta| < 45^\circ - \varepsilon$
   - `right`: $45^\circ + \varepsilon < \theta < 135^\circ - \varepsilon$
   - `left`: $-135^\circ + \varepsilon < \theta < -45^\circ - \varepsilon$
   - `behind`: $|\theta| > 135^\circ + \varepsilon$
   - Boundaries $[45^\circ \pm \varepsilon]$ and $[135^\circ \pm \varepsilon]$ return `ambiguous("cone_boundary")` when $\varepsilon > 0$ (or assign $\pm 45^\circ$ to `ahead` and $\pm 135^\circ$ to `right`/`left` when $\varepsilon = 0$).
   - **Hard invariant:** Targets with $|\theta| > 135^\circ$ never match `right` or `left`.
3. **Corridor mode (`mode: "corridor"`):**
   - `right` requires $\theta \in (0^\circ, +\text{CORRIDOR\_RIGHT\_MAX\_DEG}]$ (default $+110^\circ$) AND, when an aligned `corridorFrame` is supplied ($|\hat{h}\cdot \hat{t}_p| \ge 0.5$), target must not sit on the opposite (corridor-left) side of the street centerline.
   - `left` mirrors symmetrically on $[-\text{CORRIDOR\_RIGHT\_MAX\_DEG}, 0^\circ)$.
   - `ahead` requires $|\theta| < 45^\circ - \varepsilon$; `behind` requires $|\theta| > \text{CORRIDOR\_RIGHT\_MAX\_DEG}$.
   - Without an aligned corridor (e.g., parks/plazas), corridor mode uses heading-only $(0^\circ, +110^\circ]$ / $[-110^\circ, 0^\circ)$ cones, still strictly excluding behind-observer targets.

---

## 7. Junctions, Corners & Intrinsic Door Frames (`corner.ts`)

- **Junction clustering (`clusterCrossings`):** Crossings are sorted lexically by `id`. Each cluster starts from the lowest unassigned `id` seed and absorbs unassigned crossings within `JUNCTION_MERGE_RADIUS_M` ($45\text{ m}$) of the **seed** (preventing chain drift).
- **Corner qualification (`isAtCorner`):** Optionally verifies via `hasJunctionArm` that a cross street reaches the place's side (excluding the flat side of T-junctions), then qualifies if within `CORNER_RADIUS_M` ($30\text{ m}$) of the junction OR if the place's door is the first same-side door along its street within `CORNER_ZONE_M` ($30.48\text{ m}$, NYC Zoning Resolution 12-10).
- **Levinson Intrinsic Door Frame (`intrinsicDoorSide`):** Computes door side `baseSign` and linear position along the street. Targets predominantly perpendicular to the street classify as `"ahead"` (toward/across the street from the facade) or `"behind"` (rear of the building); targets along the frontage classify as `"left"`/`"right"` (`baseSign === 1 ? "right" : "left"` along increasing $s$ under default `"facing_facade"` perspective), strictly invariant to polyline reversal.

---

## 8. Topological Barrier Separation (`barrier.ts`)

Given points $A, B$ and linear or polygonal barriers (`highway`, `water`, `rail`, `median`, `fence`):

1. WGS-84 queries project onto the **midpoint** tangent plane $M = \frac{1}{2}(A + B)$ to guarantee exact symmetry $\text{separated}(A, B) = \text{separated}(B, A)$.
2. Both ends of segment $A \to B$ are trimmed inward by `BARRIER_ENDPOINT_MARGIN_M` ($2\text{ m}$). If $\|B - A\| \le 2m$, the result is `{ separated: false, crossed: [] }`.
3. Each barrier is pre-filtered by planar AABB and tested with exact 2D orientation segment-segment intersection (including the closing edge when `isPolygon: true`).

---

## 9. Spatial Scene Graph & Graph-REG (`scene.ts`)

### 9.1 Multi-Hop Constraint Grounding (`groundConstraints`)

Evaluates conjunctions and negations (`tag`, `visible`, `sector`, `rel`, `not`) over `place`/`landmark` nodes of a `SceneGraph` and ranks survivors deterministically by:
1. Direct visibility (`directly_visible` $<$ `visible_above_skyline` $<$ non-visible)
2. Non-barrier-separated before barrier-separated from `originId`
3. Distance from `originId` ascending
4. Lexical `nodeId` tie-break

### 9.2 Minimal Distinguishing Reference (`distinguish`)

Implements greedy best-first Graph-REG (Dale & Reiter 1995; Kelleher & Kruijff 2006; Krahmer & van Deemter 2012) over a fixed relation cost lattice:

| Cost | Relation | Example |
|---:|---|---|
| `1` | `at_corner` | at Grand St & Wythe Ave |
| `2` | `across` | across from Kaseya Center |
| `3` | `same_building` / `next_to` | next to The Elser Hotel |
| `4` | `on_street` / `same_side` | same side of Wythe Ave |
| `5` | `in_sector` | ahead-right |

At each iteration (up to `maxFacts`, default `2`), selects the lowest-cost fact of `targetId` eliminating $\ge 1$ remaining distractor, breaking ties by distractors eliminated descending, named relatum before unnamed, relatum `salienceRank` ascending, and lexical fact key. Returns `{ facts, unique }` with `unique: false` whenever distractors remain geometrically indistinguishable.
