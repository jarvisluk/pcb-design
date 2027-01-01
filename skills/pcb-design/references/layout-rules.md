# Baseline layout rules

## Contents

- Placement priorities
- Decoupling placement and ordering
- Routing priority
- Routing geometry
- Routing topology
- Power and grounding
- Copper pours
- DFM and assembly

## Placement priorities

- Complete the board-level requirements and stackup planning gate in
  [stackup-planning.md](stackup-planning.md) before applying these local
  electrical and assembly priorities.
- Mechanical constraints override cosmetic alignment.
- **Align component orientation to pin-to-pin signal flow before routing**:
  Whenever two devices share multi-pin or 1-to-1 connections (such as a USB-C
  receptacle to an ESD array, MUX, PD controller, or Hub IC; an MCU to memory,
  sensors, or interface headers; or a PMIC to its inductor and load rails),
  inspect the exact pinout order first and rotate (`0°/90°/180°/270°`) or
  reposition each IC and passive so corresponding pins face each other in
  direct, parallel ratsnest/flylines. Resolve pin-order inversions and bus
  crossovers at the placement stage (including opposite-side mirroring when
  appropriate) instead of routing detours or extra layer-swapping vias around a
  misoriented chip.
- Place by mechanical and electrical function, not package identity. Do not
  attract otherwise unrelated parts because they share a footprint. After
  ordinary passives are already co-located by a functional block, package
  identity may guide consistent orientation and spacing for assembly only when
  it does not lengthen connections, enlarge loops, consume escape space, or
  obscure differing values.
- Around pad-dense core modules and major ICs, reserve usable escape space on
  every side that carries connections; do not pack unrelated parts against the
  pad rows before a representative fanout and routing canary proves the paths.
  Size the space from the exact footprint, connection count and direction,
  trace/via/clearance rules, and layer plan rather than a universal distance.
  Allow only parts that must remain electrically close to occupy it, and verify
  that they do not block the required escapes.
- Protection belongs at the external energy entry point.
- Decoupling loop area matters more than matching a visual grid.
- Switch-mode regulator hot loops must be compact.
- Crystal traces must be short, symmetric where applicable, and isolated from switching nodes.
- Fix any onboard antenna, its board edge/orientation, all-layer keepouts, and
  intended ground/counterpoise before ordinary placement. Use the exact
  module/radio reference rather than a generic clearance distance.
- For a module with an integrated antenna, face the antenna end outward and
  prefer a vendor-approved physical cutout that keeps the complete module
  within the board's external dimensions. Use overhang only when the exact
  module guide requires it or no approved in-outline construction is feasible,
  and record its increase to the maximum board/module envelope. Reproduce the
  exact all-layer clearance and cutout; copper keepout and laminate removal are
  different constructions.
- Put connectors where orientation and mating access are unambiguous. Select
  gender, pitch, height, keying, and population from the recorded mating
  architecture; never infer them from whichever library model looks convenient.

## Decoupling placement and ordering

Apply the exact device datasheet, package guidance, reference layout, and PDN
evidence before this baseline order. For every load-side bypass or decoupling
capacitor, record the served device, rail, exact power pin or pin group,
functional role (`local-high-frequency`, `local-lower-frequency`, or `bulk`),
and source. A common net name alone does not prove that one capacitor serves
several pins or devices.

1. Reserve the source-required capacitor and return geometry together with the
   served power/ground pins before placing unrelated parts or committing escape
   routing.
2. Rank local capacitors by the complete mounted loop from device power pad,
   through the capacitor, into the ground/return pad or via, and back through the
   reference structure. Package, pad geometry, mounting inductance, return-via
   placement, and package PDN matter more than center-to-center distance or a
   visually aligned row.
3. Give the source-required high-frequency, lowest-mounted-inductance local
   element the first usable position at its served pin or pin group. Place
   lower-frequency local elements next and bulk storage outward from that local
   loop. Do not mechanically sort only by nominal capacitance; resonance,
   package, bias, and the device source can change the order.
4. Keep the local power and return connection short, direct, and free of a
   shared narrow neck. Do not make several local capacitors share a long supply
   spur or distant ground via merely to align packages. Whether the supply feed
   reaches the capacitor pad before the device pad, joins at a compact common
   node, or follows another topology comes from the device/reference source.
5. A capacitor may serve a power-pin bank only when the source supports that
   relationship and the implemented loop covers the complete bank. Otherwise
   place and route separate local elements for the individual pins or sourced
   pin groups.
6. After placement and routing, verify the same mapping and loop on the
   saved/reopened PCB. A short forward trace without a short return path, or a
   low unrouted count without the declared capacitor-to-pin mapping, does not
   close decoupling placement.

Ordinary passive alignment is allowed only after these functional relationships
are fixed and only when it does not worsen loop inductance, escape, thermal,
assembly, or rework constraints.

## Routing priority

- Plan the reference planes, power-distribution regions, return paths, and
  reserved routing corridors before committing individual traces. Reserve
  every mandatory antenna exclusion, package escape, power loop, reference and
  return transition, quiet region, controlled corridor, and tuning region
  first; reservation does not mean the corresponding trace is drawn first.
- Schedule each routed system by the combined severity of its constraint,
  scarcity of valid paths, coupling/return dependency, congestion exposure,
  and consequence of failure. Do not infer priority from a net name or from a
  simple power/high-speed/low-speed category.
- After hard reservations and board-specific conflicts are recorded, use this
  list only as a default tie-break order between systems with comparable
  combined priority:
  1. Switch-mode hot loops, high-current forward/return paths, and critical
     decoupling loops.
  2. Host-board RF feeds, antenna matching networks, and other RF paths whose
     placement/corridor is fixed by the selected antenna reference design.
  3. Controlled-impedance differential pairs and timing-, skew-, or
     length-constrained interfaces.
  4. Clocks, passive-crystal loops, strobes, and other sampling-critical nets.
  5. Sensitive analog, reference, feedback, and low-level sensor nets.
  6. Reset, boot-configuration, chip-select, interrupt, and other
     function-critical control nets.
  7. Ordinary low-speed buses and digital signals.
  8. Indicators, buttons, and other tolerant housekeeping nets.
- Classify digital signal-integrity risk from edge rate and interconnect
  electrical length, not nominal clock or data frequency alone. A low-frequency
  signal with a fast edge may require high-speed treatment.
- Within the same tie-break class, route the most constrained system first:
  the net with the fewest feasible corridors, tightest skew or length budget,
  strictest via limit, hardest pad escape, greatest return-path risk, or highest
  congestion exposure.
- Preserve priority during iterative routing. A higher-priority net may trigger
  rip-up and reroute of a lower-priority net; a lower-priority net must not
  consume a reserved corridor, break a reference path, or degrade an already
  satisfied higher-priority constraint.
- Treat the priority list as a routing scheduler, not as permission to ignore
  coupled constraints. Route associated forward/return paths, differential-pair
  members, termination parts, and reference-transition vias as one system.

## Routing geometry

- Choose routing layers from component side, adjacent reference plane, return
  path, and escape constraints; do not prefer top or bottom by appearance. On a
  typical two-layer top-assembly board, keep most signals on top and preserve
  the bottom as a broad GND reference where practical. On four layers, route a
  critical top-layer signal against the adjacent continuous GND layer; use the
  bottom only when its adjacent reference layer is also suitable and continuous.
- Outer-layer pours may exist on both sides. A pour's side does not by itself
  determine which side should carry most routing, and a pour is not proof of a
  continuous return path.
- Use horizontal, vertical, or 45-degree trace segments by default.
- Do not join two perpendicular segments as a hard 90-degree corner. Insert a
  45-degree chamfer unless a documented pad escape or mechanical constraint
  makes it impractical. Treat this mainly as a routing-quality, inspection, and
  consistency rule; its electrical consequence depends on edge rate and geometry.
- Do not leave arbitrary slopes created by dragging endpoints.
- **Clean minimum-bend geometry & path simplification**:
  - Route every trace as clean, minimum-bend 0°/45°/90° runs with well-proportioned straight segments, keeping routes free of obstacle-hugging micro-segments or high-frequency staircase zigzags (outside short pad/via fanouts, avoid consecutive micro-segments shorter than `max(1.5–2×W, 0.35 mm / 14 mil)`).
  - When generating tracks via grid/A* scripts, auto-routers, or walkaround routing, include an explicit bend/turn penalty in path selection and run post-route simplification—merging collinear segments, folding alternating 0°/45° staircases into single straight + 45° runs, and straightening redundant jogs—before committing copper.
  - When a congested single-layer gap cannot carry a clean, unfragmented trace, transition to another routing layer (or drop power rails to an internal plane) or reclaim corridor space by refining component and via placement rather than weaving jagged traces around obstacles.
- **Uniform power trunks & monotonic tree-branch step-downs**: Assign one constant nominal ampacity width continuously along the entire main trunk of each power rail (VBUS, 5V, 3.3V, battery, and switching paths) from source to its primary high-current loads so current density, voltage-drop budget, and visual inspectability remain consistent. Monotonic width step-downs are allowed **only at deliberate upstream T-junctions or distribution vias** when branching off a continuing wider trunk to lower-current downstream loads (or sense/feedback taps), provided each child branch stays at its own uniform ampacity width and never reconnects back to wider copper; **never** narrow a trunk mid-run (`wide -> narrow -> wide` bottleneck) or step widths arbitrarily along a straight run. Use a brief tapered fanout (`<= 0.8 mm`) solely at fine-pitch pin entries, and drop high-current pins immediately into an internal power plane or full-width trunk via a local multi-via array.
- **Tightly coupled differential pairs, paired symmetry & aesthetic lockstep**:
  - Route `P`/`N` legs side-by-side at constant controlled spacing from launch to receiver over an unbroken reference plane so differential coupling and impedance remain uniform across the channel.
  - **Lockstep oblique-vs-straight symmetry**: Either route **both** `P` and `N` legs together at the same oblique angle (e.g., synchronized `10°–35°` fiberglass-weave zig-zag), or keep **both** legs strictly orthogonal/`45°`. Never angle one leg at `7°–35°` (or insert an asymmetric oblique jog/chamfer) while its partner runs straight—this breaks both differential coupling symmetry and visual cleanliness.
  - **Unified corner & fanout style**: Use one consistent corner style across the entire pair (all `45°` chamfers or all smooth arcs—never mix sharp corners, arbitrary oblique bends, and arcs), mirror pad launches/breakouts symmetrically, and transition layers with side-by-side paired vias plus symmetric GND return vias.
  - Place intra-pair phase-tuning meanders in open, well-referenced straight runs close to the skew source where return paths remain clean and continuous.
  - Shape meanders with smooth arcs or 135-degree obtuse bends and `>= 3W` spacing between adjacent turns (at least 3× trace width, ideally 3×–5×) to preserve differential coupling and impedance continuity.
  - Target the interface's engineering skew window (e.g., `<= ±0.125 mm / 5 mil` for USB 3.x intra-pair skew, or the protocol-specified limit), stopping once within spec to keep the routed pair compact and tightly coupled.
- **Grouped & paired signal aesthetic symmetry (analogous signal families)**: Apply the same lockstep geometry, unified corner style, and visual discipline to every multi-trace signal group:
  - **Multi-lane high-speed diff bundles** (PCIe x4/x8/x16, USB 3.x TX/RX sets, MIPI DSI/CSI `CLK + D0–D3`, HDMI TMDS 4-pair, 1G Ethernet 4-pair): route all lanes of the same interface through a shared corridor with one uniform oblique-vs-straight policy, uniform bend/arc style, aligned via rows, and consistent `>= 3S–5S` inter-pair spacing.
  - **Parallel & byte-lane buses** (DDR/LPDDR `DQ0–7 + DQS + DM`, SDIO `D0–D3 + CMD + CLK`, QSPI/OSPI, SPI, I2C `SDA/SCL`, UART `TX/RX`): route as a cohesive parallel bundle with uniform trace width, uniform inter-trace spacing (`>= 2W–3W`, `>= 3W–5W` around `CLK`), synchronized turn locations and `45°` chamfers (never let a single oblique trace cut across an orthogonal bus), aligned via arrays, and grouped length-matching zones.
  - **Crystal pairs (`XIN` / `XOUT`)**: route as a symmetric, equal-width, same-layer (`0`-via) twin pair with mirrored corner chamfers, symmetric load-capacitor placement (`C_L1`/`C_L2`), and a symmetric GND guard ring.
  - **Analog differential & Kelvin sense pairs** (`ISENSE+`/`ISENSE-`, `VOUT_SENSE`/`GND_SENSE`, ADC `AINP`/`AINN`): keep tightly coupled side-by-side with synchronized bends and symmetric inner-pad Kelvin taps off shunt/sense resistors (never one straight leg and one oblique wrap-around), clear of `SW`/`BST` noise nodes.
  - **Symmetric power & motor-phase groups** (half-bridge/H-bridge `OUTA`/`OUTB`, 3-phase `U/V/W`, stepper `A+/A-/B+/B-`, multi-phase buck `SW` nodes, high-current supply/return pairs): match copper width, bend style, path symmetry, and via-array counts across phases so parasitic inductance, impedance, and thermal balance match while keeping layout orderly.
- Avoid dead ends, branches, and unnecessary layer changes.
- **No redundant same-net traces inside same-net copper pours**: Do not route traces of a net across a copper pour of the **same net on the same layer** (e.g., `GND` tracks inside a `GND` pour, or `+3V3` tracks inside a `+3V3` pour), except short `<= 1.5 mm` pad/via fanout bridges where pour clearance cannot squeeze into fine-pitch pads. Redundant same-net traces add no electrical value and can override pour-avoided clearance zones (antipads, keepouts) or bridge pad thermal-relief spokes (audited via `pcb_geom_check.py --only same_net_trace_in_pour`).
- For every ordinary via, use the recorded standard outer diameter and hole
  diameter, then keep its copper edge at least the recorded via-to-pad copper
  clearance from every pad. Check the full pad shape rather than component
  origins, check drill-edge intrusion separately, and do not rely on a same-net
  DRC exemption to justify overlap.
- Treat via-in-pad or any intentional via/pad overlap as a special construction,
  not an ordinary via. Use it only when the land pattern and declared assembly
  process support the required fill, cap, planarization, mask, and paste policy.
- Do not treat a clean DRC as proof of a good return path.

## Routing topology

- Treat each net as a graph containing pads, vias, track endpoints, and real
  copper intersections. By default, a newly committed route must join two
  previously disconnected copper components.
- Reject a candidate path when its two ends are already electrically connected;
  this prevents a router from entering one pad or trunk at two points and
  creating a redundant closed loop.
- For a multi-pad net, grow one connected tree: choose the next
  component-to-component connection with a minimum-spanning/Steiner-style
  estimate, route it, then recompute connectivity before routing the next one.
  Do not route every pad independently back to the original source.
- Stop a route at the first valid contact with the destination pad, via, track,
  or pour. Snap to one deliberate connection point instead of continuing around
  the same copper shape to a second contact.
- After routing a net, prune zero-purpose stubs and cycles, then recheck
  connectivity and unrouted count. Preserve a redundant ring or parallel feed
  only when its current-sharing, voltage-drop, reliability, and return-path
  purpose is explicitly documented.

## Power and grounding

- Size copper from current, voltage drop, allowed temperature rise, copper thickness, and via count.
- Keep high-current forward and return paths adjacent and direct.
- Do not route sensitive ground through switching-current paths.
- Prefer a broad continuous GND reference over fragmented ground traces.
- Use stitching vias to join reference copper; a decorative via grid is not a
  substitute for a connected return path. Place stitching only outside
  specialized copper/via/component keepouts. An exact antenna or module
  integration rule overrides this generic stitching preference within its
  documented exclusion region.

## Copper pours

- Create the pour after critical routing, then rebuild it after every later edit.
- Verify the generated fill primitive; a visible boundary alone is insufficient.
- Treat every generated `fill === true` record as a separate copper region.
  Disable retained islands by default, but do not treat that setting as proof
  that every generated region is connected.
- After each rebuild, bind every solid-fill ID and correlate it with detailed
  DRC. Overlap with same-net copper on another layer is not a connection; require
  a same-net pad, track, plated hole, or via that actually joins the region.
- For each disconnected region, choose exactly one disposition:
  1. remove it by changing the source-Pour boundary, clearance/keepout, priority,
     or island policy, then rebuild;
  2. when the region improves current spreading, return continuity, shielding,
     or thermal behavior, connect it deliberately with a rule-compliant same-net
     pad, neck, or stitching via outside every specialized keepout, then rebuild;
  3. when an electrically isolated electrode, heat spreader, coupon, or other
     floating copper feature is intentional, represent and review it as a
     separately named feature with documented geometry, clearance, EMC/thermal
     purpose, and DRC disposition. Never count it as a valid reference or power
     pour.
- Do not add a decorative via merely to silence a free-copper result. Verify the
  resulting current/return path, clearance, manufacturability, and intended net.
- Do not apply a universal island-area threshold. Remove narrow slivers and
  nonfunctional fragments using the selected fabricator's geometry limits;
  retain only regions whose connection and engineering purpose are proven.
- Inspect thermal-relief current capacity and solderability.
- Check that the pour did not create narrow slivers, unintended antennas, or blocked clearances.
- For an onboard antenna, verify generated fill on every layer against the
  exact antenna exclusion polygons. A visible boundary or note is not proof of
  an enforceable keepout.

## DFM and assembly

- Use the selected fabricator's current minimum trace, spacing, drill, annular ring, mask dam, edge clearance, and copper-to-hole rules.
- Treat silkscreen, assembly outline, courtyard, solder mask, copper pad, and 3D
  body as different geometries. Silkscreen is never the authoritative maximum
  component body or courtyard.
- Keep silkscreen outside the pad/solder-mask opening by the selected
  fabricator's rule (typically 0.15 mm / 6 mil as a standard planning floor, then
  recheck the current capability page and final Gerber because overlapping
  legend may be clipped rather than printed.
- Do not impose a universal clearance between a component and its own pads:
  gull-wing leads, bottom-terminated packages, castellated modules, and exposed
  pads intentionally overlap body/terminal geometry. Validate the exact
  datasheet land pattern and require the intended solder fillet, paste, and
  rework access for the chosen assembly process.
- A component's board occupancy is its sourced courtyard plus every live pad,
  not just its visible body. Long switch terminals, connector tails,
  castellations, thermal tabs, and through-hole annular rings can extend well
  beyond the body. Prove every own pad is inside the sourced courtyard, then
  check each pad against all foreign pads and courtyards on the applicable side,
  including the sourced copper-clearance floor before routing.
- Through-hole/multilayer pads occupy both sides. Require a sourced
  opposite-side courtyard for connector tails, stakes, plastic, or other body
  projection below the owner side and per-pad `MAXIMUM_COPPER_PROJECTION`
  evidence; otherwise placement remains unresolved.
- Bind pads by both designator and parent component primitive ID. Bottom-side
  component-local courtyards need the declared mirror-then-rotate transform;
  missing identity or transform evidence is unresolved.
- Prevent one component's sourced courtyard from intruding into another
  component's assembly space. Construct courtyards from the exact land pattern,
  body/lead tolerances, solder fillets, and package-pair spacing from the
  assembler; consult your chosen assembly house's current package-to-package spacing
  table rather than one global value.
- **True mechanical envelope & 3D assembly clearance**: Ground placement in each part's full 3D mechanical body, datasheet maximum dimensions (`L × W × H`, including plastic housings, header shrouds, and mating envelopes), courtyard, and rework access so adjacent components maintain clean physical separation (`>= 0.3 mm` body-to-body for standard SMT passives, with generous access around connectors, headers, and tall parts). For parts without a bound 3D model, construct an explicit mechanical courtyard from the datasheet drawing before placement sign-off, and verify silkscreen legibility and polarity visibility alongside 3D clearance.
- **Pre-routing / post-placement programmatic gate (`--group placement`)**: Before routing signal traces, run `python3 skills/pcb-design/scripts/pcb_geom_check.py board_export.json --group placement` to programmatically catch component body/courtyard collisions (`component_body_collision`), foreign pads inside component bodies (`foreign_pad_in_body`), board-outline overhangs (`board_outline_overhang`), connector mating access (`connector_mating_access`), through-hole opposite-side clearance (`th_opposite_side_clearance`), tall-component rework clearance (`tall_component_rework_clearance`), and mounting-hole screw-head/washer clearance (`mounting_hole_screw_head_clearance`). Resolve placement errors at the floorplan stage before committing copper.
- **Root-cause DRC resolution & mandatory post-DRC geometry gate**: Treat every DRC finding as an actionable engineering signal and resolve it at the root—by refining placement, reclaiming floorplan space, choosing appropriate packages, or rerouting—while keeping all trace widths, clearances, via drills, and annular rings comfortably within the target standard manufacturing tier (e.g., standard `0.30/0.50 mm` through-hole vias) and preserving full component courtyards. Immediately after DRC reports `0` errors (with all diff pairs and net classes explicitly registered), run `scripts/pcb_geom_check.py` to verify all 18 geometry/topology checks (closed loops, 90°/acute/non-45° bends, diff-pair uncoupling/layer mismatch, `< 3W` narrow serpentines, all-net trace width uniformity, close/redundant same-net vias, diff-pair via asymmetry, signal via count limits, GND stitching via distance, single-layer via stubs, optional power-plane via transitions, micro-segment staircases, diff-pair skew & max length, via-to-pad clearance, via DFM limits, crystal via/length rules, and SW/BST via/layer rules) clear to `0` errors or have explicit fine-pitch fanout exemptions. Release sign-off requires all five gates passing together on unmodified rules: standard-tier DRC + `pcb_geom_check.py`, full 3D/courtyard separation, netlist parity, clean silkscreen (`pcb_silkscreen_check.py`)/polarity/BOM alignment, and full-board 3-tier visual QA reported as concise summary findings with verified metrics (standalone static HTML report optional, only when explicitly requested).
- **Resolution-driven, board-only 3-tier visual QA (pour-hidden Tier 3)**: After completing any PCB design, placement change, or routing revision, capture screenshots cropped strictly to the PCB canvas (zero EDA UI sidebars, toolbars, or log chrome). Calculate the required tile count from board dimensions (`W × H`), minimum trace width (`w_min`), and effective capture resolution so `w_min` spans `>= 3 px` in full-area tiled scans (never relying solely on a single zoomed-out full-board image where fine traces collapse below `1 px`). Execute three tiers: (1) **full-board per-layer overviews** (composite, Top, every Inner layer, Bottom, 3D/assembly) for macro copper balance, unpoured voids, and power-trunk continuity; (2) **overlapping high-res tiles** across signal layers; and (3) **critical-zone close-ups** (`>= 6–8 px / w_min`) on every high-speed connector, fine-pitch IC/BGA fanout, switching power loop, crystal/clock, and RF feed—**forcibly hiding or dimming copper pours** in Tier 3 so fills never obscure tangled routing, 90° corners, or split pairs, and zooming in closer or checking adjacent layers whenever any feature is uncertain. Any severely folded, split, or uncoupled differential pair must be **ripped up and cleanly rerouted as a coupled pair—never patched** with ad-hoc micro-jogs. By default, deliver Visual QA sign-off as concise text/summary findings with verified metrics summarizing EDA DRC & attribute registration, `scripts/pcb_geom_check.py` full-board results, Tier 1/2/3 findings (with defects fixed and re-verified), and a per-zone pass/fail checklist. Generate a **standalone static HTML Visual QA report** only when the user explicitly requests HTML; when requested, style it in a **clean, minimalist monochrome black/white/gray aesthetic** (white `#ffffff` background, subtle light-gray `#f7f7f7` / `#f5f5f5` surfaces, crisp thin `#e2e2e2` borders, dark-charcoal/black `#111111` / `#444444` text, clean sans-serif body + monospace for numbers, coordinates, and tables; no flashy gradients, colored banner headers, neon badges, dark-mode cards, or heavy drop shadows; subtle bordered monochrome pills or minimal muted indicators for `PASS` / `WARN` / `FAIL`), built with **mobile-first responsive CSS** (`<meta name="viewport" content="width=device-width, initial-scale=1">`, `@media (max-width: 640px)` single-column stacking, `overflow-x: auto` wrappers around wide tables, and fluid `img { max-width: 100%; height: auto; }`) and **mandatory embedded screenshot verification** (every Tier 1–3 capture—including pour-hidden/dimmed close-ups—embedded inline via verified `data:image/...;base64,` with zero local `/tmp/...` paths, verifying image count `> 0` and non-zero payload size before delivery).
- **Copper pour continuity & plane backfill**: Keep every copper layer balanced and well-referenced by inspecting pour coverage after rebuilds. Close enclosed unpoured pockets on outer-layer ground pours with standard stitching vias to the reference ground plane; on mixed power/signal inner planes where signal routing isolates non-power zones from the primary power pour, backfill those unpoured voids with higher-priority local `GND` pours stitched to the main ground plane (kept clear of power vias) so adjacent signal layers retain a continuous reference plane and inner layers stay copper-balanced.
- Group same-function operator controls only when the recorded interaction
  decision calls for it. A separated control requires a mechanical/functional
  rationale; a grouped control requires a sourced access and spacing envelope.
- Minimize orderable variants through a declared package and connector-family
  policy. Different pin-count parts in one connector series are not a generic
  failure; undeclared gender/series/height changes or unsupported exceptions are.
- Keep copper away from board edges and unplated slots according to the process rule.
- Verify fiducials, tooling needs, panel breakaway zones, and component-to-edge clearance when assembling.
- Review Gerber, drill, BOM, and pick-and-place outputs rather than assuming export success.
