---
name: pcb-design
description: >
  EDA-agnostic PCB engineering skill for designing, reviewing, auditing, or troubleshooting
  schematics and PCBs in any CAD tool or EDA automation API/script (KiCad, Altium, Allegro,
  OrCAD, or any other EDA suite). Covers schematic architecture, stackup planning, placement,
  power & mixed-signal layout, high-speed SI/impedance/differential routing, BGA/HDI fanout,
  crystal/clock loops, onboard RF antennas, PDN/EMC, DFM/DFA checks, and a bundled
  zero-dependency Python PCB calculator. Trigger on ANY hardware circuit or board task—
  including Chinese requests such as 画板、画原理图、PCB布局、布线、铺铜、封装、叠层、阻抗、
  DRC、打样、审板、改板—even when the task looks like a small trace edit, footprint check,
  visual QA, or EDA API/script automation.
---

# PCB Design Skill (EDA-Agnostic)

Use this skill for hardware architecture, schematic review, PCB stackup and constraint planning, placement/routing guidance, signal/power integrity audits, and DFM/DFA release checks—independent of any specific EDA tool or fabrication house.

## 0. Mandatory Pre-Flight Knowledge & Calculation Gate
**Do NOT rely on memory alone or jump straight into editing/scripting.** Before placing components, routing traces, modifying schematic/PCB parameters via GUI or EDA APIs, or signing off a review, complete this gate:

1. **Consult Bundled References**: Load the exact `references/*.md` files matching the board's active subsystems from Section 4 (e.g., `stackup-planning.md`, `layout-rules.md`, `power-layout.md`, `protocol-profiles.md`, `impedance-and-vias.md`, `crystal-clock.md`, `onboard-antenna.md`, `bga-hdi.md`, `pdn-emc.md`).
2. **Query Connected Knowledge Bases**: If a PCB knowledge base is available in the environment (such as a connected NotebookLM / Gemini Notebook, project docs, or vendor datasheets & fabricator capability sheets), proactively query it for the relevant subsystems (stackup/impedance, fab DFM limits, switching power, high-speed interfaces, ESD/EMC, RF/antenna, BGA/QFN, thermal) before making engineering decisions.
3. **Run Quantitative Screening**: Use `scripts/pcb_calc.py` to compute first-pass impedance, trace DC resistance/voltage drop, via inductance/stub resonance, and edge-rate electrical length instead of guessing numbers.
4. **State Grounded Rule Basis Before Acting**: Briefly record the board Complexity Tier, the exact references/knowledge-base sources consulted, and the calculated target geometry (trace widths, clearances, impedance, via counts) before committing edits or issuing a sign-off.
5. **Subagent Propagation**: When delegating any PCB subtask to a subagent, explicitly forward this skill and include the consulted rule summary and knowledge-base query targets in the subagent's prompt.

## 1. Classify Board Complexity Tier First
Determine the highest applicable tier before setting stackup, rules, or review depth (tiers are cumulative):

| Tier | Trigger Conditions | Required Engineering Depth |
| --- | --- | --- |
| **Baseline** | Low-speed MCU/sensor/power boards, UART/I2C/SPI (`< 25 MHz`), 2-layer or simple 4-layer | Clean schematic partitioning, power hot-loop control, solid return path, standard fab DFM/DFA, silkscreen & polarity hygiene |
| **Controlled / High-Speed** | USB 2.0 HS, 100M/1G Ethernet, SDIO, QSPI, CAN-FD, switching regulators `> 1 A`, mixed-signal precision ADC/DAC | Explicit 4+ layer stackup, target impedance geometry, diff-pair symmetry & length matching, reference-plane continuity, crystal/clock isolation |
| **High-Risk SI / RF / HDI** | USB 3.x (`>= 5 Gbps`), PCIe, DDR/LPDDR, HDMI/MIPI, RF/onboard antennas, fine-pitch BGA (`<= 0.65 mm`) | Fab-verified stackup & field-solver impedance, stub/via-transition control, tight return-via stitching (`<= 100 mil`), antenna keepout/matching discipline, PDN/EMC review |

## 2. Core Engineering Workflow
1. **Requirements & Architecture**: Lock power rails, current budgets, high-speed/RF interfaces, mechanical envelope/connectors, and assembly method (hand-solder vs. SMT reflow) before drawing.
2. **Schematic Hygiene**: Partition into clear functional blocks (power, core controller, interfaces, protection) with left-to-right signal flow; wire local subcircuits directly instead of floating pin stubs; verify decoupling, reset/boot straps, ESD/TVS placement, and 100% netlist intent.
3. **Stackup & Constraints**: Choose layer count and plane assignment (`references/stackup-planning.md`) so every high-speed and switching return path has an unbroken adjacent reference plane. Compute first-pass trace widths, ampacity, via counts, and impedance with `scripts/pcb_calc.py`.
4. **Placement First (70% of Layout Quality)**: Anchor mechanical connectors and mounting holes → ground placement in each part's true 3D mechanical envelope (full body, datasheet max `L × W × H`, courtyard, and mating/rework clearance, maintaining `>= 0.3 mm` body-to-body separation on standard SMT passives with generous access around connectors, headers, and tall parts) → place high-speed ICs, ESD/TVS directly in the signal path at connectors → lock buck/LDO hot loops and crystal loops tightly → partition analog/digital/power grounds cleanly (`references/layout-rules.md`, `references/power-layout.md`).
5. **Routing & Return Paths**: Route critical high-speed diff pairs, clocks, and switching loops first; keep every trace as clean, minimum-bend 0°/45°/90° runs (applying bend penalties and post-route simplification—collinear merging and 45° staircase folding—on any scripted or auto-routed paths, and transitioning layers or refining placement rather than squeezing jagged obstacle-hugging micro-segments through tight gaps); assign one uniform nominal ampacity width continuously along every main power trunk from source to load (keeping the entire trunk at a single consistent width rather than stepping segment-by-segment, using a brief `<= 1–2 mm` tapered fanout solely at fine-pitch pin entries and dropping high-current pins immediately into an internal power plane or full-width trunk via a local multi-via array); route differential pairs tightly coupled side-by-side over an unbroken reference plane and place phase-tuning meanders in open, well-referenced straight runs close to the skew source (`>= 3W` meander spacing, smooth arcs or 135° bends, targeting the interface's engineering skew window such as `<= ±0.125 mm / 5 mil` for USB 3.x); place ground stitching/return vias beside every layer transition on high-speed signals and keep trace corners chamfered and stub-free.
6. **DFM / DFA, Programmatic Geometry Gate, Visual QA & Release Audit**: Verify copper clearances, solder mask bridges, thermal reliefs on hand-soldered ground pads, full 3D body and courtyard separation (constructing explicit mechanical courtyards from datasheet maximum dimensions for parts lacking 3D models), clean silkscreen legibility with clear designator-to-pad and designator-to-designator spacing, Pin-1 / diode / polarized-cap polarity markers, and BOM availability against the target fabricator's current standard-tier capability sheet.
   - **Mandatory Post-DRC Geometry & Topology Gate (`scripts/pcb_geom_check.py`)**: Immediately after EDA DRC reports `0` errors (with all differential pairs and net classes explicitly registered), run `scripts/pcb_geom_check.py` on the exported PCB geometry JSON (`tracks`/`lines`, `vias`, `pads`, `diffPairs`) to audit all 6 defect classes: (1) closed routing loops / redundant parallel branches (**all nets including GND and power nets** checked for pure same-layer trace-only loops, plus multi-layer via/pad-bridged loops on signal/diff-pair nets without false-alarming on pours or stitching-via arrays), (2) 90° / acute / non-45° bends, (3) differential-pair uncoupled segments (`> 2×(W+S)`) and layer mismatches, (4) narrow serpentine / same-net self-coupling (`< 3W`), (5) all-net trace width uniformity (with configurable short pad neck-down and clean layer-transition impedance tolerances), and (6) same-net close/redundant vias (exempting intentional GND stitching, power via arrays, and thermal-pad via arrays). Require `0` errors across all 6 checks (or explicit, documented fine-pitch fanout exemptions) before proceeding to sign-off.
   - **Resolution-Driven, Board-Only 3-Tier Visual QA (Pour-Hidden Tier 3 & HTML Report)**: Close every design or revision by cropping every capture strictly to the PCB canvas (excluding EDA UI panels and chrome), calculating the required tile count from board area (`W × H`) and minimum trace width (`w_min`) so `w_min` spans `>= 3 px` in tiled scans, and inspecting: (1) **Tier 1 full-board per-layer overviews** (composite, Top, every Inner layer, Bottom, and 3D/assembly) for macro copper balance, unpoured voids, and power trunks, (2) **Tier 2 overlapping high-res tiles** across signal layers, and (3) **Tier 3 critical-zone close-ups** (`>= 6–8 px / w_min`) on every high-speed connector, fine-pitch IC/BGA fanout, power hot loop, crystal, and RF feed—**forcibly hiding or dimming copper pours** during Tier 3 inspection so fills never mask tangled routing, 90° bends, or split differential pairs, and re-zooming further whenever any detail appears ambiguous. Any severely folded, split, or uncoupled differential pair must be **ripped up and cleanly rerouted as a coupled pair—never patched** with ad-hoc micro-jogs. Deliver every Visual QA sign-off as a **standalone static HTML Visual QA report** styled in a **clean, minimalist monochrome black/white/gray aesthetic** (white `#ffffff` background, subtle light-gray `#f7f7f7` / `#f5f5f5` surfaces, crisp thin `#e2e2e2` borders, dark-charcoal/black `#111111` / `#444444` text, clean sans-serif prose + monospace for numbers/coordinates/tables; **no** flashy gradients, colored banner headers, neon badges, dark-mode cards, or heavy drop shadows; subtle bordered monochrome pills or minimal muted text indicators for `PASS` / `WARN` / `FAIL`) with **mobile-first responsive layout** (`<meta name="viewport" content="width=device-width, initial-scale=1">`, `@media (max-width: 640px)` single-column stacking, `overflow-x: auto` wrappers around wide tables, and fluid `img { max-width: 100%; height: auto; }`) and **mandatory embedded real screenshots verification** (every Tier 1–3 capture—including pour-hidden/dimmed close-ups—must be embedded inline via verified `data:image/...;base64,` rather than local `/tmp/...` paths, verifying `<img>` count `> 0` and non-zero payload size before delivery), containing: (a) EDA DRC status and explicit net/diff-pair attribute registration verification, (b) `scripts/pcb_geom_check.py` full-board scan results across all 6 checks, (c) embedded Tier 1 overview, Tier 2 tile grid, and Tier 3 pour-hidden/dimmed critical-zone close-ups (with before/after comparisons when fixing defects), and (d) a per-zone pass/fail checklist.
   - **Capability-Based HTML Delivery Contract (Platform-Agnostic)**: Keep the report artifact invariant across all environments—one **zero-external-link, self-contained HTML** file with screenshots embedded as `data:image/png;base64,...` or inline SVG—and choose the delivery tier strictly from tools *actually available* in the current runtime (never hardcode private/internal tool names or guess the host product):
     1. **Native HTML Preview / Canvas**: If the runtime supports rendering inline web pages, HTML cards, or static reports directly in chat or a canvas, render the self-contained HTML there directly.
     2. **Local File + Desktop Browser**: If filesystem/shell tools exist without an inline HTML preview/canvas, write the HTML to the project directory or `/tmp/` and report the path (plus an `open <path>` / browser hint on desktop GUI).
     3. **Cloud Storage / Hosted Link**: Only when the user explicitly wants to share externally and write access to cloud storage/hosting is available, upload/publish and return the link.
     4. **Concise Text Summary Fallback**: If neither preview nor file delivery is available, output a tight structured text summary with key findings, pass/fail counts, and actionable defects.
     - *Guardrails*: Pick strictly from verified runtime capabilities (never guess the platform by name). Once the highest available tier succeeds, stop cleanly—do **not** duplicate delivery (e.g., do not also dump redundant local paths or raw HTML when an inline preview/canvas already rendered it).

## 3. Bundled Scripts (`scripts/pcb_calc.py` & `scripts/pcb_geom_check.py`)
Run zero-dependency engineering calculations and automated routing geometry/topology audits directly in Python 3:
```bash
python3 skills/pcb-design/scripts/pcb_calc.py --help
python3 skills/pcb-design/scripts/pcb_geom_check.py board_export.json --json
```
Use `pcb_calc.py` for IPC-2152 trace width/current/temperature rise, microstrip/stripline single-ended & differential impedance screening, via current/inductance, voltage drop, and decoupling/RC estimates (`references/screening-calculations.md`). Treat analytical formulas as first-pass screening; confirm final controlled-impedance widths with the fabricator's stackup table or a 2D field solver.

Use `pcb_geom_check.py` as a mandatory post-DRC gate on exported PCB geometry JSON (`tracks`/`lines`, `vias`, `pads`, `diffPairs`; auto-detects `mm`/`mil`) to catch closed loops, 90°/acute/non-45° bends, uncoupled/mismatched-layer diff pairs, `< 3W` narrow serpentines, all-net trace width jumps, and close/redundant same-net vias.

## 4. Reference Routing Map
Load the reference files relevant to the current board during the Section 0 Pre-Flight Gate:

- **Pre-Layout Schematic Review Checklists (Power, Boot, DDR, USB-C PD, RF)**: `references/schematic-review-checklists.md`
- **Stackup & Layer Assignment**: `references/stackup-planning.md`
- **General Placement, Routing, Clearances & Visual QA**: `references/layout-rules.md`
- **Manufacturing, DFM & IPC Standards (IPC-2221/2152/7351/6012 + Reference Fab)**: `references/manufacturing-dfm-ipc.md`
- **Power Converters (Buck/Boost/4-Switch Buck-Boost/LDO/PMIC)**: `references/power-layout.md`
- **PCB Thermal Management (Copper Area, Weight & Thermal Via Arrays)**: `references/thermal-management.md`
- **Mixed-Signal (ADC/DAC/Analog Front-End)**: `references/mixed-signal-layout.md`
- **Controlled Impedance, Diff Pairs, Vias & Weave Skew**: `references/impedance-and-vias.md`
- **Interface Rules (USB 2.0/3.x, USB-C PD, PCIe, SATA, HDMI, MIPI, DDR4, Ethernet)**: `references/protocol-profiles.md`
- **Crystal & Clock Loops (ST AN2867 Gain Margin & Drive Level)**: `references/crystal-clock.md`
- **QFN Footprints, Thermal Pads & Window-Pane Stencil Design**: `references/qfn-footprints-stencil.md`
- **BGA Fanout & HDI Microvias**: `references/bga-hdi.md`
- **Onboard PCB/Chip Antennas & RF Feeds**: `references/onboard-antenna.md`
- **ESD Protection Layout & Packaging (IEC 61000-4-2, Flow-Through TVS)**: `references/esd-protection.md`
- **PDN Decoupling & EMC/EMI**: `references/pdn-emc.md`
- **Screening Formulas & Authoritative Sources**: `references/screening-calculations.md`, `references/sources.md`

## 5. Honesty & Verification Discipline
- Never invent fabricator tolerances, stackup dielectric thicknesses, or datasheet pinouts—verify against the datasheet and target fab capability page, or state assumptions explicitly.
- **Root-Cause DRC Resolution & Standard Fab-Tier Fidelity**: Treat every DRC finding as an actionable engineering signal and resolve it at the root—by refining placement, reclaiming floorplan space, choosing appropriate packages, or rerouting—while keeping all trace widths, clearances, via drills, and annular rings comfortably within the target standard manufacturing tier (e.g., standard `0.30/0.50 mm` through-hole vias) with full component courtyards intact.
- **Five-Gate Release Sign-Off**: Certify a board as fabrication-ready once all five gates pass together on unmodified rules: (1) standard-tier DRC (`0` opens, `0` shorts, `0` clearance violations with explicit net-class and diff-pair attribute registration) **plus** `scripts/pcb_geom_check.py` passing all 6 geometry/topology checks (`0` errors on closed loops, bad angles, diff-pair uncoupling/layer mismatch, `< 3W` serpentines, all-net width uniformity, and close/redundant same-net vias, or documented fine-pitch fanout exemptions), (2) full 3D body and mechanical courtyard separation, (3) netlist parity, (4) clean silkscreen, polarity markers, footprint match, and BOM alignment, and (5) full-board 3-tier visual QA (with copper pours hidden/dimmed in Tier 3 close-ups and severely folded/split diff pairs ripped up and rerouted cleanly rather than patched) delivered as a **minimalist monochrome (black/white/gray) standalone static HTML Visual QA report**.
