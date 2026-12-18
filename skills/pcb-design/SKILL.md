---
name: pcb-design
description: >
  EDA-agnostic PCB engineering skill covering schematic architecture, stackup planning,
  placement, power & mixed-signal layout, high-speed SI/impedance/differential routing,
  BGA/HDI fanout, crystal/clock loops, onboard RF antennas, PDN/EMC, and DFM/DFA checks
  with a bundled zero-dependency Python PCB calculator. Use for designing, reviewing,
  auditing, or troubleshooting schematics and PCBs in any EDA tool (KiCad, Altium,
  Allegro, OrCAD, or any other CAD suite).
---

# PCB Design Skill (EDA-Agnostic)

Use this skill for hardware architecture, schematic review, PCB stackup and constraint planning, placement/routing guidance, signal/power integrity audits, and DFM/DFA release checks—independent of any specific EDA tool or fabrication house.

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
6. **DFM / DFA, Visual QA & Release Audit**: Verify copper clearances, solder mask bridges, thermal reliefs on hand-soldered ground pads, full 3D body and courtyard separation (constructing explicit mechanical courtyards from datasheet maximum dimensions for parts lacking 3D models), clean silkscreen legibility with clear designator-to-pad and designator-to-designator spacing, Pin-1 / diode / polarized-cap polarity markers, and BOM availability against the target fabricator's current standard-tier capability sheet. Close every design or revision with a **resolution-driven, board-only 3-tier visual QA**: crop every capture strictly to the PCB canvas (excluding EDA UI panels and chrome), calculate the required tile count from board area (`W × H`) and minimum trace width (`w_min`) so `w_min` spans `>= 3 px` in tiled scans, and inspect (1) **full-board per-layer overviews** (composite, Top, every Inner layer, Bottom, and 3D/assembly) for macro copper balance, unpoured voids, and power trunks, (2) **overlapping high-res tiles** across signal layers, and (3) **critical-zone close-ups** (`>= 6–8 px / w_min`) on every high-speed connector, fine-pitch IC/BGA fanout, power hot loop, crystal, and RF feed—re-zooming further whenever any detail appears ambiguous. Verify uniform power widths, tightly coupled unbroken differential pairs (no splitting around shield slots or vias), mechanical separation, silkscreen clarity, and copper pour completeness (stitching enclosed outer-layer GND pockets and backfilling non-power voids on mixed inner planes with higher-priority local GND pours).

## 3. Bundled Calculator (`scripts/pcb_calc.py`)
Run zero-dependency first-pass engineering calculations directly in Python 3:
```bash
python3 skills/pcb-design/scripts/pcb_calc.py --help
```
Use it for IPC-2152 trace width/current/temperature rise, microstrip/stripline single-ended & differential impedance screening, via current/inductance, voltage drop, and decoupling/RC estimates (`references/screening-calculations.md`). Treat analytical formulas as first-pass screening; confirm final controlled-impedance widths with the fabricator's stackup table or a 2D field solver.

## 4. Reference Routing Map
Load only the reference files relevant to the current board:

- **Stackup & Layer Assignment**: `references/stackup-planning.md`
- **General Placement, Routing, Clearances & DFM/DFA**: `references/layout-rules.md`
- **Power Converters (Buck/Boost/LDO/PMIC) & Thermal**: `references/power-layout.md`
- **Mixed-Signal (ADC/DAC/Analog Front-End)**: `references/mixed-signal-layout.md`
- **Controlled Impedance, Diff Pairs & Via Transitions**: `references/impedance-and-vias.md`
- **Interface Rules (USB 2.0/3.x, PCIe, HDMI, MIPI, Ethernet, SPI/I2C)**: `references/protocol-profiles.md`
- **Crystal & Clock Loops**: `references/crystal-clock.md`
- **BGA Fanout & HDI Microvias**: `references/bga-hdi.md`
- **Onboard PCB/Chip Antennas & RF Feeds**: `references/onboard-antenna.md`
- **PDN Decoupling & EMC/ESD**: `references/pdn-emc.md`
- **Screening Formulas & Authoritative Sources**: `references/screening-calculations.md`, `references/sources.md`

## 5. Honesty & Verification Discipline
- Never invent fabricator tolerances, stackup dielectric thicknesses, or datasheet pinouts—verify against the datasheet and target fab capability page, or state assumptions explicitly.
- **Root-Cause DRC Resolution & Standard Fab-Tier Fidelity**: Treat every DRC finding as an actionable engineering signal and resolve it at the root—by refining placement, reclaiming floorplan space, choosing appropriate packages, or rerouting—while keeping all trace widths, clearances, via drills, and annular rings comfortably within the target standard manufacturing tier (e.g., standard `0.30/0.50 mm` through-hole vias) with full component courtyards intact.
- **Five-Gate Release Sign-Off**: Certify a board as fabrication-ready once all five gates pass together on unmodified rules: (1) standard-tier DRC (`0` opens, `0` shorts, `0` clearance violations) with clean minimum-bend routing geometry (free of arbitrary slopes and jagged micro-segment staircases), (2) full 3D body and mechanical courtyard separation, (3) netlist parity, (4) clean silkscreen, polarity markers, footprint match, and BOM alignment, and (5) full-board layer-by-layer visual QA verified from EDA interface screenshots covering front, back, every copper layer, and 3D/assembly views.
