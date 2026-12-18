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
4. **Placement First (70% of Layout Quality)**: Anchor mechanical connectors and mounting holes → enforce true mechanical envelopes (3D body + courtyard + assembly/rework clearance; zero 3D/courtyard overlap) → place high-speed ICs, ESD/TVS directly in the signal path at connectors → lock buck/LDO hot loops and crystal loops tightly → partition analog/digital/power grounds cleanly (`references/layout-rules.md`, `references/power-layout.md`).
5. **Routing & Return Paths**: Route critical high-speed diff pairs, clocks, and switching loops first; keep main power trunks at full ampacity width with zero mid-run neck-downs; keep differential pairs tightly coupled and perform length-matching only in open, well-referenced straight runs (`>= 3W` meander spacing, smooth/135° bends, never spiraling under pads or over-tuning to `0.000 mm` at the expense of impedance); place ground stitching/return vias beside every layer transition on high-speed signals, and avoid stubs or acute-angle acid traps.
6. **DFM / DFA & Release Audit**: Check copper clearances, solder mask bridges, thermal reliefs on hand-soldered ground pads, zero 3D/courtyard mechanical collisions (even for parts lacking 3D models, verify against datasheet max body dimensions), silkscreen legibility (zero designator-to-designator or designator-to-pad overlap), Pin-1 / diode / polarized-cap polarity markers, and BOM availability against the target fabricator's current capability sheet.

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
- **Respect DRC Integrity (Zero Rule-Gaming)**: Treat DRC violations as real engineering defects to fix at the root (relocate parts, adjust placement/floorplan, swap packages, or reroute), never as a score to silence by hacks. Never relax fab design-rule thresholds, shrink via drills/annular rings/traces below the target standard manufacturing tier, delete or shrink courtyards, waive real collisions, or pack components into physically overlapping spaces merely because a 2D copper-only DRC reports zero errors.
- Never claim a board is "fabrication-ready" without verifying all four release gates together: standard-tier DRC (`0` opens, `0` shorts, `0` clearance violations under unmodified target fab rules), zero courtyard/3D mechanical overlap, netlist parity, and silkscreen/polarity/BOM/footprint cleanliness.
