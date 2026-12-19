# pcb-design

[![CI](https://github.com/jarvisluk/pcb-design/actions/workflows/ci.yml/badge.svg)](https://github.com/jarvisluk/pcb-design/actions/workflows/ci.yml)
![Python 3.9+](https://img.shields.io/badge/python-3.9%2B-blue)
![EDA Agnostic](https://img.shields.io/badge/EDA-agnostic-brightgreen)

An **EDA-agnostic Agent Skill** for hardware schematic & PCB engineering—distilling stackup planning, placement, power & mixed-signal layout, high-speed signal integrity, BGA/HDI fanout, crystal/clock loops, onboard RF antennas, PDN/EMC, and DFM/DFA discipline into a compact, zero-lock-in skill paired with a zero-dependency Python PCB calculator.

Works with **any** CAD workflow (KiCad, Altium Designer, Cadence Allegro/OrCAD, or pure schematic/PCB design reviews).

## Why This Skill

- **Pure engineering, zero CAD lock-in**: Focuses on physics, layout geometry, return paths, SI/PI, and manufacturability—never tied to a single EDA tool's API or vendor-specific scripts.
- **Tiered engineering depth**: Automatically scales review rigor from simple 2-layer MCU boards up to 5–10+ Gbps differential links, RF antennas, and fine-pitch BGAs without bogging down routine designs.
- **Deterministic screening math**: Bundles `pcb_calc.py` (standard-library Python 3) so impedance, trace resistance/voltage drop, via inductance, skin depth, and rise-time electrical length are computed rather than guessed.

## Complexity Tiers

| Tier | Typical Interfaces & Triggers | Engineering Focus |
| --- | --- | --- |
| **Baseline** | Low-speed MCU/sensor boards, UART/I2C/SPI (`< 25 MHz`), 2-layer or simple 4-layer | Modular schematic partitioning, power hot loops, solid return path, DFM/DFA, silkscreen & polarity hygiene |
| **Controlled / High-Speed** | USB 2.0 HS, Ethernet, SDIO, QSPI, CAN-FD, switching regulators `> 1 A`, precision ADC/DAC | Explicit 4+ layer stackup, target impedance geometry, diff-pair symmetry & skew, unbroken reference planes, crystal isolation |
| **High-Risk SI / RF / HDI** | USB 3.x (`>= 5 Gbps`), PCIe, DDR/LPDDR, HDMI/MIPI, onboard RF antennas, fine-pitch BGA (`<= 0.65 mm`) | Fab-verified stackup & field-solver signoff, via-stub & return-via stitching (`<= 100 mil`), antenna keepouts/matching, PDN/EMC review |

## What's Inside

```text
skills/pcb-design/
├── SKILL.md                          # Compact entrypoint, tier routing & verification rules
├── agents/openai.yaml                # Agent metadata (Codex / OpenAI Agents)
├── scripts/
│   ├── pcb_calc.py                   # Zero-dependency analytical PCB calculator (15 subcommands)
│   ├── pcb_geom_check.py             # Zero-dependency PCB geometry & topology audit gate (20 checks)
│   ├── pcb_sch_check.py              # Zero-dependency schematic & proximity audit gate (5 checks)
│   ├── pcb_silkscreen_check.py       # Zero-dependency silkscreen overlap, ownership & DFM gate (8 checks)
│   ├── pcb_antenna_check.py          # Zero-dependency onboard antenna keepout & RF feedline gate (8 checks)
│   └── pcb_si_check.py               # Zero-dependency SI, return-path, ESD/isolation & weave gate (11 checks)
└── references/
    ├── bga-hdi.md                    # BGA escape routing, fanout & HDI microvias
    ├── crystal-clock.md              # Passive crystal & oscillator loop discipline (ST AN2867)
    ├── esd-protection.md             # ESD protection layout & packaging (IEC 61000-4-2)
    ├── impedance-and-vias.md         # Controlled impedance, diff pairs, return vias & stubs
    ├── layout-rules.md               # Placement, routing, clearances, DFM/DFA & visual QA
    ├── manufacturing-dfm-ipc.md      # IPC-2221/2152/7351/6012 standards & reference fab limits
    ├── mixed-signal-layout.md        # Analog/digital partitioning & return paths
    ├── onboard-antenna.md            # RF keepouts, 50-ohm feeds & matching networks
    ├── pdn-emc.md                    # Power delivery network, decoupling & EMC/EMI
    ├── power-layout.md               # Buck/boost/4-switch buck-boost/LDO/PMIC hot loops
    ├── protocol-profiles.md          # USB 2.0/3.x, USB-C PD, PCIe, HDMI, MIPI, DDR4, Ethernet
    ├── qfn-footprints-stencil.md     # QFN exposed pads, thermal vias & window-pane stencils
    ├── schematic-review-checklists.md # Pre-layout schematic review checklists
    ├── screening-calculations.md     # Analytical screening guide & formula limits
    ├── sources.md                    # Authoritative IPC / TI / Intel / ADI references
    ├── stackup-planning.md           # Layer stackups & plane assignment
    └── thermal-management.md         # Copper area, weight & thermal via arrays
tests/
├── pcb_calc_tests.py                 # Calculator unit tests (golden vectors + new subcommands)
├── pcb_geom_check_tests.py           # Geometry & topology audit unit tests (20 defect classes)
├── pcb_sch_check_tests.py            # Schematic & proximity audit unit tests (5 checks)
├── pcb_silkscreen_check_tests.py     # Silkscreen overlap, ownership & DFM unit tests (8 checks)
├── pcb_antenna_check_tests.py        # Antenna keepout & RF feedline unit tests (8 checks)
└── pcb_si_check_tests.py             # SI, return-path, ESD/isolation & weave unit tests (11 checks)
```

## Installation

Copy or symlink `skills/pcb-design` into your agent's skills directory:

```bash
git clone https://github.com/jarvisluk/pcb-design.git

# Claude Code / Codex / generic local skills directory
cp -r pcb-design/skills/pcb-design ~/.agents/skills/pcb-design
```

Or point your agent skill manager directly at `skills/pcb-design/SKILL.md`.

## Calculator Quick Start (`pcb_calc.py`)

`pcb_calc.py` requires only Python 3 (zero third-party packages) and supports 15 subcommands:
`microstrip`, `diff-microstrip`, `solve-microstrip`, `solve-diff-microstrip`, `stripline`, `diff-stripline`, `via`, `edge-screen`, `trace-dc`, `skin-depth`, `ipc2152`, `via-current`, `crystal-margin`, `pdn-target`, and `thermal-via`.

```bash
# 1. Screen single-ended microstrip impedance (FR-4 er=4.1, h=0.18 mm, w=0.33 mm, 1 oz Cu)
python3 skills/pcb-design/scripts/pcb_calc.py microstrip   --er 4.1 --height-mm 0.18 --width-mm 0.33 --thickness-mm 0.035

# 2. Check DC resistance & voltage drop on a 50 mm, 0.5 mm wide power trace carrying 2 A at 50 C
python3 skills/pcb-design/scripts/pcb_calc.py trace-dc   --length-mm 50 --width-mm 0.5 --thickness-mm 0.035 --temperature-c 50 --current-a 2.0
```

> Analytical formulas are intended for first-pass screening; confirm final controlled-impedance geometries against your chosen fabricator's stackup table or a 2D field solver.

## Geometry & Schematic Audit CLI Quick Start

Both `pcb_geom_check.py` (20 checks) and `pcb_sch_check.py` (5 checks) always print a complete per-check summary (`by_check` counts) followed by grouped findings (`--max-per-check 5` by default; `0` = unlimited) so no defect category is ever silently truncated. Use `--out-json <path>` or `--json` for 100% untruncated JSON output, and `--group` / `--only` to focus on specific checks:

```bash
# Geometry audit (grouped text summary + full JSON file)
python3 skills/pcb-design/scripts/pcb_geom_check.py board_export.json --out-json geom_report.json

# Filter by group (power, overlap, diff_pair, via, dfm, mechanical, geometry, crystal) or exact check names
python3 skills/pcb-design/scripts/pcb_geom_check.py board_export.json --group power,via,mechanical
python3 skills/pcb-design/scripts/pcb_geom_check.py board_export.json --only mounting_hole_screw_head_clearance --screw-include-washer

# Schematic & placement-proximity audit (pcb_* optional for pre-layout schematic-only runs)
python3 skills/pcb-design/scripts/pcb_sch_check.py sch_export.json --out-json sch_report.json

# Onboard antenna keepout & RF feedline audit (8 checks across all copper layers)
python3 skills/pcb-design/scripts/pcb_antenna_check.py board_export.json --out-json antenna_report.json

# Signal integrity, return-path, ESD/isolation & fiber-weave audit (11 checks)
python3 skills/pcb-design/scripts/pcb_si_check.py board_export.json --out-json si_report.json
```

Key `pcb_geom_check.py` refinements: `trace_width_uniformity` ranks severe long neck-downs (`|delta_mm| * run_length_mm` descending) first and supports guarded ordinary-signal via-fanout neckdown (`--via-neckdown-max-len-mm 1.5`, `0.0` default on power/HS, cross-via cumulative length cap, `0.75×` ratio floor) plus short `<= 0.8 mm` teardrop widening exemptions; `closed_loop` Pass B detects 2-node via-bridged multi-layer power loops with narrow/wide branch mismatch (`parallel_power_width_mismatch_loop`, `WARN`, stitching arrays exempt) even when `--include-power-loops` is off; `via_dfm_limits` uses a default `--annular-ring-tol-mm 0.002` rounding epsilon so imperial-to-metric conversion (`0.0991 mm` vs `0.10 mm`) does not produce false ERRORs.

## Development & Verification

```bash
# Run all unit tests
python3 -m unittest discover -s tests -p "*_tests.py" -v
```

GitHub Actions (`.github/workflows/ci.yml`) automatically runs the unit test suite and verifies that `skills/pcb-design/` remains 100% free of vendor-specific EDA tool references.
