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
│   ├── pcb_calc.py                   # Zero-dependency analytical PCB calculator
│   └── pcb_geom_check.py             # Zero-dependency PCB geometry & topology audit gate
└── references/
    ├── stackup-planning.md           # Layer stackups & plane assignment
    ├── layout-rules.md               # Placement, routing, clearances, DFM/DFA & silkscreen
    ├── power-layout.md               # Buck/boost/LDO/PMIC hot loops & thermal vias
    ├── mixed-signal-layout.md        # Analog/digital partitioning & return paths
    ├── impedance-and-vias.md         # Controlled impedance, diff pairs, return vias & stubs
    ├── protocol-profiles.md          # USB 2.0/3.x, PCIe, HDMI, MIPI, Ethernet, SPI/I2C rules
    ├── crystal-clock.md              # Passive crystal & oscillator loop discipline
    ├── bga-hdi.md                    # BGA escape routing, fanout & HDI microvias
    ├── onboard-antenna.md            # RF keepouts, 50-ohm feeds & matching networks
    ├── pdn-emc.md                    # Power delivery network, decoupling & EMC/ESD
    ├── screening-calculations.md     # Analytical screening guide & formula limits
    └── sources.md                    # Authoritative IPC / TI / Intel / ADI references
tests/
├── pcb_calc_tests.py                 # Calculator unit tests with golden engineering vectors
└── pcb_geom_check_tests.py           # Geometry & topology audit unit tests (6 defect classes + zero-FP)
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

`pcb_calc.py` requires only Python 3 (zero third-party packages) and supports 10 subcommands:
`microstrip`, `diff-microstrip`, `solve-microstrip`, `solve-diff-microstrip`, `stripline`, `diff-stripline`, `via`, `edge-screen`, `trace-dc`, and `skin-depth`.

```bash
# 1. Screen single-ended microstrip impedance (FR-4 er=4.1, h=0.18 mm, w=0.33 mm, 1 oz Cu)
python3 skills/pcb-design/scripts/pcb_calc.py microstrip   --er 4.1 --height-mm 0.18 --width-mm 0.33 --thickness-mm 0.035

# 2. Check DC resistance & voltage drop on a 50 mm, 0.5 mm wide power trace carrying 2 A at 50 C
python3 skills/pcb-design/scripts/pcb_calc.py trace-dc   --length-mm 50 --width-mm 0.5 --thickness-mm 0.035 --temperature-c 50 --current-a 2.0
```

> Analytical formulas are intended for first-pass screening; confirm final controlled-impedance geometries against your chosen fabricator's stackup table or a 2D field solver.

## Development & Verification

```bash
# Run calculator unit tests (12 golden-vector tests)
python3 tests/pcb_calc_tests.py -v

# Run geometry & topology audit unit tests (10 synthetic tests)
python3 tests/pcb_geom_check_tests.py -v
```

GitHub Actions (`.github/workflows/ci.yml`) automatically runs the unit test suite and verifies that `skills/pcb-design/` remains 100% free of vendor-specific EDA tool references.
