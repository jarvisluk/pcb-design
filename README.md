# pcb-design

An **EDA-agnostic Agent Skill** for hardware schematic & PCB design—covering stackup planning, placement, power & mixed-signal layout, high-speed signal integrity, BGA/HDI fanout, crystal/clock loops, onboard RF antennas, PDN/EMC, and DFM/DFA checks, paired with a zero-dependency Python PCB calculator (`pcb_calc.py`).

Works with **any** EDA workflow (KiCad, Altium Designer, EasyEDA Pro, Cadence Allegro/OrCAD, or pure design reviews) with zero vendor lock-in.

## Repository Layout

```text
skills/pcb-design/
├── SKILL.md                          # Compact skill entrypoint & tier routing
├── agents/openai.yaml                # Agent metadata
├── scripts/
│   └── pcb_calc.py                   # Zero-dependency Python PCB calculator
└── references/
    ├── stackup-planning.md           # Layer stackups & reference planes
    ├── layout-rules.md               # Placement, routing, clearances, DFM/DFA
    ├── power-layout.md               # Buck/LDO/PMIC hot loops & thermal design
    ├── mixed-signal-layout.md        # Analog/digital partitioning & return paths
    ├── impedance-and-vias.md         # Controlled impedance, diff pairs, return vias
    ├── protocol-profiles.md          # USB 2.0/3.x, PCIe, HDMI, MIPI, Ethernet, etc.
    ├── crystal-clock.md              # Passive crystal & oscillator loop discipline
    ├── bga-hdi.md                    # BGA escape routing & HDI microvias
    ├── onboard-antenna.md            # RF keepouts, 50-ohm feeds & matching
    ├── pdn-emc.md                    # Decoupling strategy, PDN & EMC/ESD
    ├── screening-calculations.md     # Screening calculation guide
    └── sources.md                    # IPC / TI / Intel / ADI references
tests/
└── pcb_calc_tests.py                 # Unit tests for pcb_calc.py
```

## Quick Verification

```bash
python3 skills/pcb-design/scripts/pcb_calc.py --help
python3 tests/pcb_calc_tests.py
```
