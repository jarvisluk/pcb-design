# PCB Thermal Management

## Scope and Authority
Use this reference for power converters, linear regulators, motor drivers, processors, LEDs, and any board dissipating significant heat. Always prioritize the exact device datasheet thermal parameters, package drawing, and system airflow/enclosure envelope; use these quantitative rules for first-pass thermal budgeting and layout geometry before thermal simulation or prototype thermography.

## Thermal Resistance Model & Reference Unit Values
*(Source: TI SNVA419 / AN-2020, JEDEC JESD51-1 to -11)*

- **Junction-to-ambient ($\theta_{JA}$)**: $\theta_{JA} = (T_J - T_A) / P_{\text{diss}}$. Highly dependent on PCB copper area, layer count, and airflow—never treat a datasheet JEDEC $\theta_{JA}$ as universal across board sizes.
- **Junction-to-case/pad ($\theta_{JC}$)**: Typically `< 2 °C/W` for power packages with an exposed thermal pad vs. `> 100 °C/W` for standard plastic packages without an exposed pad.
- **Junction-to-top ($\theta_{JT}$)**: Typically `50–200 °C/W` through plastic molding compound. For exposed-pad SMT packages, **attaching a heatsink to the bottom PCB copper directly under the exposed pad is far more effective than placing a heatsink on top of the plastic body**.
- **Reference 1 cm² PCB cell thermal resistances** (natural convection, $h = 0.001\text{ W/(cm}^2\cdot{}^\circ\text{C)}$):
  - 1 oz copper plane (`0.035 mm`, $\lambda_{\text{Cu}} = 4\text{ W/(cm}\cdot{}^\circ\text{C)}$): $\theta_{\text{Cu}} = 71.4\text{ }^\circ\text{C/W}$
  - Single thermal via (`12 mil / 0.3 mm` drill, `65 mil` length, `0.5 oz` barrel plating): $\theta_{\text{VIA}} = 261\text{ }^\circ\text{C/W}$
  - FR-4 dielectric (`0.32 mm / 12.6 mil`, $\lambda_{\text{FR4}} = 0.0023\text{ W/(cm}\cdot{}^\circ\text{C)}$): $\theta_{\text{FR4}} = 13.9\text{ }^\circ\text{C/W}$
  - Surface-to-ambient natural convection: $\theta_{SA} = 1000\text{ }^\circ\text{C/W}$

## Copper Area & Weight Sizing
*(Sources: TI SNVA419 / AN-2020; Printed Circuits Handbook)*

- **No-airflow board area screening rule**:
  $$\text{Area (in}^2) \approx 2.37\text{ in}^2/\text{W} \times P_{\text{diss}} \quad \text{or} \quad \text{Area (in}^2) \approx \frac{77.5\text{ }^\circ\text{C}\cdot\text{in}^2/\text{W}}{\theta_{JA,\text{target}} - \theta_{JC}}$$
- **Spreading saturation**: Copper-plane heat spreading shows diminishing returns at large areas and saturates above `40 in²` (`258.1 cm²`), with only ~10% improvement from `9 in²` (`58 cm²`) to `40 in²`.
- **Copper weight guidelines**:
  - `>= 1 oz` (`35 µm`): baseline minimum for all DC-DC power designs.
  - `2 oz` (`70 µm`): recommended when stage dissipation `> 3 W` (on a 3 × 3 in 2-layer board with a solid bottom heat-spreader plane, upgrading 1 oz → 2 oz lowers $\theta_{JA}$ from `28.3 °C/W` to `21.2 °C/W`, a ~25% reduction).
  - `4 oz` (`140 µm`): consider when stage dissipation `> 6 W` (verify heavy-copper min trace/space DFM limits in `manufacturing-dfm-ipc.md`).

## Thermal Via Arrays & Heat-Spreading Continuity
*(Sources: TI SNVA419 / AN-2020; TI SLOA122)*

- **Via array sizing**: Place `0.30 mm (12 mil)` drill thermal vias on a `1.0 mm` grid directly under the exposed pad:
  $$\theta_{\text{array}} \approx \frac{261\text{ }^\circ\text{C/W}}{N_{\text{vias}}}$$
  *(Examples: 16 vias in a 3.1 × 3.2 mm pad $\approx 16.3\text{ }^\circ\text{C/W}$; 40 vias in a 5.35 × 8.54 mm pad $\approx 6.5\text{ }^\circ\text{C/W}$.)*
- **Direct 360° plane connections**: Connect thermal vias to inner and bottom heat-spreading planes with **solid direct copper (no thermal-relief spokes)** so thermal impedance stays minimal.
- **Avoid radial heat-flow breaks**: Do not slice a heat-spreading copper plane with routing slots perpendicular to radial heat flow from the hot IC—a perpendicular trace cut causes a `+5.5 °C` hot-spot rise compared to `+1.5 °C` for a parallel cut.
- **Solder wicking & voiding**: For QFN exposed-pad thermal vias (`<= 0.3 mm` drill) and window-pane stencil rules, follow `qfn-footprints-stencil.md`.

## Verification Gate
1. Compute worst-case junction temperature $T_J = T_{A,\max} + P_{\text{diss}} \times \theta_{JA}$ with real board copper area, copper weight, and enclosure ambient (not open-bench 25 °C).
2. Confirm continuous unbroken radial copper paths from the exposed pad to inner/bottom planes and verify solid (non-relieved) thermal via connections.
3. Validate high-dissipation stages (`> 2–3 W` or near $T_{J,\max}$) with thermal imaging or thermocouple measurement inside the actual enclosure at worst-case load and ambient.
