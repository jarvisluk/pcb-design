# Manufacturing, DFM & IPC Engineering Standards

## Scope and Authority
Use this reference for IPC electrical spacing, current ampacity derating, footprint density levels, fabrication class requirements, and standard-tier DFM/DFA limits. Always verify the final design rules against your chosen PCB fabricator and assembler's current capability sheet; vendor examples below are clearly labeled as reference baselines rather than vendor lock-in.

## IPC-2221B/C High-Voltage Conductor Spacing (Table 6-1)
*(Source: IPC-2221B/C)*

Evaluate spacing using **DC or AC peak voltage difference** (e.g., `230 V AC RMS ≈ 325 V peak` → use the `301–500 V` row). For safety-critical or high-voltage designs, treat outer layers conservatively as **B2 (uncoated)** rather than relying on solder mask.

| Voltage Range (DC or AC Peak) | B1 (Internal) | B2 (External Uncoated, <= 3050 m) | B4 (External Permanent Polymer / Solder Mask) |
| --- | ---: | ---: | ---: |
| 0 – 15 V | 0.05 mm | 0.10 mm | 0.05 mm |
| 16 – 30 V | 0.05 mm | 0.10 mm | 0.05 mm |
| 31 – 50 V | 0.10 mm | 0.60 mm | 0.13 mm |
| 51 – 100 V | 0.10 mm | 0.60 mm | 0.13 mm |
| 101 – 150 V | 0.20 mm | 0.60 mm | 0.40 mm |
| 151 – 170 V | 0.20 mm | 1.25 mm | 0.40 mm |
| 171 – 250 V | 0.20 mm | 1.25 mm | 0.40 mm |
| 251 – 300 V | 0.20 mm | 1.25 mm | 0.40 mm |
| 301 – 500 V | 0.25 mm | 2.50 mm | 0.80 mm |
| > 500 V (per +1 V) | +0.0025 mm/V | +0.005 mm/V | +0.00305 mm/V |

## IPC-2152 Trace Ampacity & Copper Derating
*(Source: IPC-2152 / IPC-2221 reference)*

- **Baseline screening formula (IPC-2221)**: $I = k \cdot \Delta T^{0.44} \cdot A^{0.725}$, where $k = 0.048$ (external) or $0.024$ (internal), $A$ is copper cross-section in $\text{mil}^2$ (`1 oz ≈ 1.37 mil`), and $\Delta T$ is temperature rise in °C.
- **Adjacent-plane cooling**: External traces routed adjacent to a solid GND/PWR plane (e.g., `~100 µm` dielectric spacing) gain `30%–40%` ampacity over isolated traces.
- **Internal-layer derating**: Internal traces typically carry `50%–70%` of equivalent external-layer current (requiring `~1.8×` width when adjacent to a solid plane, `2.3–2.8×` in typical multilayer builds, and `> 3×` if thermally isolated with no nearby plane).
- **Design margin & heavy copper DFM**: Apply `15%–20%` current margin. Heavy copper increases minimum etchable trace/space (typically `8/8 mil` for `3 oz Cu`, `10/10 mil` for `6 oz Cu`).

## IPC-7351 Footprint Density Levels
*(Source: IPC-7351)*

| Density Level | Application | Pad Protrusion | Courtyard Excess | Min Silkscreen Width |
| --- | --- | --- | ---: | ---: |
| **Level A (Most)** | Rugged, high-reliability, hand rework | Maximum | >= 0.50 mm | 6 mil (0.15 mm) |
| **Level B (Nominal / Default)** | Standard SMT commercial/industrial | Medium | >= 0.25 mm | 5 mil (0.13 mm) |
| **Level C (Least)** | High-density / portable / HDI | Minimum | >= 0.10 mm | 4 mil (0.10 mm) |

## IPC-6012 Fabrication Class 2 vs. Class 3
*(Source: IPC-6012)*

| Metric | IPC-6012 Class 2 (Dedicated Service) | IPC-6012 Class 3 (High Reliability) |
| --- | --- | --- |
| External Annular Ring | <= 90° breakout allowed | Zero breakout; min 50 µm (2 mil) |
| Internal Annular Ring | <= 90° breakout allowed | Zero breakout; min 25 µm (1 mil) |
| Via Wall Plating (> 2L, avg) | >= 20 µm (0.8 mil) | >= 25 µm (1.0 mil) |
| Via Wall Plating (min point) | >= 18 µm (0.7 mil) | >= 20 µm (0.8 mil) |
| Microvia Wall Plating | >= 12 µm (0.5 mil) avg | >= 12 µm (0.5 mil) avg (min >= 10 µm) |
| Plating Voids | Single void in <= 5% of holes | Zero tolerance (0 voids) |
| Bow & Twist | <= 0.75% (SMT) / <= 1.5% (other) | <= 0.75% (SMT) / <= 1.5% (other) |
| Via-in-Pad (Filled & Capped) | Per IPC-4761 (e.g., Type VII) | Cap plating >= 12 µm, protrusion <= 50 µm |

## Reference Fab Capability Baseline (Example: JLCPCB)
*(Sources: JLCPCB Official PCB Manufacturing & Assembly Capabilities; JLCPCB Controlled Impedance PCB Layer Stackup — verify current limits against your selected fab before release.)*

### Fabrication & Solder-Mask Limits
| Parameter | 1–2 Layer | Multilayer (4–32L) | Notes |
| --- | --- | --- | --- |
| Min Trace / Space (1 oz) | 0.10 / 0.10 mm (4 / 4 mil) | 0.09 / 0.09 mm (3.5 / 3.5 mil) | 3 mil allowed locally in BGA fanouts; HDI 3 mil (extreme 2.7 mil) |
| Min Trace / Space (2 oz) | 0.16 / 0.16 mm (6.5 / 6.5 mil) | 0.15 / 0.15 mm (6 / 6 mil) | Track width etch tolerance: `±20%` |
| Min Via Drill / Pad Dia. | 0.15 / 0.25 mm | 0.15 / 0.25 mm | `0.10 / 0.20 mm` only if thickness `<= 1 mm` + ENIG/OSP |
| HDI Blind / Buried Via | — | Blind: `0.075–0.125 mm` | Buried: `0.15–0.55 mm` (`0.10 mm` if dielectric `<= 1.0 mm`) |
| PTH Annular Ring (1 oz) | Rec `>= 0.25 mm`; Min `0.18 mm` | Rec `>= 0.20 mm`; Min `0.15 mm` | 2 oz: `>= 0.254 mm`; NPTH pad: `>= 0.45 mm` |
| Impedance Tolerance | — | `±10%` | Supported on 4–32 layers |
| Pad-to-Track (1 oz) | `>= 0.10 mm` | `>= 0.10 mm` | `0.09 mm` local min for BGA pads |
| SMD Pad-to-Pad (diff. net) | `0.15 mm` | `0.15 mm` | Min SMD pad: `0.25 × 0.25 mm` |
| Via / NPTH / PTH to Track | `0.20 / 0.20 / 0.28 mm` | `0.20 / 0.20 / 0.28 mm` | PTH-to-track recommended: `0.35 mm` |
| Inner Via / PTH to Copper | — | `0.20 mm / 0.30 mm` | Inner-layer hole-to-plane clearance |
| Solder Mask Bridge (1 oz) | `0.10 mm` (`0.13 mm` black/white) | `0.10 mm` (`0.13 mm` black/white) | 2 oz (any color): `0.20 mm` min pad spacing; 1:1 expansion, `>= 0.09 mm` to trace |
| Plugged Vias (SM Filled) | Max `0.5 mm` drill | Max `0.5 mm` drill | `>= 0.35 mm` to other SM openings |
| Via-in-Pad (POFV) | — | `0.15–0.55 mm` drill | Epoxy/copper paste filled & capped; default on `>= 6L` |

### Reference 4-Layer Controlled-Impedance Stackup Parameters (1.6 mm, 1 oz Outer / 0.5 oz Inner)
- **Dielectric constants ($E_r$)**: Prepreg `7628 = 4.4`, `3313 = 4.1`, `1080 = 3.91`, `2116 = 4.16`; Core `4.6` (multilayer), `4.5` (2-layer FR-4).
- **Solder mask parameters**: $C_1$ (above substrate) = `1.2 mil`, $C_2$ (above trace) = `0.6 mil`, $C_3$ (between traces) = `1.2 mil`, $CE_r = 3.8$.
- **Common 4-layer builds**:
  - `JLC04161H-7628`: `7628*1` (`0.2104 mm`) outer prepreg | `1.065 mm` core
  - `JLC04161H-2116B`: `2116*1 (0.124 mm) + 7628*1 (0.2104 mm)` | `0.865 mm` core
  - `JLC04161H-2116C`: `2116*1 (0.124 mm) + 1080*1 (0.0764 mm)` | `1.065 mm` core
  - `JLC04161H-1080B`: `1080*1 (0.084 mm) + 1080*1 (0.084 mm) + 1080*1 (0.0764 mm)` | `1.065 mm` core
  - Always confirm exact controlled-impedance trace widths/spacings with the selected fab's impedance calculator or 2D field solver.
