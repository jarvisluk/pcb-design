# Protocol starting profiles

## Contents

- Use rules
- Common profiles
- Interface-specific review
- Timing and bandwidth

## Use rules

These values are planning defaults, not substitutes for the current interface specification, silicon datasheet, reference design, connector model, cable, or fabricator coupon.

Always record the source used for the final target.

## Common profiles

| Interface | Diff. Impedance (Min / Typ / Max) | SE / CM Impedance | Max Trace Length | Intra-Pair Skew | Inter-Pair Skew | Max Vias / Stubs / TPs | Primary Concerns |
| --- | --- | --- | --- | --- | --- | --- | --- |
| **USB 2.0 (DP/DM)** *(TI SPRAAR7)* | `81 / 90 / 99 Ω` | `40.5 / 45 / 49.5 Ω` | `4000–12000 mil` | `<= 50 mil` | — | `4 / 0 / 0` | pair continuity, short stubs, connector/ESD launch |
| **USB 3.x (SSRX/TX)** *(TI SPRAAR7)* | `83.7 / 90 / 96.3 Ω` | — | `3500–5500 mil` | `<= 5 mil` (`0.125 mm`) | — | `2 / 0 / 0` | insertion/return loss, via launch, AC-cap voiding, skew |
| **PCIe (RX/TX)** *(TI SPRAAR7)* | `90 / 100 / 110 Ω` *(or 85 Ω per Gen)* | `51 / 60 / 69 Ω` | `4700–5500 mil` | `<= 5 mil` | `<= 550 mil` | `0 / 0 / 0` | loss budget, return loss, via stubs, reference changes |
| **SATA (RX/TX)** *(TI SPRAAR7)* | `85 / 100 / 115 Ω` | — | `3500–5500 mil` | `<= 5 mil` | — | `0 / 0 / 0` | insertion/return loss, AC-cap voiding, zero stubs |
| **HDMI (TMDS)** *(TI SPRAAR7)* | `90 / 100 / 110 Ω` | — | `4000 mil` | `<= 5 mil` | — | `0 / 0 / 0` | pair skew, inter-pair skew, connector/ESD launch |
| **MIPI CSI** *(TI SPRAAR7)* | `85 / 100 / 115 Ω` | `50 Ω` | `10 in` | Mode-conv. S-param | `<= 40 ps` (lane) | `2 / 0 / 0` | lane skew, common-mode conversion, continuous GND |
| **Ethernet PHY** | `100 Ω` | — | per PHY | per PHY | per PHY | minimize | magnetics placement, pair symmetry, isolation |
| **LVDS / DisplayPort** | `100 Ω` | — | per spec | per spec | per spec | minimize | termination, skew, continuous reference |

### High-Speed Differential Routing & Spacing Baseline *(TI SPRAAR7, 2023; TI SCAA082)*
- **Pair-to-pair spacing**: `>= 5W` (`5 ×` trace width; e.g., `6 mil` trace → `>= 30 mil` gap).
- **Keep-out to other signals**: `>= 30 mil` to ordinary digital signals; `>= 50 mil` to clocks or high-speed periodic aggressors.
- **Reference plane edge & voids**: Route `>= 90 mil` from the reference plane edge and `>= 1.5W` from plane voids (excluding intentional SMD pad voids).
- **Breakout & bends**: Complete package breakout within `0.25 in` of the package. Keep bend angles `>= 135°` (segments `>= 1.5W`, meander loop spacing `>= 5W` for ultra-high-speed or `>= 3W` minimum) or smooth rounded arcs.
- **AC-coupling capacitors**: Maximum `0603`, strongly prefer `0402` or smaller placed symmetrically on both legs; apply **`100%` reference-plane voiding directly beneath the SMD pads at least 2 PCB layers deep** to cancel excess pad capacitance.

For CAN, RS-485, DDR, SDIO, QSPI, and proprietary ADC/DAC interfaces, use the transceiver or silicon vendor's layout and impedance requirements. Do not assign a target from this table.

## Interface-specific review

Load only the matching subsection, then obtain the current specification,
silicon datasheet, reference design, and package/connector models.

### USB 2.0 Full/High Speed

- Record the transceiver pins, connector pins, ESD/protection parts, test
  points, target impedance, allowed skew, and maximum stub length.
- Review the connector-to-protection-to-transceiver path as one channel.
- Fix the connector mechanically, place ESD at the connector, and place series
  resistors/termination where the silicon vendor requires—commonly near the
  transceiver—then place the transceiver or module so the remaining channel is
  direct and short. Do not trade away the connector-side ESD path merely to
  minimize chip-to-connector distance.
- Record a maximum routed length only from the silicon/interface source or as a
  labeled project target. There is no universal module-to-USB-connector spacing
  that applies to Full Speed, High Speed, and SuperSpeed alike.
- Treat controlled impedance as necessary but insufficient: also close return
  continuity, pair coupling/skew, stubs, vias, protection capacitance,
  connector launch, and the applicable loss/reflection budget.
- Check protection capacitance and common-mode choke placement against the
  selected silicon reference design.

### USB 3.x

- Record generation, lane mapping/polarity, AC-coupling ownership, channel loss
  budget, return-loss target, compliance bandwidth, and connector/cable model.
- Review every via, residual stub, reference change, protection component, and
  connector launch with S-parameter or field-solver evidence.

### Ethernet PHY to magnetics

- Record PHY, magnetics, termination/bias topology, isolation boundary, pair
  mapping, center taps, chassis/shield strategy, and reference-design limits.
- Review pair symmetry, common-mode conversion, and the connector-side ESD
  current path separately from PHY-side routing.

### LVDS

- Record driver/receiver family, point-to-point or multidrop topology,
  termination ownership/value, common-mode range, target impedance, and skew
  budget.
- Check package delay and connector/cable delay before assigning PCB length
  compensation.

### HDMI TMDS

- Record HDMI version, lane mapping, intra-pair and inter-pair skew budgets,
  connector/protection model, DDC/CEC/HPD requirements, and compliance
  bandwidth.
- Review the complete launch and common-mode conversion, not only pair length.

### PCI Express

- Record generation, lane count, bifurcation/lane reversal, AC-coupling
  ownership, package loss allocation, board loss allocation, connector model,
  return-loss target, and compliance bandwidth.
- Treat every connector, BGA escape, layer transition, and residual via stub as
  a modeled channel discontinuity.

### DisplayPort

- Record link rate, lane count, lane mapping/polarity, AC-coupling ownership,
  AUX/HPD routing, connector/protection model, and channel loss/skew budgets.
- Review main-link and AUX requirements independently.

### DDR and parallel source-synchronous buses

- Use the exact memory generation, controller, package, topology, ODT,
  termination, setup/hold, flight-time, and write/read leveling requirements.
- Separate byte-lane, DQS-to-DQ, address/command/control, clock, and package
  delay budgets. Do not use one universal length-matching limit.
- **DDR4 Point-to-Point Quantitative Baseline** *(Micron TN-40-40)*:
  - **Impedance & geometry**: Target `50 Ω ±10%` (`45–55 Ω` on 8L FR-4; ~`0.1 mm` trace width, `>= 0.2 mm` (`2W`) spacing over `0.08 mm / 3 mil` dielectric yields `40–50 Ω`).
  - **Length matching**: Match `DQ` data bus within **`1%` (`±0.5%`) of the bit period** (e.g., at `800 MHz` / `625 ps` UI → `6.25 ps` or `±0.5 mm`); match related `CA` address branches within **`1 mm`** per net. Compensate for the **`~10%` lower propagation delay** of outer microstrips vs. inner striplines if mixing layers.
  - **ODT, drive & termination**: DRAM $R_{ON} = 34, 40, 48\,\Omega$; controller ODT `34–80 Ω`; multi-device fly-by `CA` terminates to `VTT` via `30–39 Ω` or `47 Ω`; `ZQ = 240 Ω ±1%`; `3200 Mb/s` eye pass criteria: aperture `>= 70% UI`, voltage margin `>= 100 mV`, overshoot `<= 200 mV`.
  - **Referencing & decoupling**: Reference `DQ`/`DQS`/`DM` continuously to `VSS`; `CA`/`CK` continuously to `VDD` or `VSS` (never `VPP`). Decouple per DRAM: `25 µF` on `VDD` (4 corner caps), `3 µF` on `VPP`, `>= 1 × 1.0 µF` per 2 `CA` termination resistors on `VTT`, `0.1 µF` on `VREFCA`, plus 2 decoupling caps per 4 signals for low-frequency return.

### USB Type-C Power Delivery (CC / VBUS / VCONN) *(ST AN5225)*

- **UFP (Sink) `Rd`**: Separate `5.1 kΩ ±10%` pull-downs to GND on `CC1` and `CC2` (enables source current sensing: `vRd-USB` `0.25–0.61 V`, `vRd-1.5A` `0.70–1.16 V`, `vRd-3.0A` `1.31–2.04 V`). Unpowered dead-battery sinks must present `Rd = 5.1 kΩ` (short `DBCC1`/`DBCC2` externally to `CC1`/`CC2` where required).
- **DFP (Source) `Rp`**: Default USB `56 kΩ` (5 V) / `36 kΩ` (3.3 V); `1.5 A` `22 kΩ` (5 V) / `12 kΩ` (3.3 V); `3.0 A` `10 kΩ` (5 V) / `4.7 kΩ` (3.3 V).
- **Protection**: Rate sink `VBUS` protection for `20 V DC` at rated cable current (`3 A` or `5 A`) with TVS + OVP IC; provide `5 V` (`~1 A`) `VCONN` on SRC/DRP ports supporting `> 3 A` or active USB 3.x cables. See `schematic-review-checklists.md` and `esd-protection.md`.

### MIPI, SDIO, QSPI, CAN, RS-485, and proprietary links

- Obtain impedance, topology, termination, edge rate, timing, loading, stub,
  ESD, and connector limits from the chosen devices and current interface
  specification.
- Classify from actual edge rate and channel structure; a low clock number does
  not automatically make the route baseline.

## Timing and bandwidth

Use edge rate, not only clock frequency, to decide whether a net behaves as a transmission line. If rise/fall time is unknown, obtain it from the IBIS model or datasheet.

For solver planning:

- include at least the Nyquist frequency for data-dependent effects;
- extend higher for via/stub resonance screening;
- use the vendor compliance bandwidth for formal validation.

Length-skew limits are implementation- and protocol-specific. Store the chosen limit in the project constraint record rather than embedding a universal value.
