# PDN, ESD, and EMC review

## Contents

- PDN constraints
- Connector and ESD current paths
- Common-mode and emissions review
- Evidence

## PDN constraints

Record rail voltage, maximum transient current, allowed ripple, target
impedance, frequency range, package/on-die assumptions, plane geometry, and
regulator control bandwidth.

1. **Derive target impedance** *(Intel AN 574, Eric Bogatin)*:
   $$Z_{\text{target}} = \frac{V_{dd} \times (\text{ripple\%}/100)}{I_{\text{transient}}}$$
   With $I_{\text{transient}} \approx 0.5\,I_{\text{peak}}$ and `5%` ripple, $Z_{\text{target}} \approx 0.1 \cdot V_{dd}^2 / P_{\max}$ (e.g., `1 V / 1 W → 0.1 Ω`; `2 V / 5% / 10 A → 0.01 Ω`).
   - **Bulk capacitance floor**: $C_{\text{bulk}} > \frac{1}{2\pi \cdot 1\text{ kHz} \cdot Z_{\text{target}}} = \frac{160\,\mu\text{F}}{Z_{\text{target}}}$ (e.g., `1600 µF` for `0.1 Ω`).
   - **Effective board-PDN frequency ceiling**: $f_{\max} = \frac{Z_{\text{target}}}{2\pi L_{\text{pkg}}}$ (typically `~100 kHz – 100 MHz`; e.g., `0.01 Ω` with `0.1 nH` package inductance → `16 MHz`).
   - **Minimum parallel MLCC count**: $n > 2\pi F_{\max}(\text{ESL} / Z_{\text{target}})$ (typical MLCC ESL `~1–2 nH`; SRF $F = \frac{1}{2\pi\sqrt{LC}}$, e.g., `0.01 µF` + `1 nH` → `50.3 MHz`).
2. **Minimize mounting inductance** *(Henry Ott, ADI MT-101, Intel AN 574)*: Apply the served-device/rail/pin mapping and mounted-loop placement order in [layout-rules.md](layout-rules.md). For an `0805` cap, via placement dominates total inductance: **poor trace/via `~3 nH` → end vias `1.1 nH` → side vias `0.7 nH` → 2× vias `0.5 nH` → 3× vias `0.4 nH`** (`0.062 in` PCB via `≈ 0.8 nH`, trace `≈ 10 nH/in`). Pair `10–100 µF` bulk (`<= 2 in` from IC) with `0.01–0.1 µF` ceramic directly at pins.
3. Check anti-resonance between capacitor families and between the board and
   package models; use controlled ESR or multiple values across decades (Intel AN 574 / Bogatin) or parallel equal-value banks (Ott) to damp impedance peaks.
4. Review BGA escape and power/ground via fields for simultaneous-switching
   noise and current density.
5. Separate switching-current loops from clock, reference, ADC/DAC, RF, and
   other sensitive return paths.
6. Use an impedance simulation or measurement when the target must be proven.

Do not treat capacitor count or nominal capacitance as evidence that a rail
meets its target impedance.

## Connector and ESD current paths

*(See `esd-protection.md` for full TI SLVA680 / SLVAEX9 quantitative ESD clamping physics, flow-through routing, via inductance, and high-speed capacitance selection.)*

1. Trace the ESD/surge current from the connector contact through protection
   and into chassis or board reference.
2. Put the protection device at the entry point and minimize the protected-node
   stub (`L2 = 0` flow-through; at IEC 61000-4-2 8 kV `dI/dt ≈ 4×10¹⁰ A/s`, even `0.25 nH` adds `+10 V` overshoot).
3. Include protection capacitance (`<= 0.13–0.5 pF` for SuperSpeed, `<= 0.7 pF` for USB 2.0), package, pad, antipad, and return-via parasitics in high-speed launch review.
4. Define chassis-ground, shield, signal-ground, and isolation boundaries.
5. Keep discharge current out of digital, analog, clock, antenna, and
   regulator-feedback return paths.

## Common-mode and emissions review

*(Sources: Henry Ott; Howard Johnson; Eric Bogatin; TI SZZA009; 田学军)*

1. **Edge-rate bandwidth & crosstalk screening**:
   - Knee frequency: $F_{\text{knee}} = 0.5 / t_r$ (*Howard Johnson*).
   - Crosstalk vs. spacing-to-height ratio: $V_{\text{crosstalk}} \propto \frac{1}{1 + (d/h)^2}$ — `3W` spacing cuts crosstalk by `~70%`, `10W` by `~98%`; stripline return current drops to `~0` at `4×` trace height (*Ott*); maintain **`>= 2W`** minimum spacing for `< 5%` worst-case crosstalk (`< 2%` per aggressor, *Bogatin*).
2. **Grounding & chassis bonding**:
   - Single-point GND is valid only `DC–20 kHz` (max `100 kHz`); **multipoint GND plane/grid is mandatory `> 100 kHz`** (adding a 2-layer ground grid cut ground noise `1000 → 250 mV` and radiated emissions by `7.1 dB`, *Ott*).
   - Bond PCB GND to metal chassis at the **I/O connector zone** with multiple low-inductance connections (or a quiet I/O ground plane tied at one point); use hybrid grounding (RF cap + direct at load) or `10–25 mH` choke where 50/60 Hz safety isolation applies.
   - **Avoid ground slots**: a `1.5 in` slot in a return plane raised ground voltage `5×` (`+14 dB`, *Ott*; *TI SZZA009* also warns against `100 mil` slot cuts).
3. **Series damping & MCU EMI hygiene**:
   - Place `33 Ω` series damping resistors on clock traces `>= 20 MHz` (*Ott*).
   - On noisy MCU I/Os (*TI SZZA009*), consider `50–100 Ω` series resistors on outputs and `35–50 Ω` on inputs closest to the MCU (plus `1000 pF` to MCU GND if edge rate `> 100 ns`), extend 2-layer MCU ground islands `1/4 in` past the package outline, and tie unused inputs to MCU GND.
4. Review pair asymmetry, uncoupled length, skew, dissimilar vias, connector
   launches, and reference discontinuities for differential-to-common-mode
   conversion, and review board-edge proximity, cable launches, slots, long return detours, and floating copper as possible antennas.
5. Use stitching vias or shield connections where they complete a deliberate
   current path and remain outside every exact antenna/module or other
   specialized no-via/copper keepout; do not add decorative via fences.
6. Confirm common-mode choke placement and parasitics from the interface
   specification and reference design.
7. Define the pre-compliance scan, chamber test, current-probe, near-field, or
   conducted-emissions evidence required by the product.

## Evidence

Record each applicable result as `MANUAL_REVIEWED`, `SOLVER_VERIFIED`, or
`MEASUREMENT_VERIFIED` with an on-disk artifact path (preferred) or explicit
operator attestation, plus the exact PCB revision.

Do not claim regulatory certification, CE/FCC pass, pre-compliance pass, or
production PDN sign-off from checklist review alone. Prefer on-disk measurement
or solver artifacts. Free-text claims need the same human attestation path as
high-speed evidence. The review records `UNVERIFIED FOR FABRICATION` when a
required PDN, ESD, or EMC claim lacks its specified evidence. Name the missing
artifact.
