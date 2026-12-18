# ESD Protection Layout & Packaging

## Scope and Authority
Use this reference for every external connector, button, exposed test pad, or cable interface (USB, HDMI, Ethernet, audio, SD card, CAN/RS-485, power input) requiring IEC 61000-4-2 ESD or surge protection. Always verify working voltage ($V_{\text{RWM}}$), clamping voltage ($V_C$), capacitance, and compliance level against the protected IC's absolute maximum ratings and interface specification.

*(Primary sources: TI SLVA680 — ESD Protection Layout Guide; TI SLVAEX9 — ESD Packaging and Layout Guide [2022])*

## Clamping Physics & Why Inductance Dominates
During an ESD strike, the peak voltage actually seen at the protected IC pin is:
$$V_{\text{ESD}} = V_{\text{br\_TVS}} + I_{\text{ESD}} \cdot R_{\text{DYN(TVS)}} + (L_2 + L_3)\frac{dI_{\text{ESD}}}{dt}$$
where $L_2$ is the stub inductance from the signal line to the TVS pin and $L_3$ is the TVS ground-return inductance.

- **IEC 61000-4-2 8 kV contact discharge** has $I_{\text{peak}} = 30\text{ A}$ and rise time $t_r = 0.8\text{ ns}$:
  $$\frac{dI_{\text{ESD}}}{dt} \approx \frac{30\text{ A}}{0.8 \times 10^{-9}\text{ s}} \approx 4 \times 10^{10}\text{ A/s}$$
- **Consequence**: Even **`0.25 nH`** of parasitic stub or ground-via inductance adds **`+10 V`** of destructive clamping overshoot! Minimizing $L_2$ and $L_3$ is as critical as choosing the TVS diode itself.

## Placement & Current-Steering Rules
1. **Place TVS directly at the ESD entry point**: Position the TVS as close to the external connector/contact as fabrication and assembly rules allow ($L_1$ minimized).
2. **Maximize separation to the protected IC ($L_4 \gg L_1$)**: Place the protected transceiver/MCU farther inboard so the trace inductance $L_4$ between the TVS and IC steers surge current preferentially through the low-impedance TVS clamp rather than into the IC's internal ESD cells.
3. **Unprotected-path keep-out**: Never route sensitive or already-protected traces parallel or adjacent to the raw unprotected trace between the connector and the TVS (including on inner layers around any vias in that segment), to prevent radiated/inductive ESD coupling bypassing the TVS.
4. **Clean trace geometry**: Use straight traces or curved / `<= 45°` corners on ESD-carrying traces; avoid sharp 90° corners.

## Flow-Through Routing ($L_2 = 0$) & Low-Inductance GND Return ($L_3$)
- **Zero-stub flow-through routing**: Route the signal directly from the connector pad **through** the TVS protection pad and onward to the IC (`L_2 = 0`). Avoid T-stubs or vias between the connector and the TVS diode.
- **Direct GND plane & stitching**: Connect the TVS ground pad directly into a top-layer GND copper flood stitched to internal GND planes with multiple short vias (e.g., `4×` stitching vias near a grounded chassis/mounting screw).
- **Via geometry for lowest $L_3$**:
  - Maximize TVS ground via pad and drill diameters (reduces skin-effect impedance) and connect to **all** available GND planes.
  - If using via-in-pad on fine-pitch ESD packages (example `0.4 mm` BGA GND via: `0.254 mm / 10 mil` pad, `0.152 mm / 6 mil` drill, `0.10 mm / 4 mil` clearance), fill with **non-conductive epoxy** rather than conductive filler (preserves inner plated-barrel skin-effect surface) and cap/plate over the pad.

## Package Selection & High-Speed Capacitance Budget
Choose flow-through packages (DFN/USON/SON) over legacy stubbed SOT-23 packages for high-speed differential pairs to preserve impedance continuity and minimize $L_2$:

| Interface Speed Class | Target ESD Capacitance ($C_{IO}$) | Reference Package / Part Examples *(TI SLVAEX9)* |
| --- | --- | --- |
| **SuperSpeed (USB 3.x, HDMI 2.x, PCIe, DP)** | **`<= 0.13–0.5 pF`** | 0201 2-pin SON (`0.6 × 0.3 mm`): `TPD1E0B04` (`0.13 pF`, 8 kV), `TPD1E01B04` (`0.18 pF`, 15 kV), `TPD1E05U06` (`0.4 pF`, 12 kV), `TPD1E04U04` (`0.5 pF`, 16 kV); 4-pin SON (`0.8 × 0.8 mm`): `TPD4E110` (`0.5 pF`, 12 kV) |
| **High-Speed (USB 2.0 HS, 100M/1G Ethernet)** | **`<= 0.5–1.5 pF`** | `TPD2EUSB30` / `TPD2E009` (`0.7 pF`, 8 kV), `TPD2E2U06` (`1.5 pF`, 25 kV) |
| **Low-Speed I/O, Buttons, Power (VBUS/CC/SBU)** | **`2.5–100+ pF`** (surge energy priority) | 3-pin SOT-23: `ESD752` (`2.5 pF`, ±24 V, 30 kV), `TSM36A` (`90 pF`, 36 V, 30 kV); USB-C VBUS TVS + OVP IC per `protocol-profiles.md` |

## Verification Checklist
1. Confirm every exposed external signal/power pin has TVS placement immediately at the connector before any branch, filter, or IC.
2. Verify zero T-stubs (`L_2 = 0`) on high-speed flow-through TVS pads and confirm `0` unprotected-to-protected trace parallelism.
3. Verify TVS GND pad connects directly to GND plane via multiple short, wide-drill stitching vias (`L_3` minimized) with a clean return path to chassis/connector shield.
