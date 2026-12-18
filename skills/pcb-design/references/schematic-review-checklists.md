# Pre-Layout Schematic Review Checklists

## Scope and Authority
Run this structured schematic audit **before** starting PCB placement or layout. Fixing a missing pull-up, wrong strapping state, reversed USB-C CC resistor, or improper DDR termination in the schematic costs seconds; discovering it after fabrication costs a board spin. Always verify device-specific pinouts, voltage domains, and power sequences against the exact silicon datasheet and vendor checklist.

*(Primary sources: TI SPRABN2 — Processor Schematic Checklist; Espressif Official Schematic Checklist; ST AN5225 — Introduction to USB Type-C Power Delivery)*

## 1. Power Rails, Sequencing & Decoupling
- **Supply headroom**: Verify regulator/LDO output current comfortably exceeds peak system load (e.g., Espressif Wi-Fi/BLE MCUs require a `3.3 V` rail rated `>= 500 mA` peak).
- **Entry protection & bulk**: Place an ESD/TVS diode + bulk capacitor (`>= 10 µF`) at the main power entry.
- **Per-domain decoupling & filtering**:
  - Populate local `0.1 µF` ceramic decoupling directly at every CPU, RTC, analog, and I/O supply pin pair (`VDD3P3_CPU`, `VDD3P3_RTC`, etc.), plus `1 µF` at flash/SPI supply (`VDD_SPI`).
  - For sensitive RF/analog domains (e.g., `VDD3P3`), include the vendor's `10 µF + 0.1 µF + LC/CLC` filter with inductor current rating `>= 500 mA`.
- **Power-up & reset (`EN` / `nRST` / POR)**:
  - Ensure reset/enable (`CHIP_EN` / `PORz`) stays asserted low until all core and I/O supply rails stabilize (`V_IL_nRST = -0.3` to `0.25 × V_DD` on ESP32-family).
  - Keep reset traces short and add the datasheet-recommended RC delay or voltage supervisor; never leave a reset pin floating.

## 2. Boot Mode, Strapping Pins & Debug Interfaces
- **Boot strapping setup & hold**: Verify every strapping pin satisfies datasheet setup/hold windows after reset release (e.g., `t_SU >= 0 ms`, `t_H >= 3 ms` after `CHIP_EN` high on ESP32-C3).
- **Avoid capacitive loading on straps**: Never attach large filter capacitors to boot-strapping pins (e.g., `GPIO9` on ESP32-C3; use a clean pull-up and verify normal-boot vs. download-boot combinations such as `GPIO2=1, GPIO9=1` for SPI Boot vs. `GPIO2=1, GPIO8=1, GPIO9=0` for Joint Download Boot).
- **Debug / UART / SPI hygiene**:
  - Add series damping resistors where required by the vendor (e.g., `499 Ω` series resistor on `U0TXD`, series resistor or ferrite bead + shunt C footprint on `SPI_CLK` for EMI suppression).
  - Ensure JTAG/SWD and UART test pads or headers have unambiguous pin-1 orientation and level-compatible pull-ups.
- **Unused pins**: Never leave high-Z digital inputs floating—assign external pull-up/pull-down resistors (or confirmed internal pulls / output-low firmware defaults) per the MCU datasheet and TI SZZA009.

## 3. USB Type-C & Power Delivery (ST AN5225)
- **UFP (Sink) `CC1`/`CC2` resistors**: Populate **two separate `5.1 kΩ` pull-downs to GND** (one on `CC1`, one on `CC2`—never tie `CC1` and `CC2` together!). Use `±10%` tolerance (`max 2.04 V`) when sensing source current capability (`vRd-USB`: `0.25–0.61 V`, `vRd-1.5A`: `0.70–1.16 V`, `vRd-3.0A`: `1.31–2.04 V`; `±20%` allowed only if no power detection).
- **DFP (Source) `Rp` pull-ups**:
  - Default USB (`500/900 mA`): `56 kΩ ±20%` (`±5%` in A-to-C/captive cables) to `4.75–5.5 V`, or `36 kΩ ±20%` to `3.3 V ±5%`.
  - `1.5 A @ 5 V`: `22 kΩ ±5%` (to 5 V) or `12 kΩ ±5%` (to 3.3 V).
  - `3.0 A @ 5 V`: `10 kΩ ±5%` (to 5 V) or `4.7 kΩ ±5%` (to 3.3 V).
- **Dead-battery mode**: Unpowered PD sinks must expose `Rd = 5.1 kΩ` (or dead-battery clamp); externally short `DBCC1`/`DBCC2` to `CC1`/`CC2` where required by the PD controller so `> 1 V` enables internal pull-down until powered handover without dropping `Rd`.
- **VBUS / VCONN protection**: Rate sink VBUS protection for `20 V DC` at rated cable current (`3 A` or `5 A`) using appropriate TVS + OVP IC (e.g., `ESDA25P35-1U1M` + `TCPP01-M12` / `TCPP03-M20`); protect `CC`/`SBU` for 20 V short-to-VBUS tolerance where PD > 5 V is supported. Provide `5 V` (`~1 A`) `VCONN` on SRC/DRP ports supporting `> 3 A` or USB 3.x active cables.

## 4. Clocks, Memory & RF Schematic Checks
- **Crystals**: Verify load-cap math, gain margin (`>= 5` per `crystal-clock.md`), and RTC 32.768 kHz ESR limit (e.g., `ESR <= 70 kΩ`, optional `5–10 MΩ` bias resistor unpopulated by default on ESP32-family). Confirm 4-pin SMD crystal diagonal active vs. lid-ground pins.
- **DDR3 / DDR4 termination & `VREF` (TI SPRABN2 & Micron TN-40-40)**:
  - Single x16 DDR3 point-to-point typically needs no `VTT`; multi-device fly-by Addr/Ctrl uses a `VTT` regulator (`30–39 Ω` or `47 Ω` to `VTT`).
  - **Never terminate `DDR_RESET` to `VTT`** (connect directly); do not terminate `DDR_CKE` to `VTT` if the `VTT` regulator actively discharges when disabled.
  - Terminate differential clocks (`CK_t`/`CK_c`) per memory datasheet (e.g., AC termination to `VDD`/`VDDS_DDR`), populate `ZQ = 240 Ω ±1%`, and when no `VTT` exists, generate `VREF` via a `10 kΩ 1%` precision resistor divider decoupled to GND/VDD.
- **RF matching**: Always reserve a 3-element `CLC` / `π`-matching footprint (`0201` or `0402`) immediately at the RF pin (e.g., ESP32-C3 starting values `C11 = 1.2–1.8 pF`, `L2 = 2.0–3.0 nH`, `C12 = 1.8–1.2 pF`, targeting $S_{11} \approx 35 + j0\,\Omega$ and $S_{21} < -35\text{ dB}$ at 4.8 & 7.2 GHz) plus a second matching network at the antenna feed if needed.
