# Crystal and Clock Layout Guidelines

## When to Apply
Apply these rules to every passive crystal or ceramic resonator connected between an MCU/IC oscillator pin pair (`XTAL_IN`/`XTAL_OUT`, `OSC_IN`/`OSC_OUT`, `HSE_IN`/`HSE_OUT`, `XIN`/`XOUT`).

For active oscillators or high-speed clock buffers whose edge rate, length, fanout, or impedance makes the trace behave as a transmission line, also apply `impedance-and-vias.md` and `protocol-profiles.md`.

## Placement & Routing Checklist
Do not rely on universal guesses—pull exact limits from the MCU/IC oscillator layout app note and crystal datasheet first:

- **Tight Loop Area**: Place the crystal and both load capacitors on the **same board side** immediately adjacent to the MCU oscillator pins (typically `< 5–8 mm` / `< 200–300 mil` from pins, load caps `< 3–4 mm` from crystal pads).
- **Zero Vias on Crystal Nets**: Keep `XIN`/`XOUT` traces on the component layer with `0` vias whenever possible; minimize trace length and keep both traces short and symmetric.
- **Load Capacitance Math**: Account for pin + PCB stray capacitance ($C_{\text{stray}} \approx 2\text{--}5\,\text{pF}$):
  $$C_1 = C_2 \approx 2(C_L - C_{\text{stray}})$$
  Verify crystal ESR, drive level ($P_D \le P_{\text{max}}$), and negative-resistance startup margin ($\ge 3\text{--}5\times \text{ESR}$). Add a series damping resistor if required by the IC vendor.
- **Ground Reference & Guarding**: Follow the silicon vendor's exact policy—either a local unbroken ground island tied directly to the MCU oscillator GND pin (for low-power 32.768 kHz / sensitive Pierce loops) or a solid adjacent reference plane, with **no unrelated signal or switching power traces routed underneath or beside** the crystal loop.
- **Aggressor Isolation**: Keep switching power nodes (`SW`), high-current inductors, RF feeds, and fast digital buses well away from the crystal and its load capacitors.

## Mandatory Pre-Release Review
Geometry checks alone do not prove oscillator startup margin. Before release, verify:
1. Symbol-to-footprint pin mapping (especially 4-pin SMD crystals: verify which two diagonal pins are active vs. grounded lid/case pads).
2. Effective load capacitance, ESR, drive level, and startup margin across voltage and temperature.
3. No probe/test-point capacitive loading on `XIN`/`XOUT` (if probing, use an active low-capacitance probe on `XOUT` or a buffered clock-output pin).
