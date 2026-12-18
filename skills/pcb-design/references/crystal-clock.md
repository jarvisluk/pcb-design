# Crystal and Clock Layout Guidelines

## When to Apply
Apply these rules to every passive crystal or ceramic resonator connected between an MCU/IC oscillator pin pair (`XTAL_IN`/`XTAL_OUT`, `OSC_IN`/`OSC_OUT`, `HSE_IN`/`HSE_OUT`, `XIN`/`XOUT`).

For active oscillators or high-speed clock buffers whose edge rate, length, fanout, or impedance makes the trace behave as a transmission line, also apply `impedance-and-vias.md` and `protocol-profiles.md`.

## Placement & Routing Checklist
Do not rely on universal guesses—pull exact limits from the MCU/IC oscillator layout app note and crystal datasheet first:

- **Tight Loop Area**: Place the crystal and both load capacitors on the **same board side** immediately adjacent to the MCU oscillator pins (typically `< 5–8 mm` / `< 200–300 mil` from pins, load caps `< 3–4 mm` from crystal pads).
- **Zero Vias on Crystal Nets**: Keep `XIN`/`XOUT` traces on the component layer with `0` vias whenever possible; minimize trace length and keep both traces short and symmetric.
- **Load Capacitance & Startup Margin Math** *(ST AN2867)*:
  - Account for pin + PCB stray capacitance ($C_s \approx 2\text{--}5\,\text{pF}$):
    $$C_{L1} = C_{L2} \approx 2(C_L - C_s)$$
  - **Gain Margin (`>= 5` mandatory)**:
    $$\text{Gain Margin} = \frac{g_m}{g_{m,\text{crit}}} \ge 5, \qquad g_{m,\text{crit}} = 4\cdot(\text{ESR} + R_{\text{Ext}})\cdot(2\pi F)^2\cdot(C_0 + C_L)^2$$
  - **Drive Level ($DL \le DL_{\max}$)**:
    $$DL = \text{ESR}\cdot I_Q^2, \qquad \text{ESR} = R_m\left(1 + \frac{C_0}{C_L}\right)^2, \qquad I_{Q,\max,\text{PP}} = 2\sqrt{\frac{2\cdot DL_{\max}}{\text{ESR}}}$$
    When verifying by oscilloscope voltage swing: $DL = \frac{1}{2}\,\text{ESR}\cdot(\pi F C_{\text{tot}})^2 V_{\text{pp}}^2$ where $C_{\text{tot}} = C_{L1} + C_s/2 + C_{\text{probe}}$ (use an active probe with $C_{\text{probe}} \le 1\text{ pF}$ for MHz HSE, $\le 0.1\text{ pF}$ for 32.768 kHz LSE).
  - **External damping resistor ($R_{\text{Ext}}$)**: Initial estimate $R_{\text{Ext}} = \frac{1}{2\pi F C_{L2}}$ (set to `0 Ω` if $DL < DL_{\text{crystal}}$; **not recommended for 32.768 kHz LSE**).
  - **Feedback resistor ($R_F$, when external)**: `10–25 MΩ` (32.768 kHz), `5–10 MΩ` (1 MHz), `1–5 MΩ` (10 MHz), `470 kΩ–5 MΩ` (20 MHz).
  - **Frequency accuracy budget**: $\text{PPM}_{\text{Budget}} = \text{PPM}_{\text{crystal}} + \Delta C_L \cdot \text{Pullability}_{\text{crystal}}$.
- **Ground Reference, Guarding & Moisture**: Follow the silicon vendor's exact policy—use a local unbroken GND plane on the adjacent layer, a GND guard ring around the crystal with short $V_{SS}$ returns, and **no unrelated signal or switching power traces routed underneath or beside** the crystal loop (for high-impedance 32.768 kHz LSE crystals, apply conformal coating in humid environments; e.g., Espressif ESP32-S3 also specifies `>= 2.0 mm` crystal-to-clock-pin clearance with `0` vias and dense GND stitching).
- **Aggressor Isolation**: Keep switching power nodes (`SW`), high-current inductors, RF feeds, and fast digital buses well away from the crystal and its load capacitors.

## Mandatory Pre-Release Review
Geometry checks alone do not prove oscillator startup margin. Before release, verify:
1. Symbol-to-footprint pin mapping (especially 4-pin SMD crystals: verify which two diagonal pins are active vs. grounded lid/case pads).
2. Effective load capacitance, ESR, drive level, and startup margin across voltage and temperature.
3. No probe/test-point capacitive loading on `XIN`/`XOUT` (if probing, use an active low-capacitance probe on `XOUT` or a buffered clock-output pin).
