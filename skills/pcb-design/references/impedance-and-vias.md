# Analytical impedance and via estimates

## Contents

- Confidence and inputs
- Microstrip
- Differential microstrip
- Delay
- Via estimates
- Escalation limits

## Confidence and inputs

The bundled calculator provides first-order closed-form estimates. Required inputs:

- dielectric constant at a relevant frequency;
- finished dielectric height from trace to reference plane;
- finished trace width and copper thickness;
- edge-to-edge pair spacing;
- finished via drill, board thickness, and unused stub length.

Soldermask, copper roughness, trapezoidal etch, resin content, local glass weave, plated thickness, and frequency dispersion can shift results. Use the fabricator's field-solver output for production impedance coupons.

Reject nonphysical dimensions. Keep copper thickness below the trace-to-plane
distance for microstrip and below the nearest-plane distance for symmetric
stripline. Treat geometries near a model-domain boundary as solver-required.

## Microstrip

The calculator uses a conventional quasi-static closed-form microstrip approximation with a finite-thickness width correction. It reports:

- effective dielectric constant;
- estimated characteristic impedance;
- propagation delay in ps/mm.

The approximation is useful for initial geometry and cross-checking. Use the
fabricator's field-solver output for production impedance coupons.

The microstrip implementation follows the quasi-static Hammerstad/Jensen model
family with a finite-thickness width correction. It does not implement the
frequency-dispersion, conductor-loss, or dielectric-loss extensions.

## Differential microstrip

The differential estimate applies an empirical edge-coupling correction to twice the single-ended impedance. It assumes:

- identical traces;
- constant edge-to-edge spacing;
- one continuous reference plane;
- no nearby aggressor copper or plane void;
- uniform cross-section.

Breakouts, bends, vias, connector launches, and reference changes require separate review.

## Delay

Propagation delay is estimated from effective dielectric constant:

`delay ≈ sqrt(effective_Dk) / c`

Use the same delay model for both pair members, and establish uniform impedance with an unbroken return path before tuning delay. Place phase-tuning meanders in open, well-referenced straight runs close to the skew source using smooth arcs or 135-degree bends with `>= 3W` spacing between adjacent turns, targeting the interface's engineering skew window (e.g., `<= ±0.125 mm / 5 mil` for USB 3.x intra-pair skew) to preserve differential coupling and impedance continuity.

## Via estimates

The calculator reports:

- a first-order barrel inductance estimate: $L \approx 5.08\,h\left[\ln\left(\frac{4h}{d}\right) + 1\right]\text{ nH}$ (where $h$ is via length and $d$ is barrel diameter in inches; typical via capacitance is `~0.4–0.53 pF`, adding `~9–27.5 ps` delay on a `50 Ω` line — *Howard Johnson*);
- quarter-wave stub resonance estimate;
- wavelength in the dielectric at the specified frequency;
- return-via spacing as a fraction of wavelength.

Interpret these as screening values. Pad, antipad, plane sequence, backdrilling, connector launch, and return-via geometry dominate real via S-parameters.

### High-Speed Via & Fiberglass Weave Rules *(TI SPRAAR7, 2023)*
- **Stub length**: Keep unused via stubs **`< 15 mil` (`0.38 mm`)** on multi-gigabit differential pairs; longer stubs require back-drilling or blind/buried vias.
- **Antipad & non-functional pads**: Use **`>= 30 mil` (`0.76 mm`)** antipad diameter on all reference layers and remove all non-functional/unconnected inner pads on high-speed vias to minimize parasitic capacitance.
- **Symmetric GND return vias**: Equalize via count and spacing on both legs of a differential pair, and place symmetric GND stitching vias within **`<= 200 mil` (`5.08 mm`)** center-to-center (ideally `<= 50–100 mil`) of signal transition vias whenever changing ground reference layers.
- **Automated via-topology checks**: Audit these rules post-DRC with `scripts/pcb_geom_check.py` (`diff_pair_via_asymmetry`, `signal_via_count_limit`, `gnd_stitching_via_distance`, `single_layer_via_stub`, and optional `power_plane_via_transition` when `pours`/`planes` are exported).
- **Fiberglass weave skew mitigation & lockstep symmetry**: E-glass ($\varepsilon_r \approx 6$) vs. epoxy resin ($\varepsilon_r \approx 3$) creates intra-pair skew when one leg runs over glass and the other over resin. Mitigate by preferring tighter weaves (`7628` best, `2116` better, `1080` worst), routing pairs at `10°–35°` (or zig-zag), or rotating the PCB panel image `10°–35°`. When using oblique `10°–35°` routing, **both `P` and `N` legs (and all sibling lanes in a multi-lane bundle) must angle in lockstep together** with unified corner style—never angle one leg while leaving its partner straight (enforced by `pcb_geom_check.py`'s `bad_angle` `asymmetric_diff_oblique_bend` check).

Select the via screening frequency from the recorded edge spectrum or formal
compliance bandwidth. Do not choose a convenient frequency merely to obtain a
preferred return-via rating.

## Escalation limits

Use a field/S-parameter solver when any applies:

- multi-gigabit serial link;
- dense differential via transition;
- backdrilling or blind/buried microvias;
- large connector or BGA launch discontinuity;
- nonuniform or asymmetric cross-section;
- broadside coupling;
- coplanar waveguide with complex ground geometry;
- insertion loss, return loss, crosstalk, or eye-mask compliance is required;
- analytical result is near the tolerance boundary.
