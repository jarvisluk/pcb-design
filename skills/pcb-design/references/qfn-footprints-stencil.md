# QFN Footprints, Thermal Pads & Stencil Design

## Scope and Authority
Use this reference whenever designing or auditing QFN, DFN, SON, or other bottom-terminated exposed-pad (EP) packages. Always start from the exact package drawing and land-pattern table in the component datasheet; apply these rules to prevent solder bridging, package floating/tilting, excessive thermal-pad voiding, and solder wicking.

*(Primary sources: TI SLOA122 — QFN Layout Guidelines; IPC-7351)*

## Thermal Pad & Perimeter Finger Pads
- **Thermal pad definition**: Use a **solder-mask-defined (SMD)** exposed copper thermal pad matching the datasheet exposed-pad dimensions (e.g., `5.1 × 5.1 mm` for a 44-pin RGZ package) and tie it to as large a top, inner, and bottom copper heat-spreading plane as electrical/EMI constraints allow.
- **Perimeter finger pads**:
  - Use **rounded inner pad ends** to reduce solder-bridging risk between adjacent fine-pitch leads (example for `0.50 mm` pitch RGZ: `0.28 mm` width, `R0.14 mm` inner radius, `0.725 mm` length).
  - Maintain a clean solder-mask web/dam around perimeter pads (e.g., `0.07 mm` mask dam on `0.50 mm` pitch; verify against the target fab's minimum solder-mask bridge rule in `manufacturing-dfm-ipc.md`).
- **Courtyard & density**: Follow IPC-7351 Density Level B (`>= 0.25 mm` courtyard excess) by default unless high-density assembly requires Level C (`>= 0.10 mm`) or rugged/hand-rework requires Level A (`>= 0.50 mm`).

## Stencil Aperture Segmentation (Window-Pane Rule)
- **Mandatory cross-hatching**: Never use a single 1:1 full-pad paste opening on a QFN exposed thermal pad—excessive paste causes the package to float on molten solder, lifting perimeter leads (opens) or squeezing solder out into perimeter bridges (shorts).
- **Window-pane segmentation**: Divide the thermal-pad stencil aperture into a symmetric grid separated by `>= 0.3 mm` stencil/mask webs, targeting **`50%–75%` paste area coverage** (example for a `5.1 × 5.1 mm` RGZ pad on a `0.125 mm` stencil: `3 × 3` array of `1.45 × 1.45 mm` openings with `0.3 mm` webs = `73%` coverage).
- **Paste & inspection**: Use **Type 3 or finer** solder paste. For thermal/mechanical qualification on a `0.127 mm` stencil, X-ray verify **`>= 50%` soldered area (`< 50%` voiding)** under the thermal pad.

## Thermal Vias in QFN Exposed Pads (Wicking & Voiding Control)
- **Drill & pitch**: Use finished drill **`<= 0.30 mm` (`12 mil`)** on a **`1.0 mm` pitch** grid directly inside the thermal pad.
- **Plane connection**: Connect thermal vias to inner and bottom copper planes with **solid 360° copper (no thermal-relief spokes)**, and leave a `0.05 mm` exposed copper ring around the vias on the bottom plane.
- **Do NOT tent thermal vias with solder mask**: Tenting/covering thermal vias with solder mask traps outgassing flux volatiles during reflow and causes **excessive solder voiding** under the thermal pad.
- **Plugging vs. external vias**:
  - Via plugging/capping (POFV / IPC-4761 Type VII) eliminates wicking but adds fabrication cost and is not strictly required when thermal via drills are `<= 0.30 mm` on standard `1.6 mm` boards.
  - On thin PCBs or when via drills must exceed `0.30 mm`, either specify filled-and-capped POFV vias or move the thermal via array outside the exposed pad (`1.0 mm` pitch) into the surrounding copper pour.

## Verification Checklist
1. Verify footprint thermal-pad dimensions, pin-1 chamfer/orientation, and perimeter pad width/length against the exact package drawing (top-view vs. bottom-view verified).
2. Inspect the paste-mask Gerber layer to confirm window-pane segmentation (`50%–75%` area coverage, `>= 0.3 mm` webs).
3. Inspect the drill and bottom solder-mask layers to verify thermal via drills `<= 0.30 mm`, `~1.0 mm` pitch, untented (or explicitly quoted as filled-and-capped POFV), and solid 360° inner/bottom plane ties.
