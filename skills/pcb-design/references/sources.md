# Sources and attribution

## Contents

- [Implementation provenance](#implementation-provenance)
- [Engineering-practice source](#engineering-practice-source)
- [Equation families](#equation-families)
- [Power, mixed-signal, BGA, and stackup](#power-mixed-signal-bga-and-stackup)
- [Onboard antennas](#onboard-antennas)
- [Manufacturing and assembly](#manufacturing-and-assembly)

## Implementation provenance

The analytical equations in `scripts/pcb_calc.py` are independently implemented
conventional closed-form engineering approximations. They are not substitutes
for MathWorks products, a fabrication-house field solver, or laboratory
measurement.

## Engineering-practice source

- 田学军，《高速PCB设计经验规则应用实践》，清华大学出版社，2024，
  ISBN 978-7-302-67231-9。

This book was used as a source of candidate heuristic categories and teaching
structure. Its rules were not copied as universal numeric requirements. Each
retained heuristic in this skill is expressed as a governed constraint with
scope, assumptions, tradeoffs, invalidation conditions, and an evidence gate.
The worked example is an original composite example, not a reproduction of a
book design. The reviewed EPUB did not provide a detailed bibliography suitable
for numeric authority, so consequential values must be rebound to primary
device, interface, fabricator, or measurement sources.

## Equation families

Equation-family references and cross-check sources:

- E. Hammerstad and Ø. Jensen, “Accurate Models for Microstrip
  Computer-Aided Design,” IEEE MTT-S International Microwave Symposium Digest,
  1980, pp. 407–409, DOI: `10.1109/MWSYM.1980.1124303`.
- Keysight Technologies, “RF Design Software Learning Kit,” application note
  5992-2079, for an independent commercial-tool description of the
  Hammerstad/Jensen model family.
- AMD/Xilinx, “Signal Integrity,” July 2005, for the first-order cylindrical
  via-inductance screening equation and its limitations in PCB use.

The edge-rate, uniform-trace DC, and skin-depth commands use elementary
propagation, Ohm-law geometry, and classical conductor equations. Their printed
constants and assumptions are part of the result contract; they are screens,
not release evidence.

## Power, mixed-signal, BGA, QFN, thermal, and stackup

- Texas Instruments, **SLYT614**, “Five Steps to a Great PCB Layout for a Step-Down Converter.”
- Texas Instruments, **SNVA021 (AN-1149)**, “Layout Guidelines for Switching Power Supplies.”
- Texas Instruments, **SNVA803**, “Improve DC/DC Regulator EMI with Optimized Power Stage Layout.”
- Texas Instruments, **SLPA005**, “Reducing Ringing Through PCB Layout Techniques.”
- Texas Instruments, **SLVAFJ3**, “Layout Optimization of 4-Switch Buck-Boost Converters (2023)”:
  https://www.ti.com/lit/an/slvafj3/slvafj3.pdf
- Texas Instruments, **SNVA419 (AN-2020)**, “PCB Thermal Design By Insight, Not Hindsight.”
- Texas Instruments, **SLOA122**, “QFN Layout Guidelines (Thermal Pad & Stencil).”
- Texas Instruments, **SPRUIP9**, “AM570x BGA PCB Design”:
  https://www.ti.com/lit/ug/spruip9/spruip9.pdf
- Texas Instruments, **SPRABB3**, “PCB Design Guidelines for 0.5-mm Package-on-Package Applications”:
  https://www.ti.com/lit/an/sprabb3/sprabb3.pdf
- Analog Devices, **MT-031**, “Grounding Data Converters and Solving the Mystery of AGND and DGND”:
  https://www.analog.com/media/en/training-seminars/tutorials/MT-031.pdf
- Analog Devices, **MT-101**, “Decoupling Techniques.”
- Analog Devices, “What are the Basic Guidelines for Layout Design of Mixed Signal PCBs?”:
  https://www.analog.com/en/resources/analog-dialogue/articles/what-are-the-basic-guidelines-for-layout-design-of-mixed-signal-pcbs.html
- Altera / Intel, **AN 574**, “PCB PDN Design Methodology.”
- AMD, **UG863**, “Target Impedance”:
  https://docs.amd.com/r/en-US/ug863-versal-pcb-design/Target-Impedance
- Intel, “IA PCB Stack-up Overview”:
  https://www.intel.com/content/dam/www/public/us/en/documents/white-papers/ia-pcb-stack-up-overview.pdf

## High-speed SI, EMC, ESD & hardware checklists

- Henry W. Ott, *Electromagnetic Compatibility Engineering*, Wiley, 2009.
- Howard W. Johnson & Martin Graham, *High-Speed Digital Design: A Handbook of Black Magic*, Prentice Hall.
- Eric Bogatin, *Signal and Power Integrity — Simplified*, 3rd ed., Pearson.
- Texas Instruments, **SPRAAR7**, “High-Speed Interface Layout Guidelines (2023).”
- Texas Instruments, **SCAA082**, “High-Speed Layout Guidelines.”
- Texas Instruments, **SZZA009**, “PCB Design Guidelines for Reduced EMI.”
- Texas Instruments, **SLVA680**, “ESD Protection Layout Guide.”
- Texas Instruments, **SLVAEX9**, “ESD Packaging and Layout Guide (2022).”
- Texas Instruments, **SPRABN2**, “Processor Schematic Checklist (Power, Boot, Clock, DDR, I2C).”
- Micron Technology, **TN-40-40**, “DDR4 Point-to-Point PCB Design Guide.”
- STMicroelectronics, **AN2867**, “Guidelines for Oscillator Design on STM8AF/AL/S and STM32 MCUs/MPUs.”
- STMicroelectronics, **AN5225**, “Introduction to USB Type-C Power Delivery.”
- Espressif Systems, “ESP32-S3 Hardware Design Guidelines — PCB Layout Design” and “Official Schematic Checklist.”

These are methodology references. Exact component, package, interface, and
fabrication revisions remain the governing sources for a specific board.

## Onboard antennas

- Espressif Systems, “ESP Hardware Design Guidelines — PCB Layout Design,”
  especially the current module-on-base-board placement and PCB-antenna/RF
  layout sections:
  https://docs.espressif.com/projects/esp-hardware-design-guidelines/en/latest/esp32c5/pcb-layout-design.html
- Texas Instruments, AN058 / SWRA161B, “Antenna Selection Guide,” for ground,
  enclosure, matching, VNA, and OTA considerations:
  https://www.ti.com/lit/an/swra161b/swra161b.pdf
- Texas Instruments, AN043 / SWRA117D, “Small Size 2.4 GHz PCB Antenna,” as an
  example of an antenna whose released geometry, ground, and measured reference
  implementation must be treated as a coupled design:
  https://www.ti.com/lit/an/swra117d/swra117d.pdf
- Nordic Semiconductor, nRF52832 Product Specification, “Reference circuitry —
  PCB guidelines,” for RF matching-layout and multilayer keepout guidance:
  https://docs.nordicsemi.com/r/bundle/ps_nrf52832/page/ref_circuitry.html

## Manufacturing and assembly

- IPC Standards: **IPC-2221B/C** (Conductor Spacing / Generic Standard), **IPC-2152** (Current-Carrying Capacity), **IPC-7351** (SMT Land Pattern Density Levels), **IPC-6012** (Qualification & Performance Class 2/3), and **IPC-4761** (Via Protection Types).
- Clyde F. Coombs Jr. & Happy T. Holden, *Printed Circuits Handbook*, McGraw-Hill.
- Chosen PCB Fabricator & Assembler Capability Pages (with JLCPCB Official Capabilities, Controlled Impedance Stackup, and SMT Assembly DFM Checklist included in `manufacturing-dfm-ipc.md` as a clearly labeled reference baseline): verify current trace/space, via drill/annular ring, impedance stackup, silkscreen, and SMD spacing limits before finalizing manufacturing rules.
