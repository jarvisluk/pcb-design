#!/usr/bin/env python3
"""Unit tests for skills/pcb-design/scripts/adapters/easyeda_pro.py."""

from __future__ import annotations

import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
ADAPTER_DIR = REPO_ROOT / "skills" / "pcb-design" / "scripts"
ADAPTER_SCRIPT = ADAPTER_DIR / "adapters" / "easyeda_pro.py"
if str(ADAPTER_DIR) not in sys.path:
    sys.path.insert(0, str(ADAPTER_DIR))

from adapters.easyeda_pro import (  # noqa: E402
    MIL_TO_MM,
    canonical_layer,
    easyeda_layer_id,
    normalize_pcb_payload,
    normalize_sch_payload,
)


class EasyEdaProAdapterTests(unittest.TestCase):
    def test_layer_helpers(self) -> None:
        self.assertEqual(canonical_layer(1), "Top")
        self.assertEqual(canonical_layer("2"), "Bottom")
        self.assertEqual(canonical_layer(3), "TopSilkLayer")
        self.assertEqual(canonical_layer(15), "In1.Cu")
        self.assertEqual(canonical_layer(None), "UNKNOWN")
        self.assertEqual(canonical_layer("CustomLayer"), "CustomLayer")

        self.assertEqual(easyeda_layer_id("F.Cu"), 1)
        self.assertEqual(easyeda_layer_id("bottom"), 2)
        self.assertEqual(easyeda_layer_id("Edge.Cuts"), 11)
        self.assertEqual(easyeda_layer_id("in2.cu"), 16)
        self.assertEqual(easyeda_layer_id(4), 4)
        with self.assertRaises(ValueError):
            easyeda_layer_id("NO_SUCH_LAYER")

    def test_mil_to_mm_conversion_and_envelope_unwrap(self) -> None:
        raw = {
            "result": {
                "lines": [
                    {
                        "id": "L1",
                        "net": "CLK",
                        "layer": 1,
                        "startX": 0,
                        "startY": 0,
                        "endX": 1000,
                        "endY": 500,
                        "lineWidth": 10,
                    },
                    {
                        "id": "S1",
                        "layer": 3,
                        "sx": 100,
                        "sy": 200,
                        "ex": 300,
                        "ey": 200,
                        "w": 6,
                    },
                    {
                        "id": "O1",
                        "layer": 11,
                        "sx": 0,
                        "sy": 0,
                        "ex": 2000,
                        "ey": 1000,
                    },
                ],
                "vias": [
                    {
                        "id": "V1",
                        "net": "GND",
                        "x": 500,
                        "y": 500,
                        "diameter": 24,
                        "holeDiameter": 12,
                        "viaType": "through",
                    },
                    {"id": "V_NONET", "net": "", "x": 10, "y": 10, "d": 20, "hole": 10},
                ],
                "pours": [
                    {
                        "id": "PR1",
                        "net": "GND",
                        "layer": 2,
                        "polygon": [[0, 0], [2000, 0], [2000, 1000], [0, 1000]],
                    }
                ],
                "components": [
                    {"ref": "U1", "value": "MCU", "layer": 1, "x": 500, "y": 500, "rotation": 90}
                ],
            }
        }
        out = normalize_pcb_payload(raw, units="mm")
        self.assertEqual(out["units"], "mm")
        self.assertEqual(out["source"], {"eda": "easyeda-pro"})
        self.assertEqual(len(out["tracks"]), 1)
        self.assertAlmostEqual(out["tracks"][0]["ex"], round(1000 * MIL_TO_MM, 4))
        self.assertAlmostEqual(out["tracks"][0]["ey"], round(500 * MIL_TO_MM, 4))
        self.assertAlmostEqual(out["tracks"][0]["w"], round(10 * MIL_TO_MM, 4))
        self.assertEqual(out["tracks"][0]["layer"], "Top")

        self.assertEqual(len(out["silk_lines"]), 1)
        self.assertEqual(out["silk_lines"][0]["layer"], "TopSilkLayer")
        self.assertEqual(len(out["vias"]), 1)
        self.assertAlmostEqual(out["vias"][0]["d"], round(24 * MIL_TO_MM, 4))
        self.assertAlmostEqual(out["vias"][0]["hole"], round(12 * MIL_TO_MM, 4))
        self.assertEqual(
            out["board_outline"],
            {"bbox": [0.0, 0.0, round(2000 * MIL_TO_MM, 4), round(1000 * MIL_TO_MM, 4)]},
        )
        self.assertEqual(out["layer_count"], 2)

        out_mil = normalize_pcb_payload(raw, units="mil")
        self.assertEqual(out_mil["units"], "mil")
        self.assertEqual(out_mil["tracks"][0]["ex"], 1000.0)
        self.assertEqual(out_mil["tracks"][0]["w"], 10.0)

    def test_rotated_pad_preserves_unrotated_dimensions(self) -> None:
        raw = {
            "pads": [
                {
                    "id": "P90",
                    "net": "SIG",
                    "layer": 1,
                    "x": 100,
                    "y": 200,
                    "pad": ["RECT", 100, 40],
                    "rotation": 90,
                    "comp": "R1",
                    "num": "1",
                },
                {
                    "id": "P270",
                    "net": "SIG",
                    "layer": 1,
                    "x": 200,
                    "y": 200,
                    "pad": ["OVAL", 80, 30],
                    "rotation": -90,
                    "comp": "R1",
                    "num": "2",
                },
                {
                    "id": "P85",
                    "net": "SIG",
                    "layer": 1,
                    "x": 300,
                    "y": 200,
                    "w": 60,
                    "h": 20,
                    "rotation": 85,
                    "shape": "POLYGON",
                },
            ]
        }
        out = normalize_pcb_payload(raw, units="mm")
        p90, p270, p85 = out["pads"]

        # Must NOT swap w and h for 90 / 270 / near-90 degree rotations
        self.assertAlmostEqual(p90["w"], round(100 * MIL_TO_MM, 4))
        self.assertAlmostEqual(p90["h"], round(40 * MIL_TO_MM, 4))
        self.assertEqual(p90["rotation"], 90.0)
        self.assertEqual(p90["shape"], "rect")

        self.assertAlmostEqual(p270["w"], round(80 * MIL_TO_MM, 4))
        self.assertAlmostEqual(p270["h"], round(30 * MIL_TO_MM, 4))
        self.assertEqual(p270["rotation"], 270.0)
        self.assertEqual(p270["shape"], "oval")

        self.assertAlmostEqual(p85["w"], round(60 * MIL_TO_MM, 4))
        self.assertAlmostEqual(p85["h"], round(20 * MIL_TO_MM, 4))
        self.assertEqual(p85["rotation"], 85.0)
        self.assertEqual(p85["shape"], "polygon")

    def test_pad_shape_and_solder_mask_expansion(self) -> None:
        raw = {
            "pads": [
                {
                    "id": "P1",
                    "layer": 1,
                    "x": 0,
                    "y": 0,
                    "pad": ["ELLIPSE", 50],
                    "solderMaskExpansion": 4,
                },
                {
                    "id": "P2",
                    "layer": 1,
                    "x": 100,
                    "y": 0,
                    "pad": ["ROUND", 40, 40],
                    "solder_mask_expansion": 2.5,
                },
                {
                    "id": "P3",
                    "layer": 1,
                    "x": 200,
                    "y": 0,
                    "w": 30,
                    "h": 30,
                },
            ]
        }
        out_mm = normalize_pcb_payload(raw, units="mm")
        p1, p2, p3 = out_mm["pads"]
        self.assertEqual(p1["shape"], "ellipse")
        self.assertAlmostEqual(p1["w"], round(50 * MIL_TO_MM, 4))
        self.assertAlmostEqual(p1["h"], round(50 * MIL_TO_MM, 4))
        self.assertAlmostEqual(p1["solderMaskExpansion"], round(4 * MIL_TO_MM, 4))

        self.assertEqual(p2["shape"], "round")
        self.assertAlmostEqual(p2["solderMaskExpansion"], round(2.5 * MIL_TO_MM, 4))

        self.assertNotIn("shape", p3)
        self.assertNotIn("solderMaskExpansion", p3)

        out_mil = normalize_pcb_payload(raw, units="mil")
        self.assertEqual(out_mil["pads"][0]["solderMaskExpansion"], 4.0)

    def test_layer_count_explicit_and_inferred(self) -> None:
        self.assertEqual(
            normalize_pcb_payload({"layer_count": 6, "tracks": [{"net": "A", "layer": 1}]})["layer_count"],
            6,
        )
        self.assertEqual(
            normalize_pcb_payload({"num_layers": 4, "tracks": []})["layer_count"],
            4,
        )
        self.assertEqual(
            normalize_pcb_payload({"copper_layers": 8, "tracks": []})["layer_count"],
            8,
        )
        # Inferred 2-layer from Top + Bottom
        self.assertEqual(
            normalize_pcb_payload(
                {"tracks": [{"net": "A", "layer": 1}, {"net": "B", "layer": 2}]}
            )["layer_count"],
            2,
        )
        # Inferred 4-layer from inner copper layer In2.Cu
        self.assertEqual(
            normalize_pcb_payload(
                {"tracks": [{"net": "A", "layer": 1}, {"net": "B", "layer": 16}]}
            )["layer_count"],
            4,
        )
        # Inferred 1-layer when only Top is present
        self.assertEqual(
            normalize_pcb_payload({"tracks": [{"net": "A", "layer": 1}]})["layer_count"],
            1,
        )
        # Omitted when no copper layers exist
        self.assertNotIn("layer_count", normalize_pcb_payload({"tracks": []}))

    def test_diff_pairs_width_and_spacing_passthrough(self) -> None:
        raw = {
            "diffPairs": [
                {
                    "name": "USB",
                    "positiveNet": "USB_DP",
                    "negativeNet": "USB_DN",
                    "width": 10,
                    "spacing": 6,
                },
                {
                    "name": "ETH",
                    "pos": "ETH_P",
                    "neg": "ETH_N",
                    "traceWidth": 8,
                    "gap": 5,
                },
                {"name": "SIMPLE", "pos": "A_P", "neg": "A_N"},
                {"name": "INCOMPLETE", "pos": "ONLY_P"},
            ]
        }
        out_mm = normalize_pcb_payload(raw, units="mm")
        self.assertEqual(len(out_mm["diffPairs"]), 3)
        usb, eth, simple = out_mm["diffPairs"]
        self.assertEqual(usb["pos"], "USB_DP")
        self.assertEqual(usb["neg"], "USB_DN")
        self.assertAlmostEqual(usb["width"], round(10 * MIL_TO_MM, 4))
        self.assertAlmostEqual(usb["spacing"], round(6 * MIL_TO_MM, 4))

        self.assertAlmostEqual(eth["width"], round(8 * MIL_TO_MM, 4))
        self.assertAlmostEqual(eth["spacing"], round(5 * MIL_TO_MM, 4))

        self.assertNotIn("width", simple)
        self.assertNotIn("spacing", simple)

        out_mil = normalize_pcb_payload(raw, units="mil")
        self.assertEqual(out_mil["diffPairs"][0]["width"], 10.0)
        self.assertEqual(out_mil["diffPairs"][0]["spacing"], 6.0)

    def test_silkscreen_designator_attributes_vs_free_strings(self) -> None:
        raw = {
            "attributes": [
                {
                    "id": "A1",
                    "key": "Designator",
                    "val": "R1",
                    "layer": 3,
                    "x": 100,
                    "y": 100,
                    "fontSize": 32,
                    "lineWidth": 6,
                    "rot": 90,
                    "showValue": True,
                },
                {
                    "id": "A2",
                    "key": "Designator",
                    "val": "R2",
                    "layer": 3,
                    "visible": False,
                },
                {
                    "id": "A3",
                    "key": "Designator",
                    "val": "R3",
                    "layer": 4,
                    "showValue": False,
                },
                {
                    "id": "A4",
                    "key": "Value",
                    "val": "10k",
                    "layer": 3,
                },
                {
                    "id": "A5",
                    "key": "Designator",
                    "val": "C1",
                    "layer": 1,  # non-silk layer
                },
            ],
            "strings": [
                {
                    "id": "S1",
                    "text": "REV 1.0",
                    "layer": 4,
                    "x": 200,
                    "y": 50,
                    "height": 40,
                    "stroke_width": 6,
                    "rotation": 0,
                },
                {
                    "id": "S2",
                    "text": "FAB NOTE",
                    "layer": 13,  # Document layer, not silkscreen
                },
            ],
        }
        out = normalize_pcb_payload(raw, units="mm")
        self.assertEqual(len(out["silk_texts"]), 2)
        des, free = out["silk_texts"]
        self.assertEqual(des["text"], "R1")
        self.assertEqual(des["comp"], "R1")
        self.assertEqual(des["kind"], "designator")
        self.assertEqual(des["layer"], "TopSilkLayer")
        self.assertEqual(des["rotation"], 90.0)

        self.assertEqual(free["text"], "REV 1.0")
        self.assertEqual(free["layer"], "BottomSilkLayer")
        self.assertNotIn("kind", free)

    def test_mounting_holes_detection(self) -> None:
        raw = {
            "pads": [
                {"id": "MH1", "net": "GND", "layer": 12, "x": 100, "y": 100, "hole": ["ROUND", 125]},
                {"id": "MH2", "net": "SIG", "layer": 12, "x": 200, "y": 100, "hole": ["ROUND", 125]},
                {"id": "SMALL", "net": "", "layer": 12, "x": 300, "y": 100, "hole": ["ROUND", 40]},
            ]
        }
        out = normalize_pcb_payload(raw, units="mm")
        self.assertEqual([mh["id"] for mh in out["mounting_holes"]], ["MH1"])
        self.assertAlmostEqual(out["mounting_holes"][0]["drill"], round(125 * MIL_TO_MM, 4))

    def test_normalize_sch_and_cli_execution(self) -> None:
        raw_pcb = {
            "components": [{"ref": "U1", "value": "IC", "layer": 1, "x": 100, "y": 200}],
            "pads": [
                {"id": "P1", "comp": "U1", "num": "1", "net": "VCC", "layer": 1, "x": 100, "y": 200, "pad": ["RECT", 40, 20]}
            ],
        }
        raw_sch = {
            "sch_components": [{"ref": "U1", "value": "IC"}],
            "sch_pins": [
                {"comp": "U1", "num": "1", "net": "VCC"},
                {"comp": "C1", "num": "1", "net": "VCC"},
            ],
            "sch_wires": [{"x1": 0, "y1": 0, "x2": 10, "y2": 0}],
        }
        norm_pcb = normalize_pcb_payload(raw_pcb, units="mm")
        norm_sch = normalize_sch_payload(raw_sch, normalized_pcb=norm_pcb)
        self.assertEqual(norm_sch["netlist"], {"VCC": ["U1.1", "C1.1"]})
        self.assertEqual(len(norm_sch["pcb_components"]), 1)
        self.assertEqual(len(norm_sch["pcb_pads"]), 1)

        with tempfile.TemporaryDirectory() as tmp:
            tmp_path = Path(tmp)
            raw_pcb_path = tmp_path / "raw_pcb.json"
            norm_pcb_path = tmp_path / "board_export.json"
            raw_sch_path = tmp_path / "raw_sch.json"
            norm_sch_path = tmp_path / "sch_export.json"
            raw_pcb_path.write_text(json.dumps(raw_pcb), encoding="utf-8")
            raw_sch_path.write_text(json.dumps(raw_sch), encoding="utf-8")

            r1 = subprocess.run(
                [sys.executable, str(ADAPTER_SCRIPT), "normalize-pcb", str(raw_pcb_path), "-o", str(norm_pcb_path)],
                capture_output=True,
                text=True,
                check=True,
            )
            self.assertEqual(r1.returncode, 0)
            loaded_pcb = json.loads(norm_pcb_path.read_text(encoding="utf-8"))
            self.assertEqual(loaded_pcb["pads"][0]["shape"], "rect")

            r2 = subprocess.run(
                [
                    sys.executable,
                    str(ADAPTER_SCRIPT),
                    "normalize-sch",
                    str(raw_sch_path),
                    "--pcb-json",
                    str(norm_pcb_path),
                    "-o",
                    str(norm_sch_path),
                ],
                capture_output=True,
                text=True,
                check=True,
            )
            self.assertEqual(r2.returncode, 0)
            loaded_sch = json.loads(norm_sch_path.read_text(encoding="utf-8"))
            self.assertEqual(loaded_sch["netlist"]["VCC"], ["U1.1", "C1.1"])
            self.assertEqual(loaded_sch["pcb_components"][0]["ref"], "U1")
            self.assertEqual(loaded_sch["pcb_pads"][0]["num"], "1")

    def test_assembly_courtyard_mechanical_layers_and_silk_owner(self) -> None:
        raw = {
            "lines": [
                # Silkscreen line with owner
                {"id": "SL1", "layer": 3, "sx": 0, "sy": 0, "ex": 100, "ey": 0, "w": 6, "comp": "U1"},
                # TopAssembly (9)
                {"id": "A1", "layer": 9, "sx": 0, "sy": 0, "ex": 200, "ey": 100, "w": 4, "comp": "U1"},
                # BottomAssembly (10)
                {"id": "A2", "layer": 10, "sx": 10, "sy": 10, "ex": 110, "ey": 60, "w": 4, "comp": "U2"},
                # Document (13) marked courtyard
                {"id": "C1", "layer": 13, "sx": -20, "sy": -20, "ex": 220, "ey": 120, "w": 4, "comp": "U1", "kind": "courtyard"},
                # Mechanical (14) non-courtyard
                {"id": "M1", "layer": 14, "sx": 0, "sy": 0, "ex": 500, "ey": 0, "w": 4},
                # Net-less copper line still discarded
                {"id": "DROP", "layer": 1, "net": "", "sx": 0, "sy": 0, "ex": 50, "ey": 50, "w": 6},
            ],
            "polygons": [
                {
                    "id": "PG1",
                    "layer": 9,
                    "comp": "U3",
                    "polygon": [[0, 0], [100, 0], [100, 100], [0, 100]],
                }
            ],
            "components": [
                {"ref": "U1", "layer": 1, "x": 100, "y": 50},
                {"ref": "U2", "layer": 2, "x": 60, "y": 35},
                {"ref": "U3", "layer": 1, "x": 50, "y": 50},
            ],
        }
        out = normalize_pcb_payload(raw, units="mil")
        self.assertEqual(len(out["tracks"]), 0)
        self.assertEqual(out["silk_lines"][0]["comp"], "U1")
        self.assertEqual(len(out["courtyard_lines"]), 1)
        self.assertEqual(out["courtyard_lines"][0]["layer"], "Document")
        self.assertEqual(out["courtyard_lines"][0]["comp"], "U1")
        # 1 TopAssembly + 1 BottomAssembly + 1 Mechanical + 4 polygon edges
        self.assertEqual(len(out["assembly_lines"]), 7)
        u1, u2, u3 = out["components"]
        self.assertEqual(u1["bbox_source"], "courtyard")
        self.assertEqual(u1["courtyard"], [-20.0, -20.0, 220.0, 120.0])
        self.assertEqual(u1["body_bbox"], [0.0, 0.0, 200.0, 100.0])
        self.assertEqual(u1["bbox"], [-20.0, -20.0, 220.0, 120.0])
        self.assertEqual(u2["bbox_source"], "assembly")
        self.assertEqual(u2["body_bbox"], [10.0, 10.0, 110.0, 60.0])
        self.assertEqual(u3["bbox_source"], "assembly")
        self.assertEqual(u3["body_bbox"], [0.0, 0.0, 100.0, 100.0])

    def test_component_enrichment_and_rotated_pad_bbox(self) -> None:
        raw = {
            "components": [
                {
                    "id": "cmp_1",
                    "ref": "U1",
                    "value": "MCU",
                    "layer": 1,
                    "x": 0,
                    "y": 0,
                    "rotation": 45,
                    "footprint": "QFN-32",
                    "type": "IC",
                    "part_number": "STM32F4",
                    "flipped": True,
                    "height_mm": 0.9,
                },
                {
                    "ref": "R1",
                    "value": "10k",
                    "layer": 1,
                    "x": 500,
                    "y": 0,
                    "rotation": 0,
                    "package": "0603",
                    "model3d": {"height_mm": 0.45},
                },
                {
                    "ref": "C1",
                    "value": "100nF",
                    "layer": 1,
                    "x": 1000,
                    "y": 0,
                    "width": 100,
                    "height": 50,
                    "rotation": 90,
                },
            ],
            "pads": [
                # 100x20 pad rotated 90 deg -> x extent = 10, y extent = 50
                {"id": "P1", "comp": "U1", "num": "1", "layer": 1, "x": 0, "y": 0, "pad": ["RECT", 100, 20], "rotation": 90},
                # 100x20 pad rotated 45 deg -> half extent = 0.5*(100+20)*sqrt(2)/2 = 42.4264
                {"id": "P2", "comp": "R1", "num": "1", "layer": 1, "x": 500, "y": 0, "pad": ["RECT", 100, 20], "rotation": 45},
                # Round 40x40 pad rotated 45 deg -> half extent stays 20.0
                {"id": "P3", "comp": "R1", "num": "2", "layer": 1, "x": 500, "y": 0, "pad": ["ROUND", 40, 40], "rotation": 45},
            ],
        }
        out = normalize_pcb_payload(raw, units="mil")
        u1, r1, c1 = out["components"]
        self.assertEqual(u1["id"], "cmp_1")
        self.assertEqual(u1["package"], "QFN-32")
        self.assertEqual(u1["type"], "IC")
        self.assertEqual(u1["mpn"], "STM32F4")
        self.assertTrue(u1["mirror"])
        self.assertAlmostEqual(u1["height_mm"], 0.9)
        self.assertEqual(u1["bbox_source"], "pad_bounds")
        self.assertEqual(u1["pad_bbox"], [-10.0, -50.0, 10.0, 50.0])
        self.assertEqual(u1["bbox"], [-10.0, -50.0, 10.0, 50.0])

        self.assertEqual(r1["package"], "0603")
        self.assertAlmostEqual(r1["height_mm"], 0.45)
        self.assertAlmostEqual(r1["pad_bbox"][0], 500.0 - 42.4264, places=3)
        self.assertAlmostEqual(r1["pad_bbox"][2], 500.0 + 42.4264, places=3)

        # Explicit width=100, height=50 rotated 90 deg -> body_bbox [-25, -50, +25, +50] around (1000, 0)
        self.assertEqual(c1["bbox_source"], "assembly")
        self.assertEqual(c1["body_bbox"], [975.0, -50.0, 1025.0, 50.0])

    def test_board_outline_polygon_stitching_and_cutouts(self) -> None:
        raw = {
            "lines": [
                # Outer 100x50 mm rectangle in unordered segments (in mil: 1000x500 for simplicity with units=mil)
                {"id": "O1", "layer": 11, "sx": 0, "sy": 0, "ex": 1000, "ey": 0},
                {"id": "O2", "layer": 11, "sx": 1000, "sy": 500, "ex": 0, "ey": 500},
                {"id": "O3", "layer": 11, "sx": 1000, "sy": 0, "ex": 1000, "ey": 500},
                {"id": "O4", "layer": 11, "sx": 0, "sy": 500, "ex": 0, "ey": 0},
                # Inner cutout 200x100
                {"id": "K1", "layer": 11, "sx": 200, "sy": 100, "ex": 400, "ey": 100},
                {"id": "K2", "layer": 11, "sx": 400, "sy": 100, "ex": 400, "ey": 200},
                {"id": "K3", "layer": 11, "sx": 400, "sy": 200, "ex": 200, "ey": 200},
                {"id": "K4", "layer": 11, "sx": 200, "sy": 200, "ex": 200, "ey": 100},
            ]
        }
        out = normalize_pcb_payload(raw, units="mil")
        self.assertEqual(out["board_outline"]["bbox"], [0.0, 0.0, 1000.0, 500.0])
        self.assertEqual(len(out["board_outline"]["polygon"]), 4)
        self.assertEqual(len(out["cutouts"]), 1)
        self.assertEqual(out["cutouts"][0]["bbox"], [200.0, 100.0, 400.0, 200.0])
        self.assertEqual(len(out["cutouts"][0]["polygon"]), 4)

    def test_via_tented_and_layer_span_fields(self) -> None:
        raw = {
            "vias": [
                {
                    "id": "V1",
                    "net": "GND",
                    "x": 0,
                    "y": 0,
                    "d": 20,
                    "hole": 10,
                    "tented": True,
                    "startLayer": 1,
                    "endLayer": 15,
                    "viaType": "blind",
                },
                {
                    "id": "V2",
                    "net": "VCC",
                    "x": 100,
                    "y": 0,
                    "d": 20,
                    "hole": 10,
                    "solderMaskTented": "open",
                    "fromLayer": 1,
                    "toLayer": 2,
                },
                {
                    "id": "V3",
                    "net": "SIG",
                    "x": 200,
                    "y": 0,
                    "d": 20,
                    "hole": 10,
                },
            ]
        }
        out = normalize_pcb_payload(raw, units="mil")
        v1, v2, v3 = out["vias"]
        self.assertTrue(v1["tented"])
        self.assertEqual(v1["startLayer"], "Top")
        self.assertEqual(v1["endLayer"], "In1.Cu")
        self.assertEqual(v1["layer_span"], "blind")

        self.assertFalse(v2["tented"])
        self.assertEqual(v2["startLayer"], "Top")
        self.assertEqual(v2["endLayer"], "Bottom")

        self.assertNotIn("tented", v3)
        self.assertNotIn("startLayer", v3)
        self.assertNotIn("endLayer", v3)

    def test_mounting_hole_threshold_1_5mm(self) -> None:
        # 1.6 mm ~ 63.0 mil (should be detected); 1.4 mm ~ 55.1 mil (should NOT)
        raw = {
            "pads": [
                {"id": "MH_16", "net": "", "layer": 12, "x": 0, "y": 0, "hole": ["ROUND", 63]},
                {"id": "MH_14", "net": "", "layer": 12, "x": 200, "y": 0, "hole": ["ROUND", 55]},
            ]
        }
        out = normalize_pcb_payload(raw, units="mm")
        self.assertEqual([mh["id"] for mh in out["mounting_holes"]], ["MH_16"])

    def test_normalize_sch_payload_enriched_pcb_components(self) -> None:
        raw_pcb = {
            "components": [
                {
                    "ref": "U1",
                    "value": "IC",
                    "layer": 1,
                    "x": 100,
                    "y": 200,
                    "rotation": 90,
                    "package": "SOIC-8",
                    "courtyard": [50, 150, 150, 250],
                }
            ],
            "pads": [
                {"id": "P1", "comp": "U1", "num": "1", "net": "VCC", "layer": 1, "x": 100, "y": 200, "pad": ["RECT", 40, 20]}
            ],
        }
        raw_sch = {
            "sch_components": [{"ref": "U1", "value": "IC"}],
            "sch_pins": [{"comp": "U1", "num": "1", "net": "VCC"}],
            "sch_wires": [],
        }
        norm_pcb = normalize_pcb_payload(raw_pcb, units="mil")
        norm_sch = normalize_sch_payload(raw_sch, normalized_pcb=norm_pcb)
        comp = norm_sch["pcb_components"][0]
        self.assertEqual(comp["ref"], "U1")
        self.assertEqual(comp["rotation"], 90.0)
        self.assertEqual(comp["package"], "SOIC-8")
        self.assertEqual(comp["courtyard"], [50.0, 150.0, 150.0, 250.0])
        self.assertEqual(comp["bbox"], [50.0, 150.0, 150.0, 250.0])


if __name__ == "__main__":
    unittest.main()
