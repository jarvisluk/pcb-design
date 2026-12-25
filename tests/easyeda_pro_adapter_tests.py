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
    EasyEDABridgeClient,
    build_parser,
    canonical_layer,
    easyeda_layer_id,
    normalize_pcb_payload,
    normalize_sch_payload,
)
from _geom.cli import run_audit  # noqa: E402
from _geom.models import CheckConfig  # noqa: E402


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

    def test_pours_voids_connect_mode_and_is_fill(self) -> None:
        raw = {
            "pours": [
                {
                    "id": "PR1",
                    "net": "GND",
                    "layer": 2,
                    "polygon": [[0, 0], [1000, 0], [1000, 1000], [0, 1000]],
                    "voids": [
                        [[100, 100], [200, 100], [200, 200], [100, 200]],
                        {"polygon": [[300, 300], [400, 300], [400, 400]]},
                    ],
                    "connectMode": "thermal_relief",
                    "isFill": True,
                },
                {
                    "id": "PR2",
                    "net": "VCC",
                    "layer": 1,
                    "polygon": [[0, 0], [500, 0], [500, 500], [0, 500]],
                    "thermalRelief": False,
                    "is_fill": False,
                },
                {
                    "id": "PR3",
                    "net": "GND",
                    "layer": 15,
                    "polygon": [[0, 0], [500, 0], [500, 500], [0, 500]],
                    "padConnection": "spoke",
                },
                {
                    "id": "PR4",
                    "net": "GND",
                    "layer": 16,
                    "polygon": [[0, 0], [500, 0], [500, 500], [0, 500]],
                },
            ]
        }
        out = normalize_pcb_payload(raw, units="mm")
        pr1, pr2, pr3, pr4 = out["pours"]
        self.assertEqual(len(pr1["voids"]), 2)
        self.assertAlmostEqual(pr1["voids"][0][1][0], round(200 * MIL_TO_MM, 4))
        self.assertEqual(len(pr1["voids"][1]), 3)
        self.assertEqual(pr1["connect_mode"], "thermal_relief")
        self.assertTrue(pr1["is_fill"])

        self.assertEqual(pr2["connect_mode"], "solid")
        self.assertFalse(pr2["is_fill"])

        self.assertEqual(pr3["connect_mode"], "spoke")
        self.assertNotIn("voids", pr4)
        self.assertNotIn("connect_mode", pr4)
        self.assertNotIn("is_fill", pr4)
        self.assertEqual(out["metadata_coverage"]["summary"]["pours_with_voids"], 1)
        self.assertEqual(out["metadata_coverage"]["summary"]["pours_with_connect_mode"], 3)

    def test_vias_antipad_nfp_fill_plugged_backdrill(self) -> None:
        raw = {
            "vias": [
                {
                    "id": "V1",
                    "net": "HS_P",
                    "x": 0,
                    "y": 0,
                    "d": 20,
                    "hole": 10,
                    "antipad_mm": 0.9,
                    "has_nfp": False,
                    "via_fill": "pofv",
                    "plugged": True,
                    "backdrill_depth_mm": 0.45,
                },
                {
                    "id": "V2",
                    "net": "HS_N",
                    "x": 100,
                    "y": 0,
                    "d": 20,
                    "hole": 10,
                    "antiPadDiameter": 40,
                    "nonFunctionalPads": True,
                    "ipc4761Type": "type_v",
                    "plugged": False,
                    "backdrillDepth": 20,
                },
                {
                    "id": "V3",
                    "net": "GND",
                    "x": 200,
                    "y": 0,
                    "d": 20,
                    "hole": 10,
                    "fillType": "VII",
                },
                {
                    "id": "V4",
                    "net": "SIG",
                    "x": 300,
                    "y": 0,
                    "d": 20,
                    "hole": 10,
                },
            ]
        }
        out = normalize_pcb_payload(raw, units="mm")
        v1, v2, v3, v4 = out["vias"]
        self.assertAlmostEqual(v1["antipad_mm"], 0.9)
        self.assertFalse(v1["has_nfp"])
        self.assertEqual(v1["via_fill"], "pofv")
        self.assertTrue(v1["plugged"])
        self.assertAlmostEqual(v1["backdrill_depth_mm"], 0.45)

        self.assertAlmostEqual(v2["antipad_mm"], round(40 * MIL_TO_MM, 4))
        self.assertTrue(v2["has_nfp"])
        self.assertEqual(v2["via_fill"], "non_conductive_epoxy")
        self.assertFalse(v2["plugged"])
        self.assertAlmostEqual(v2["backdrill_depth_mm"], round(20 * MIL_TO_MM, 4))

        self.assertEqual(v3["via_fill"], "pofv")
        self.assertNotIn("antipad_mm", v4)
        self.assertNotIn("has_nfp", v4)
        self.assertNotIn("via_fill", v4)
        self.assertNotIn("plugged", v4)
        self.assertNotIn("backdrill_depth_mm", v4)
        self.assertEqual(out["metadata_coverage"]["summary"]["vias_with_antipad"], 2)
        self.assertEqual(out["metadata_coverage"]["summary"]["vias_with_via_fill"], 3)
        self.assertEqual(out["metadata_coverage"]["summary"]["vias_with_backdrill"], 2)

    def test_stackup_and_board_fab_parameters(self) -> None:
        raw = {
            "stackup": [
                {
                    "name": "Top",
                    "type": "signal",
                    "thicknessMm": 0.035,
                    "copperOz": 1.0,
                    "dielectricBelowMm": 0.1,
                    "dk": 4.05,
                    "glassStyle": "1080",
                },
                {
                    "name": "In1.Cu",
                    "type": "plane",
                    "net": "GND",
                    "thickness_mm": 0.018,
                    "copper_oz": 0.5,
                    "dielectric_below_mm": 1.2,
                    "er": 4.3,
                    "glass_style": "2116",
                },
            ],
            "board_thickness_mm": 1.6,
            "surface_finish": "ENIG",
            "copper_weight_oz": 1.0,
            "solder_mask_color": "black",
        }
        out = normalize_pcb_payload(raw, units="mm")
        self.assertEqual(len(out["stackup"]), 2)
        self.assertEqual(out["stackup"][0]["name"], "Top")
        self.assertAlmostEqual(out["stackup"][0]["thickness_mm"], 0.035)
        self.assertAlmostEqual(out["stackup"][0]["copper_oz"], 1.0)
        self.assertAlmostEqual(out["stackup"][0]["dielectric_below_mm"], 0.1)
        self.assertAlmostEqual(out["stackup"][0]["er"], 4.05)
        self.assertEqual(out["stackup"][0]["glass_style"], "1080")
        self.assertEqual(out["stackup"][1]["net"], "GND")
        self.assertEqual(out["board_thickness_mm"], 1.6)
        self.assertEqual(out["surface_finish"], "ENIG")
        self.assertEqual(out["copper_weight_oz"], 1.0)
        self.assertEqual(out["solder_mask_color"], "black")
        self.assertEqual(out["layer_count"], 2)
        self.assertEqual(out["metadata_coverage"]["by_field"]["stackup"]["source"], "raw")
        self.assertEqual(out["metadata_coverage"]["by_field"]["surface_finish"]["source"], "raw")

    def test_pads_paste_apertures_mask_defined_and_cutouts_plated(self) -> None:
        raw = {
            "pads": [
                {
                    "id": "P1",
                    "layer": 1,
                    "x": 0,
                    "y": 0,
                    "pad": ["RECT", 100, 100],
                    "solderMaskExpansion": 2,
                    "paste_apertures": [
                        {"x": -20, "y": -20, "w": 30, "h": 30, "rotation": 0},
                        {"polygon": [[0, 0], [30, 0], [30, 30], [0, 30]]},
                        [[5, 5], [15, 5], [15, 15]],
                    ],
                    "solder_mask_defined": "smd",
                },
                {
                    "id": "P2",
                    "layer": 1,
                    "x": 100,
                    "y": 0,
                    "pad": ["ROUND", 40, 40],
                    "smd": False,
                },
                {
                    "id": "P3",
                    "layer": 1,
                    "x": 200,
                    "y": 0,
                    "w": 30,
                    "h": 30,
                },
            ],
            "cutouts": [
                {
                    "polygon": [[0, 0], [100, 0], [100, 50], [0, 50]],
                    "plated": True,
                }
            ],
            "slots": [
                {
                    "polygon": [[200, 0], [300, 0], [300, 50], [200, 50]],
                    "isPlated": False,
                },
                {
                    "polygon": [[400, 0], [500, 0], [500, 50], [400, 50]],
                },
            ],
        }
        out = normalize_pcb_payload(raw, units="mm")
        p1, p2, p3 = out["pads"]
        self.assertEqual(len(p1["paste_apertures"]), 3)
        self.assertAlmostEqual(p1["paste_apertures"][0]["w"], round(30 * MIL_TO_MM, 4))
        self.assertAlmostEqual(p1["paste_apertures"][1]["polygon"][1][0], round(30 * MIL_TO_MM, 4))
        self.assertEqual(p1["solder_mask_defined"], "smd")
        self.assertEqual(p2["solder_mask_defined"], "nsmd")
        self.assertNotIn("paste_apertures", p3)
        self.assertNotIn("solder_mask_defined", p3)

        c1, c2, c3 = out["cutouts"]
        self.assertTrue(c1["plated"])
        self.assertFalse(c2["plated"])
        self.assertNotIn("plated", c3)
        self.assertEqual(out["metadata_coverage"]["summary"]["pads_with_paste_apertures"], 1)
        self.assertEqual(out["metadata_coverage"]["summary"]["pads_with_mask_defined"], 2)
        self.assertEqual(out["metadata_coverage"]["summary"]["cutouts_with_plated"], 2)

    def test_sch_pins_and_component_electrical_thermal_metadata(self) -> None:
        raw_pcb = {
            "components": [
                {
                    "ref": "U1",
                    "value": "BUCK",
                    "layer": 1,
                    "x": 0,
                    "y": 0,
                    "voltage_rating": 36.0,
                    "shielded": True,
                    "power_diss_w": 1.25,
                    "pitch_mm": 0.5,
                    "thermal": True,
                },
                {
                    "ref": "L1",
                    "value": "4.7uH",
                    "layer": 1,
                    "x": 100,
                    "y": 0,
                    "attributes": {
                        "voltageRating": 25,
                        "isShielded": False,
                        "powerW": 0.4,
                        "pitch": 100,
                        "hasThermalPad": False,
                    },
                },
            ]
        }
        raw_sch = {
            "sch_components": [
                {"ref": "U1", "value": "BUCK", "voltage_rating": 36, "power_diss_w": 1.25, "pitch_mm": 0.5, "thermal": True, "shielded": False},
            ],
            "sch_pins": [
                {"comp": "U1", "num": "1", "net": "VIN", "pinType": "powerin"},
                {"comp": "U1", "num": "2", "net": "VOUT", "electricalType": "power_out"},
                {"comp": "U1", "num": "3", "net": "EN", "type": "in"},
                {"comp": "U1", "num": "4", "net": "PG", "pin_type": "od"},
                {"comp": "U1", "num": "5", "net": "IO", "pin_type": "bidir"},
                {"comp": "U1", "num": "6", "net": "", "pin_type": "no_connect", "noConnect": True},
            ],
            "sch_wires": [],
        }
        norm_pcb = normalize_pcb_payload(raw_pcb, units="mm")
        u1, l1 = norm_pcb["components"]
        self.assertEqual(u1["voltage_rating"], 36.0)
        self.assertTrue(u1["shielded"])
        self.assertEqual(u1["power_diss_w"], 1.25)
        self.assertEqual(u1["pitch_mm"], 0.5)
        self.assertTrue(u1["thermal"])

        self.assertEqual(l1["voltage_rating"], 25.0)
        self.assertFalse(l1["shielded"])
        self.assertEqual(l1["power_diss_w"], 0.4)
        self.assertAlmostEqual(l1["pitch_mm"], round(100 * MIL_TO_MM, 4))
        self.assertFalse(l1["thermal"])

        norm_sch = normalize_sch_payload(raw_sch, normalized_pcb=norm_pcb)
        pin_types = [p["pin_type"] for p in norm_sch["sch_pins"]]
        self.assertEqual(pin_types, ["power_in", "power_out", "input", "open_drain", "bidirectional", "nc"])
        self.assertTrue(norm_sch["sch_pins"][5]["no_connect"])
        self.assertEqual(norm_sch["sch_components"][0]["voltage_rating"], 36.0)
        self.assertEqual(norm_sch["pcb_components"][0]["power_diss_w"], 1.25)
        self.assertEqual(norm_sch["metadata_coverage"]["summary"]["sch_pins_with_pin_type"], 6)
        self.assertEqual(norm_sch["metadata_coverage"]["summary"]["sch_pins_with_no_connect"], 1)

    def test_rules_manifest_merge_and_cli(self) -> None:
        raw_pcb = {
            "diffPairs": [
                {"name": "USB3_TX", "pos": "TX_P", "neg": "TX_N", "width": 4, "spacing": 4}
            ],
            "glass_style": "1067",  # raw should take precedence over manifest
            "memory_type": "",  # empty raw should be filled by manifest
        }
        manifest = {
            "rail_currents_a": {"+3V3": 2.5, "+5V": 3.0},
            "diffPairs": [
                {
                    "name": "USB3_TX",
                    "pos": "TX_P",
                    "neg": "TX_N",
                    "interface": "USB3",
                    "data_rate_gbps": 10.0,
                    "bus_group": "USB3_LANE0",
                    "target_z_ohm": 90.0,
                }
            ],
            "glass_style": "7628",
            "panel_rotation_deg": 10.0,
            "antenna_zones": [{"name": "BLE", "bbox": [0, 0, 10, 10]}],
            "rf_connectors": ["J_RF1"],
            "isolation_barriers": [{"name": "ISO1", "clearance_mm": 4.0}],
            "hv_rules": {"max_v": 400.0},
            "esd_components": ["D1"],
            "connectors": ["J1"],
            "power_stages": [{"ref": "U2", "fsw_khz": 500}],
            "memory_type": "LPDDR4",
            "vref_by_ref": {"U1": 1.2},
            "strap_rules": [{"net": "BOOT0", "expected": "low"}],
            "i2c_internal_pullup_nets": ["I2C_INT"],
            "surface_finish": "HASL",
            "stackup": [{"name": "Top", "type": "signal", "copper_oz": 1.0}],
        }
        out_pcb = normalize_pcb_payload(raw_pcb, units="mm", rules_manifest=manifest)
        self.assertEqual(out_pcb["glass_style"], "1067")
        self.assertEqual(out_pcb["memory_type"], "LPDDR4")
        self.assertEqual(out_pcb["rail_currents_a"], {"+3V3": 2.5, "+5V": 3.0})
        self.assertEqual(out_pcb["panel_rotation_deg"], 10.0)
        self.assertEqual(out_pcb["surface_finish"], "HASL")
        self.assertEqual(out_pcb["rf_connectors"], ["J_RF1"])
        self.assertEqual(out_pcb["i2c_internal_pullup_nets"], ["I2C_INT"])
        self.assertEqual(out_pcb["stackup"][0]["name"], "Top")
        dp = out_pcb["diffPairs"][0]
        self.assertEqual(dp["interface"], "USB3")
        self.assertEqual(dp["data_rate_gbps"], 10.0)
        self.assertEqual(dp["bus_group"], "USB3_LANE0")
        self.assertEqual(dp["target_z_ohm"], 90.0)

        cov = out_pcb["metadata_coverage"]
        self.assertEqual(cov["by_field"]["glass_style"]["source"], "raw")
        self.assertEqual(cov["by_field"]["memory_type"]["source"], "manifest")
        self.assertEqual(cov["by_field"]["diffPairs"]["source"], "merged")
        self.assertIn("board_thickness_mm", cov["absent"])
        self.assertIn("rail_currents_a", cov["present"])

        with tempfile.TemporaryDirectory() as tmp:
            tmp_path = Path(tmp)
            pcb_in = tmp_path / "raw_pcb.json"
            sch_in = tmp_path / "raw_sch.json"
            man_in = tmp_path / "rules_manifest.json"
            pcb_out = tmp_path / "board_export.json"
            sch_out = tmp_path / "sch_export.json"
            pcb_in.write_text(json.dumps(raw_pcb), encoding="utf-8")
            sch_in.write_text(json.dumps({"sch_components": [], "sch_pins": []}), encoding="utf-8")
            man_in.write_text(json.dumps(manifest), encoding="utf-8")

            subprocess.run(
                [
                    sys.executable,
                    str(ADAPTER_SCRIPT),
                    "normalize-pcb",
                    str(pcb_in),
                    "--rules-manifest",
                    str(man_in),
                    "-o",
                    str(pcb_out),
                ],
                check=True,
                capture_output=True,
                text=True,
            )
            loaded_pcb = json.loads(pcb_out.read_text(encoding="utf-8"))
            self.assertEqual(loaded_pcb["memory_type"], "LPDDR4")

            subprocess.run(
                [
                    sys.executable,
                    str(ADAPTER_SCRIPT),
                    "normalize-sch",
                    str(sch_in),
                    "--pcb-json",
                    str(pcb_out),
                    "--rules-manifest",
                    str(man_in),
                    "-o",
                    str(sch_out),
                ],
                check=True,
                capture_output=True,
                text=True,
            )
            loaded_sch = json.loads(sch_out.read_text(encoding="utf-8"))
            self.assertEqual(loaded_sch["strap_rules"], [{"net": "BOOT0", "expected": "low"}])
            self.assertEqual(loaded_sch["i2c_internal_pullup_nets"], ["I2C_INT"])


    def test_normalize_sch_v2_pininfomap_netlist_string(self):
        v2_nl = json.dumps({
            "version": "2.0.0",
            "components": {
                "gge1": {
                    "props": {"Designator": "U1"},
                    "pinInfoMap": {
                        "1": {"number": "1", "net": "+3V3"},
                        "2": {"number": "2", "net": "GND"},
                    },
                },
                "gge2": {
                    "props": {"Designator": "C1"},
                    "pinInfoMap": {
                        "1": {"number": "1", "net": "+3V3"},
                        "2": {"number": "2", "net": "GND"},
                    },
                },
            },
        })
        raw = {
            "components": [{"designator": "U1"}, {"designator": "C1"}],
            "pins": [
                {"designator": "U1", "pinNumber": "1", "pinType": "power_in"},
                {"designator": "U1", "pinNumber": "2", "pinType": "power_in"},
                {"designator": "C1", "pinNumber": "1", "pinType": "passive"},
            ],
            "netlist": v2_nl,
        }
        out = normalize_sch_payload(raw)
        self.assertEqual(len(out["sch_components"]), 2)
        self.assertEqual(len(out["sch_pins"]), 3)
        self.assertEqual(out["sch_pins"][0]["net"], "+3V3")
        self.assertEqual(out["sch_pins"][0]["comp"], "U1")
        self.assertIn("U1.1", out["netlist"]["+3V3"])
        self.assertIn("C1.1", out["netlist"]["+3V3"])
        self.assertIn("U1.2", out["netlist"]["GND"])

    def test_model3d_transform_bbox_and_height_extraction(self) -> None:
        raw = {
            "components": [
                {
                    # L1: 4.4 x 4.2 mm molded inductor rotated 90 deg -> 4.20 x 4.40 mm board-space
                    "id": "e275",
                    "ref": "L1",
                    "layer": 1,
                    "x": 2251.9685,
                    "y": -633.0708,
                    "rotation": 90,
                    "package": "IND-SMD_L4.4-W4.2",
                    "model3d_name": "IND-SMD_L4.2-W4.4-H2.0",
                    "model3d_transform": "173.228,165.354,0,0,0,0,0,0,0",
                },
                {
                    # J6: USB-C rotated 180 deg with offY=-47.957 mil -> shifted +1.218 mm in Y
                    "id": "e271",
                    "ref": "J6",
                    "layer": 1,
                    "x": 2322.8346,
                    "y": -133.8583,
                    "rotation": 180,
                    "package": "USB-C-SMD_10P-P1.00-L6.8-W8.9",
                    "model3d_name": "TYPE-C-SMD_6P-L8.9-W6.8-H3.2-P1.00",
                    "model3d_transform": "351.9678,267.716,0,180,0,0,-0.001,-47.957,-39.37",
                },
                {
                    # R1: 0603 with rotZ=90 and comp.rotation=-90 -> net 0.81 x 1.62 mm
                    "id": "e279",
                    "ref": "R1",
                    "layer": 1,
                    "x": 2358.2677,
                    "y": -318.8976,
                    "rotation": -90,
                    "package": "R0603",
                    "model3d_transform": "31.8897,63.7794,0,90,0,0,0,0,0",
                },
                {
                    # Bottom-side component with X offset mirrored
                    "id": "e900",
                    "ref": "U_BOT",
                    "layer": 2,
                    "x": 1000.0,
                    "y": -500.0,
                    "rotation": 0,
                    "model3d_transform": "100,50,0,0,0,0,20,10,0",
                },
            ],
            "pads": [],
        }
        out = normalize_pcb_payload(raw, units="mm")
        by_ref = {c["ref"]: c for c in out["components"]}

        l1 = by_ref["L1"]
        self.assertEqual(l1["bbox_source"], "model3d_bounds")
        self.assertAlmostEqual(l1["height_mm"], 2.0, places=3)
        self.assertAlmostEqual(l1["bbox"][2] - l1["bbox"][0], 4.20, places=2)
        self.assertAlmostEqual(l1["bbox"][3] - l1["bbox"][1], 4.40, places=2)

        j6 = by_ref["J6"]
        self.assertEqual(j6["bbox_source"], "model3d_bounds")
        self.assertAlmostEqual(j6["height_mm"], 3.2, places=3)
        self.assertAlmostEqual(j6["bbox"][1], -5.5819, places=2)
        self.assertAlmostEqual(j6["bbox"][3], 1.2181, places=2)

        r1 = by_ref["R1"]
        self.assertAlmostEqual(r1["bbox"][2] - r1["bbox"][0], 0.81, places=2)
        self.assertAlmostEqual(r1["bbox"][3] - r1["bbox"][1], 1.62, places=2)

        ubot = by_ref["U_BOT"]
        # Bottom-side X offset (+20 mil) is mirrored to -20 mil = -0.508 mm around x=25.4 mm
        self.assertAlmostEqual((ubot["bbox"][0] + ubot["bbox"][2]) / 2.0, 25.4 - 0.508, places=3)

    def test_silk_outline_and_package_inferred_fallbacks(self) -> None:
        raw = {
            "lines": [
                {"id": "S1", "layer": 3, "sx": 0, "sy": 0, "ex": 200, "ey": 0, "w": 6, "comp": "U_SILK"},
                {"id": "S2", "layer": 3, "sx": 0, "sy": 100, "ex": 200, "ey": 100, "w": 6, "comp": "U_SILK"},
            ],
            "components": [
                {"ref": "U_SILK", "layer": 1, "x": 100, "y": 50, "rotation": 0},
                {"ref": "L_PKG", "layer": 1, "x": 1000, "y": 0, "rotation": 90, "package": "IND-SMD_L4.4-W4.2"},
                {"ref": "C_0603", "layer": 1, "x": 2000, "y": 0, "rotation": 0, "package": "C0603"},
            ],
            "pads": [],
        }
        out = normalize_pcb_payload(raw, units="mm")
        by_ref = {c["ref"]: c for c in out["components"]}

        self.assertEqual(by_ref["U_SILK"]["bbox_source"], "silk_outline")
        self.assertAlmostEqual(by_ref["U_SILK"]["bbox"][2] - by_ref["U_SILK"]["bbox"][0], round(200 * MIL_TO_MM, 4), places=3)

        self.assertEqual(by_ref["L_PKG"]["bbox_source"], "package_inferred")
        self.assertAlmostEqual(by_ref["L_PKG"]["bbox"][2] - by_ref["L_PKG"]["bbox"][0], 4.2, places=2)
        self.assertAlmostEqual(by_ref["L_PKG"]["bbox"][3] - by_ref["L_PKG"]["bbox"][1], 4.4, places=2)

        self.assertEqual(by_ref["C_0603"]["bbox_source"], "package_inferred")
        self.assertAlmostEqual(by_ref["C_0603"]["bbox"][2] - by_ref["C_0603"]["bbox"][0], 1.6, places=2)
        self.assertAlmostEqual(by_ref["C_0603"]["bbox"][3] - by_ref["C_0603"]["bbox"][1], 0.8, places=2)

    def test_e2e_model3d_collision_catches_inductor_body_overlap(self) -> None:
        raw = {
            "components": [
                {
                    "id": "e275",
                    "ref": "L1",
                    "layer": 1,
                    "x": 2251.9685,
                    "y": -633.0708,
                    "rotation": 90,
                    "package": "IND-SMD_L4.4-W4.2",
                    "model3d_transform": "173.228,165.354,0,0,0,0,0,0,0",
                },
                {
                    "id": "e9",
                    "ref": "C3",
                    "layer": 1,
                    "x": 2377.126,
                    "y": -643.9764,
                    "rotation": 0,
                    "package": "C0805",
                    "model3d_transform": "78.74,51.181,0,0,0,0,0,0,0",
                },
                {
                    "id": "e99",
                    "ref": "R_OK",
                    "layer": 1,
                    "x": 2600.0,
                    "y": -633.0708,
                    "rotation": 0,
                    "package": "R0603",
                    "model3d_transform": "62.992,31.496,0,0,0,0,0,0,0",
                },
            ],
            "pads": [
                {"id": "e275e12", "comp": "L1", "num": "1", "net": "BUCK_SW", "layer": 1, "x": 2252.0, "y": -553.2, "pad": ["RECT", 55.1, 83.5]},
                {"id": "e275e13", "comp": "L1", "num": "2", "net": "+1V1", "layer": 1, "x": 2252.0, "y": -712.9, "pad": ["RECT", 55.1, 83.5]},
                {"id": "e9e19", "comp": "C3", "num": "1", "net": "+5V_SYS", "layer": 1, "x": 2337.8, "y": -644.0, "pad": ["RECT", 55.5, 53.1]},
                {"id": "e9e18", "comp": "C3", "num": "2", "net": "GND", "layer": 1, "x": 2416.5, "y": -644.0, "pad": ["RECT", 55.5, 53.1]},
                {"id": "e99e1", "comp": "R_OK", "num": "1", "net": "A", "layer": 1, "x": 2570.0, "y": -633.1, "pad": ["RECT", 31.5, 35.4]},
                {"id": "e99e2", "comp": "R_OK", "num": "2", "net": "B", "layer": 1, "x": 2630.0, "y": -633.1, "pad": ["RECT", 31.5, 35.4]},
            ],
        }
        norm = normalize_pcb_payload(raw, units="mm")
        cfg = CheckConfig(enabled_checks=("component_body_collision", "foreign_pad_in_body"))
        report = run_audit(norm, cfg)
        findings = report["findings"]
        coll = [f for f in findings if f["check"] == "component_body_collision"]
        fpad = [f for f in findings if f["check"] == "foreign_pad_in_body"]

        self.assertTrue(any(f["severity"] == "ERROR" and {f["details"]["comp_a"], f["details"]["comp_b"]} == {"C3", "L1"} for f in coll))
        self.assertFalse(any("R_OK" in (f["details"]["comp_a"], f["details"]["comp_b"]) for f in coll))
        self.assertTrue(any(f["severity"] == "ERROR" and "C3.1" in f["message"] and "L1" in f["message"] for f in fpad))

    def test_bridge_client_url_and_cli_export_parser(self) -> None:
        client = EasyEDABridgeClient(base_url="http://127.0.0.1:49620/execute/", window_id="win-1")
        self.assertEqual(client.base_url, "http://127.0.0.1:49620")
        self.assertEqual(client.resolve_window_id(), "win-1")

        args = build_parser().parse_args(
            [
                "export-pcb",
                "--bridge-url",
                "http://127.0.0.1:49620",
                "--pcb-uuid",
                "abc123",
                "--board-w",
                "76",
                "--board-h",
                "42",
                "-o",
                "/tmp/out.json",
            ]
        )
        self.assertEqual(args.command, "export-pcb")
        self.assertEqual(args.pcb_uuid, "abc123")
        self.assertEqual(args.board_w, 76.0)
        self.assertEqual(args.board_h, 42.0)

if __name__ == "__main__":
    unittest.main()
