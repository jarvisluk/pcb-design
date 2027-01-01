#!/usr/bin/env python3
"""Thin zero-dependency Python wrapper for the C++20 `pcb_opt` engine."""

from __future__ import annotations

import argparse
import json
import os
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path
from typing import Any

_SCRIPT_DIR = Path(__file__).resolve().parent
_CPP_DIR = _SCRIPT_DIR.parent / "cpp" / "pcb_optimizer"
_DEFAULT_BUILD_DIR = _CPP_DIR / "build"
_DEFAULT_BIN = _DEFAULT_BUILD_DIR / "pcb_opt"


def ensure_binary(build_if_missing: bool = True) -> Path:
    """Locate `pcb_opt` binary, compiling via CMake + Ninja if needed."""
    env_bin = os.environ.get("PCB_OPT_BIN")
    if env_bin:
        p = Path(env_bin)
        if p.is_file() and os.access(p, os.X_OK):
            return p
        raise FileNotFoundError(f"PCB_OPT_BIN is not executable: {p}")

    if _DEFAULT_BIN.is_file() and os.access(_DEFAULT_BIN, os.X_OK):
        return _DEFAULT_BIN

    if not build_if_missing:
        raise FileNotFoundError(f"pcb_opt binary not found at {_DEFAULT_BIN}")

    cmake = shutil.which("cmake")
    if not cmake:
        raise RuntimeError("cmake is required to build pcb_opt")

    gen_args = ["-G", "Ninja"] if shutil.which("ninja") else []
    subprocess.run(
        [cmake, "-S", str(_CPP_DIR), "-B", str(_DEFAULT_BUILD_DIR), *gen_args, "-DCMAKE_BUILD_TYPE=Release"],
        check=True,
    )
    subprocess.run([cmake, "--build", str(_DEFAULT_BUILD_DIR)], check=True)
    if not _DEFAULT_BIN.is_file():
        raise RuntimeError(f"Build completed but {_DEFAULT_BIN} was not created")
    return _DEFAULT_BIN



def _enrich_rail_currents(board: dict[str, Any]) -> dict[str, Any]:
    """Infer missing rail_currents_a from net_classes/net names so C++ pcb_opt matches audit inference."""
    if str(_SCRIPT_DIR) not in sys.path:
        sys.path.insert(0, str(_SCRIPT_DIR))
    try:
        from _geom.checks_width import resolve_rail_currents
    except Exception:
        return board
    resolved = resolve_rail_currents(board)
    currents_map = resolved[0] if isinstance(resolved, tuple) else resolved
    if not isinstance(currents_map, dict) or not currents_map:
        return board
    merged = {net: round(float(amps), 4) for net, amps in currents_map.items()}
    existing = board.get("rail_currents_a") or board.get("railCurrentsA") or {}
    if isinstance(existing, dict) and {k: round(float(v), 4) for k, v in existing.items() if isinstance(v, (int, float))} == merged:
        return board
    enriched = dict(board)
    enriched["rail_currents_a"] = merged
    return enriched


def _run_json_cmd(args: list[str], board: dict[str, Any], cmd: dict[str, Any] | None = None) -> dict[str, Any]:
    binary = ensure_binary()
    with tempfile.TemporaryDirectory(prefix="pcb_opt_") as tmp:
        tmp_path = Path(tmp)
        in_file = tmp_path / "board.json"
        out_file = tmp_path / "out.json"
        in_file.write_text(json.dumps(_enrich_rail_currents(board)), encoding="utf-8")

        full_args = [str(binary), *args, "--in", str(in_file), "--out", str(out_file)]
        if cmd is not None:
            cmd_file = tmp_path / "cmd.json"
            cmd_file.write_text(json.dumps(cmd), encoding="utf-8")
            full_args.extend(["--cmd", str(cmd_file)])

        proc = subprocess.run(full_args, capture_output=True, text=True)
        if proc.returncode != 0:
            raise RuntimeError(f"pcb_opt failed (rc={proc.returncode}): {proc.stderr.strip()}")
        return json.loads(out_file.read_text(encoding="utf-8"))


def auto_fix(
    board: dict[str, Any],
    passes: str | list[str] = "gloss,shove,power,diff",
    clearance_mm: float = 0.15,
    drill_clearance_mm: float = 0.20,
) -> dict[str, Any]:
    """Run deterministic transactional repair passes on a board dict."""
    pass_str = ",".join(passes) if isinstance(passes, (list, tuple)) else str(passes)
    return _run_json_cmd(
        [
            "--mode", "auto-fix",
            "--passes", pass_str,
            "--clearance", str(clearance_mm),
            "--drill-clearance", str(drill_clearance_mm),
        ],
        board=board,
    )


def inspect_zone(
    board: dict[str, Any],
    x: float,
    y: float,
    radius_mm: float = 3.0,
) -> dict[str, Any]:
    """Inspect entities and minimum navigable corridor_gap_mm around (x, y)."""
    return _run_json_cmd(
        [
            "--mode", "inspect-zone",
            "--x", str(x),
            "--y", str(y),
            "--radius", str(radius_mm),
        ],
        board=board,
    )


def run_primitive(board: dict[str, Any], cmd: dict[str, Any]) -> dict[str, Any]:
    """Execute a compliant routing primitive or nudge_component command."""
    return _run_json_cmd(["--mode", "primitive"], board=board, cmd=cmd)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Thin Python CLI wrapper for C++20 pcb_opt")
    parser.add_argument("--mode", required=True, choices=("auto-fix", "inspect-zone", "primitive"))
    parser.add_argument("--in", dest="in_path", required=True)
    parser.add_argument("--out", dest="out_path")
    parser.add_argument("--cmd", dest="cmd_path")
    parser.add_argument("--passes", default="gloss,shove,power,diff")
    parser.add_argument("--clearance", type=float, default=0.15)
    parser.add_argument("--drill-clearance", type=float, default=0.20)
    parser.add_argument("--x", type=float, default=0.0)
    parser.add_argument("--y", type=float, default=0.0)
    parser.add_argument("--radius", type=float, default=3.0)
    args = parser.parse_args(argv)

    binary = ensure_binary()
    tmp_ctx = None
    effective_in = args.in_path
    try:
        raw_board = json.loads(Path(args.in_path).read_text(encoding="utf-8"))
        if isinstance(raw_board, dict):
            enriched_board = _enrich_rail_currents(raw_board)
            if enriched_board is not raw_board:
                tmp_ctx = tempfile.TemporaryDirectory(prefix="pcb_opt_cli_")
                enriched_path = Path(tmp_ctx.name) / "board_enriched.json"
                enriched_path.write_text(json.dumps(enriched_board), encoding="utf-8")
                effective_in = str(enriched_path)
    except Exception:
        pass
    cli_args = [str(binary), "--mode", args.mode, "--in", effective_in]
    if args.out_path:
        cli_args.extend(["--out", args.out_path])
    if args.mode == "auto-fix":
        cli_args.extend([
            "--passes", args.passes,
            "--clearance", str(args.clearance),
            "--drill-clearance", str(args.drill_clearance),
        ])
    elif args.mode == "inspect-zone":
        cli_args.extend(["--x", str(args.x), "--y", str(args.y), "--radius", str(args.radius)])
    elif args.mode == "primitive":
        if not args.cmd_path:
            parser.error("--cmd is required for --mode primitive")
        cli_args.extend(["--cmd", args.cmd_path])

    try:
        proc = subprocess.run(cli_args, capture_output=False, text=True)
        return proc.returncode
    finally:
        if tmp_ctx is not None:
            tmp_ctx.cleanup()


if __name__ == "__main__":
    sys.exit(main())
