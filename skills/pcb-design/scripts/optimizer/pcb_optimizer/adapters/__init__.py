"""Adapters for external EDA formats (e.g., KiCad pcbnew)."""

from .kicad_adapter import apply_patch_file, apply_patch_to_kicad

__all__ = ["apply_patch_to_kicad", "apply_patch_file"]
