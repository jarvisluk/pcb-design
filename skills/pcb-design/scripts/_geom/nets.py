"""Net classification, protocol rule matching, and rules-manifest exemptions."""

from __future__ import annotations

import fnmatch
import json
import re
from pathlib import Path
from typing import Any

from .models import (
    CheckConfig,
    DEFAULT_KEEPOUT_EXEMPT_CHECKS,
    DEFAULT_RF_EXEMPT_CHECKS,
    DEFAULT_VIA_COUNT_RULES,
    EPS,
    EXPLICIT_SUPERSPEED_RE,
    Finding,
    GND_NET_RE,
    HIGH_SPEED_NET_RE,
    NAMED_DIFF_CLASSES,
    NON_USB3_DIFF_RE,
    POWER_NET_RE,
)


def _matches_any_glob(name: str, patterns: list[str] | tuple[str, ...]) -> bool:
    upper = name.strip().upper()
    for pat in patterns:
        if pat and fnmatch.fnmatchcase(upper, str(pat).strip().upper()):
            return True
    return False


def _manifest_net_classes(config: CheckConfig | None) -> dict[str, list[str]]:
    if not config or not config.rules_manifest:
        return {}
    nc = config.rules_manifest.get("net_classes")
    if not isinstance(nc, dict):
        return {}
    return {
        str(k).strip().lower(): [str(p).strip() for p in v if str(p).strip()]
        for k, v in nc.items()
        if isinstance(v, list)
    }


def _extract_net_tokens(net: str) -> list[str]:
    """Extract base net name and any diff-pair leg names from 'PAIR (P/N)'."""
    s = net.strip()
    tokens = [s]
    if "(" in s and s.endswith(")"):
        prefix, rest = s.split("(", 1)
        if prefix.strip():
            tokens.append(prefix.strip())
        inner = rest[:-1]
        for part in inner.split("/"):
            if part.strip():
                tokens.append(part.strip())
    return tokens


def _match_manifest_diff_rule(
    probe_names: list[str],
    config: CheckConfig,
) -> tuple[str | None, dict[str, Any] | None]:
    manifest = config.rules_manifest or {}
    diff_rules = manifest.get("diff_pairs")
    if not isinstance(diff_rules, dict):
        return None, None
    for pat, raw_rule in diff_rules.items():
        pat_str = str(pat).strip()
        if not pat_str:
            continue
        if any(fnmatch.fnmatchcase(n.upper(), pat_str.upper()) for n in probe_names if n):
            if isinstance(raw_rule, str):
                cls_name = raw_rule.strip()
                base = dict(NAMED_DIFF_CLASSES.get(cls_name.lower(), {}))
                base["class"] = cls_name
                return pat_str, base
            if isinstance(raw_rule, dict):
                cls_name = str(raw_rule.get("class") or "").strip()
                merged = dict(NAMED_DIFF_CLASSES.get(cls_name.lower(), {})) if cls_name else {}
                merged.update(raw_rule)
                return pat_str, merged
    return None, None


def load_rules_manifest(path: str | Path) -> dict[str, Any]:
    p = Path(path)
    data = json.loads(p.read_text(encoding="utf-8"))
    if not isinstance(data, dict):
        raise ValueError(f"Rules manifest must be a JSON object: {path}")
    return data


def _apply_manifest_to_config(cfg: CheckConfig) -> CheckConfig:
    manifest = cfg.rules_manifest
    if not isinstance(manifest, dict):
        return cfg
    nc = _manifest_net_classes(cfg)
    exemptions = manifest.get("exemptions") if isinstance(manifest.get("exemptions"), dict) else {}

    extra_power = [p for p in nc.get("power", []) if p not in cfg.power_net_patterns]
    extra_gnd_stitch = [
        str(p).strip()
        for p in (exemptions.get("gnd_stitching") or [])
        if str(p).strip() and str(p).strip() not in cfg.gnd_stitch_exempt_patterns
    ]
    extra_multi_via = [
        str(p).strip()
        for p in (exemptions.get("multi_via") or [])
        if str(p).strip() and str(p).strip() not in cfg.allow_multi_via_patterns
    ]
    if not (extra_power or extra_gnd_stitch or extra_multi_via):
        return cfg
    return CheckConfig(
        **{
            **{f: getattr(cfg, f) for f in cfg.__dataclass_fields__},
            "power_net_patterns": list(cfg.power_net_patterns) + extra_power,
            "gnd_stitch_exempt_patterns": list(cfg.gnd_stitch_exempt_patterns) + extra_gnd_stitch,
            "allow_multi_via_patterns": list(cfg.allow_multi_via_patterns) + extra_multi_via,
        }
    )


def _match_keepout_zone(
    finding: Finding,
    zones: list[dict[str, Any]],
) -> str | None:
    net_tokens = _extract_net_tokens(finding.net)
    for zone in zones:
        if not isinstance(zone, dict):
            continue
        exempt_checks = zone.get("exempt_checks")
        if exempt_checks is None:
            allowed = set(DEFAULT_KEEPOUT_EXEMPT_CHECKS)
        elif isinstance(exempt_checks, list):
            allowed = {str(c).strip() for c in exempt_checks if str(c).strip()}
        else:
            allowed = set(DEFAULT_KEEPOUT_EXEMPT_CHECKS)
        if "*" not in allowed and finding.check not in allowed:
            continue

        z_nets = zone.get("nets")
        if isinstance(z_nets, list) and z_nets:
            if not any(_matches_any_glob(tok, [str(p) for p in z_nets]) for tok in net_tokens):
                continue

        z_layers = zone.get("layers")
        if isinstance(z_layers, list) and z_layers:
            layer_pats = [str(l).strip().upper() for l in z_layers if str(l).strip()]
            if "ALL" not in layer_pats and not _matches_any_glob(finding.layer, layer_pats):
                continue

        bbox = zone.get("bbox_mm")
        if isinstance(bbox, list) and len(bbox) == 4 and finding.coords_mm:
            x0, y0, x1, y1 = (float(bbox[0]), float(bbox[1]), float(bbox[2]), float(bbox[3]))
            xmin, xmax = min(x0, x1), max(x0, x1)
            ymin, ymax = min(y0, y1), max(y0, y1)
            in_box = any(
                len(pt) >= 2 and xmin - EPS <= float(pt[0]) <= xmax + EPS and ymin - EPS <= float(pt[1]) <= ymax + EPS
                for pt in finding.coords_mm
            )
            if not in_box:
                continue

        return str(zone.get("name") or zone.get("kind") or "keepout_zone")
    return None


_ACUTE_BAD_ANGLE_KINDS = frozenset({"acute_micro_hook", "acute_angle", "acute_junction"})
_RF_FEEDLINE_RE = re.compile(r"(?:FEED(?:LINE)?|50OHM|50_OHM)", re.IGNORECASE)


def _apply_manifest_exemptions(findings: list[Finding], config: CheckConfig) -> list[Finding]:
    manifest = config.rules_manifest
    if not isinstance(manifest, dict):
        return findings
    exemptions = manifest.get("exemptions")
    if not isinstance(exemptions, dict):
        return findings

    rf_nets = [str(p).strip() for p in (exemptions.get("rf_nets") or []) if str(p).strip()]
    zones = exemptions.get("keepout_zones") if isinstance(exemptions.get("keepout_zones"), list) else []
    by_check = exemptions.get("by_check") if isinstance(exemptions.get("by_check"), dict) else {}

    out: list[Finding] = []
    for f in findings:
        # Keep acute micro-hooks / acute angles strict even inside RF/keepout zones.
        if f.check == "bad_angle" and str(f.details.get("kind") or "") in _ACUTE_BAD_ANGLE_KINDS:
            out.append(f)
            continue

        reason: str | None = None
        net_tokens = _extract_net_tokens(f.net)

        if f.check in by_check and isinstance(by_check[f.check], list):
            pats = [str(p).strip() for p in by_check[f.check] if str(p).strip()]
            if any(_matches_any_glob(tok, pats) for tok in net_tokens):
                reason = f"manifest:exemptions.by_check.{f.check}"

        if reason is None and rf_nets and f.check in DEFAULT_RF_EXEMPT_CHECKS:
            if not (f.check == "trace_width_uniformity" and any(_RF_FEEDLINE_RE.search(tok) for tok in net_tokens)):
                if any(_matches_any_glob(tok, rf_nets) for tok in net_tokens):
                    reason = "manifest:exemptions.rf_nets"

        if reason is None and zones:
            zone_name = _match_keepout_zone(f, zones)
            if zone_name:
                reason = f"manifest:keepout:{zone_name}"

        if reason is not None:
            # Never silently drop: always downgrade to INFO with explicit reason.
            f.severity = "INFO"
            f.details = {**f.details, "exempted_by": reason, "exempt_reason": reason}
            if reason not in f.message:
                f.message = f"{f.message} [downgraded to INFO: {reason}]"
            out.append(f)
            continue
        out.append(f)
    return out


def is_gnd_net(net: str, extra_patterns: list[str] | None = None) -> bool:
    name = net.strip()
    if GND_NET_RE.match(name):
        return True
    if extra_patterns and _matches_any_glob(name, extra_patterns):
        return True
    return False


def is_power_net(
    net: str,
    extra_patterns: list[str],
    signal_patterns: list[str] | None = None,
) -> bool:
    name = net.strip()
    if is_gnd_net(name):
        return False
    if signal_patterns and _matches_any_glob(name, signal_patterns):
        return False
    if extra_patterns and _matches_any_glob(name, extra_patterns):
        return True
    if POWER_NET_RE.match(name):
        return True
    return False


def is_high_speed_or_rf(
    net: str,
    diff_net_set: set[str],
    extra_hs_patterns: list[str] | None = None,
) -> bool:
    if net in diff_net_set:
        return True
    if extra_hs_patterns and _matches_any_glob(net, extra_hs_patterns):
        return True
    return bool(HIGH_SPEED_NET_RE.search(net))


def _match_via_count_limit(net: str, config: CheckConfig) -> tuple[int | None, str | None]:
    """Return (max_vias, matched_rule_name) for net, with user overrides taking precedence."""
    for pat, max_vias in config.via_count_limits:
        if fnmatch.fnmatchcase(net.upper(), pat.upper()):
            return max_vias, f"override:{pat}"
    pat_str, manifest_rule = _match_manifest_diff_rule([net], config)
    if manifest_rule is not None and "max_vias" in manifest_rule:
        mv = manifest_rule.get("max_vias")
        if mv is None:
            return None, f"manifest:{manifest_rule.get('class') or pat_str}"
        return int(mv), f"manifest:{manifest_rule.get('class') or pat_str}"
    is_non_usb3 = bool(NON_USB3_DIFF_RE.search(net)) and not bool(EXPLICIT_SUPERSPEED_RE.search(net))
    for rule_name, pattern, max_vias in DEFAULT_VIA_COUNT_RULES:
        if rule_name.startswith("usb3") and is_non_usb3:
            continue
        if pattern.search(net):
            return max_vias, rule_name
    return None, None


def _match_diff_rule(name: str, rules: tuple[tuple[str, re.Pattern[str], float], ...]) -> tuple[float | None, str | None]:
    is_non_usb3 = bool(NON_USB3_DIFF_RE.search(name)) and not bool(EXPLICIT_SUPERSPEED_RE.search(name))
    for rule_name, pat, val in rules:
        if rule_name.startswith("usb3") and is_non_usb3:
            continue
        if pat.search(name):
            return val, rule_name
    return None, None
