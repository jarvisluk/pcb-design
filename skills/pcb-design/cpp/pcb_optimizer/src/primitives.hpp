#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

#include "board.hpp"
#include "geom2d.hpp"
#include "json_min.hpp"

namespace pcb::primitives {

struct PrimitiveResult {
  bool ok = false;
  std::string message;
  Violation violation;
};

// 1. fanout_pad: orthogonal exit from pad center with neck <= 0.6 mm, then step up to trunk width
inline PrimitiveResult fanout_pad(
    Board& board,
    PatchLog* log,
    const std::string& pad_id,
    double dir_deg,
    double trunk_width,
    double total_len = 1.2,
    double neck_len = 0.5,
    double neck_width = 0.15) {
  const Pad* pad = nullptr;
  for (const auto& p : board.pads) {
    if (p.id == pad_id) {
      pad = &p;
      break;
    }
  }
  if (!pad) return {false, "pad_not_found: " + pad_id, {}};

  // Snap to orthogonal 0/90/180/270 degrees relative to pad
  double snapped_deg = std::round(dir_deg / 90.0) * 90.0;
  double rad = snapped_deg * (geom::kPi / 180.0);
  geom::Vec2 d{std::cos(rad), std::sin(rad)};

  double clamped_neck = std::clamp(neck_len, 0.15, board.rules.fanout_neck_max_mm);
  if (total_len < clamped_neck + 0.1) total_len = clamped_neck + 0.5;
  double safe_neck_w = std::min({neck_width, trunk_width, std::max(0.10, std::min(pad->w, pad->h))});

  geom::Vec2 p0{pad->x, pad->y};
  geom::Vec2 p1 = p0 + d * clamped_neck;
  geom::Vec2 p2 = p0 + d * total_len;

  Transaction tx(board);
  tx.begin();
  Track t_neck;
  t_neck.net = pad->net;
  t_neck.layer = pad->is_th ? "Top" : pad->layer;
  t_neck.x1 = p0.x; t_neck.y1 = p0.y;
  t_neck.x2 = p1.x; t_neck.y2 = p1.y;
  t_neck.width = safe_neck_w;
  tx.add_track(t_neck);

  Track t_trunk;
  t_trunk.net = pad->net;
  t_trunk.layer = t_neck.layer;
  t_trunk.x1 = p1.x; t_trunk.y1 = p1.y;
  t_trunk.x2 = p2.x; t_trunk.y2 = p2.y;
  t_trunk.width = trunk_width;
  tx.add_track(t_trunk);

  Violation v;
  if (!tx.commit(log, &v)) {
    if (log) log->record_blocked("fanout_pad", pad->id, pad->net, v.kind, v.x, v.y);
    return {false, "collision: " + v.kind, v};
  }
  return {true, "ok", {}};
}

// Helper: expand polyline into octilinear (0/45/90) points with 90-deg corner chamfer
inline std::vector<geom::Vec2> make_octilinear_path(const std::vector<geom::Vec2>& waypoints,
                                                    double chamfer_mm = 0.25) {
  std::vector<geom::Vec2> raw;
  for (size_t i = 0; i < waypoints.size(); ++i) {
    if (raw.empty() || geom::dist(raw.back(), waypoints[i]) > 1e-4) {
      raw.push_back(waypoints[i]);
    }
  }
  if (raw.size() < 2) return raw;

  // Step 1: decompose any non-octilinear hop into octilinear dogleg (45 deg + H/V)
  std::vector<geom::Vec2> oct;
  oct.push_back(raw[0]);
  for (size_t i = 1; i < raw.size(); ++i) {
    geom::Vec2 a = oct.back();
    geom::Vec2 b = raw[i];
    double dx = b.x - a.x;
    double dy = b.y - a.y;
    double adx = std::fabs(dx);
    double ady = std::fabs(dy);
    if (adx < 1e-4 || ady < 1e-4 || std::fabs(adx - ady) < 1e-4) {
      oct.push_back(b);
    } else {
      double m = std::min(adx, ady);
      geom::Vec2 mid{a.x + (dx >= 0 ? m : -m), a.y + (dy >= 0 ? m : -m)};
      if (geom::dist(a, mid) > 0.05) oct.push_back(mid);
      oct.push_back(b);
    }
  }

  // Step 2: chamfer any ~90-degree corners into 45-degree miters
  if (oct.size() < 3) return oct;
  std::vector<geom::Vec2> out;
  out.push_back(oct.front());
  for (size_t i = 1; i + 1 < oct.size(); ++i) {
    geom::Vec2 prev = out.back();
    geom::Vec2 curr = oct[i];
    geom::Vec2 next = oct[i + 1];
    geom::Vec2 v1 = curr - prev;
    geom::Vec2 v2 = next - curr;
    double l1 = v1.norm();
    double l2 = v2.norm();
    double turn = geom::turn_angle_deg(v1, v2);
    if (turn >= 85.0 && turn <= 95.0 && l1 > 0.12 && l2 > 0.12) {
      double c = std::min({chamfer_mm, l1 * 0.4, l2 * 0.4});
      geom::Vec2 p_in = curr - v1.normalized() * c;
      geom::Vec2 p_out = curr + v2.normalized() * c;
      if (geom::dist(out.back(), p_in) > 0.05) out.push_back(p_in);
      out.push_back(p_out);
    } else {
      if (geom::dist(out.back(), curr) > 0.05) out.push_back(curr);
    }
  }
  if (geom::dist(out.back(), oct.back()) > 0.05) {
    out.push_back(oct.back());
  } else if (out.size() >= 2) {
    out.back() = oct.back();
  }
  return out;
}

// 2. route_octilinear
inline PrimitiveResult route_octilinear(
    Board& board,
    PatchLog* log,
    const std::string& net,
    const std::string& layer,
    const std::vector<geom::Vec2>& waypoints,
    double width,
    double chamfer_mm = 0.25) {
  auto pts = make_octilinear_path(waypoints, chamfer_mm);
  if (pts.size() < 2) return {false, "insufficient_waypoints", {}};

  Transaction tx(board);
  tx.begin();
  std::string nl = norm_layer(layer);
  for (size_t i = 0; i + 1 < pts.size(); ++i) {
    if (geom::dist(pts[i], pts[i + 1]) < 0.05) continue;
    Track tr;
    tr.net = net;
    tr.layer = nl;
    tr.x1 = pts[i].x; tr.y1 = pts[i].y;
    tr.x2 = pts[i + 1].x; tr.y2 = pts[i + 1].y;
    tr.width = width;
    tx.add_track(tr);
  }
  Violation v;
  if (!tx.commit(log, &v)) {
    if (log) log->record_blocked("route_octilinear", net, net, v.kind, v.x, v.y);
    return {false, "collision: " + v.kind, v};
  }
  return {true, "ok", {}};
}

// 3. route_diff_centerline: locked-step symmetric P/N tracks + paired vias + symmetric GND return vias
inline PrimitiveResult route_diff_centerline(
    Board& board,
    PatchLog* log,
    const std::string& p_net,
    const std::string& n_net,
    const std::string& layer,
    const std::vector<geom::Vec2>& centerline,
    double width,
    double gap,
    bool add_transition_vias = false,
    const std::string& end_layer = "Bottom",
    const std::string& gnd_net = "GND") {
  auto pts = make_octilinear_path(centerline, 0.30);
  if (pts.size() < 2) return {false, "insufficient_centerline", {}};

  double half_pitch = (width + gap) * 0.5;
  std::string nl = norm_layer(layer);

  // Build parallel offset vertices using mitered segment normals
  std::vector<geom::Vec2> p_pts(pts.size()), n_pts(pts.size());
  for (size_t i = 0; i < pts.size(); ++i) {
    geom::Vec2 normal;
    if (i == 0) {
      normal = (pts[1] - pts[0]).normalized().perp();
    } else if (i + 1 == pts.size()) {
      normal = (pts[i] - pts[i - 1]).normalized().perp();
    } else {
      geom::Vec2 n1 = (pts[i] - pts[i - 1]).normalized().perp();
      geom::Vec2 n2 = (pts[i + 1] - pts[i]).normalized().perp();
      geom::Vec2 bis = (n1 + n2).normalized();
      double denom = bis.dot(n1);
      double scale = (std::fabs(denom) > 0.25) ? (1.0 / denom) : 1.0;
      normal = bis * std::clamp(scale, 1.0, 2.0);
    }
    p_pts[i] = pts[i] + normal * half_pitch;
    n_pts[i] = pts[i] - normal * half_pitch;
  }

  Transaction tx(board);
  tx.begin();
  for (size_t i = 0; i + 1 < pts.size(); ++i) {
    Track tp;
    tp.net = p_net;
    tp.layer = nl;
    tp.x1 = p_pts[i].x; tp.y1 = p_pts[i].y;
    tp.x2 = p_pts[i + 1].x; tp.y2 = p_pts[i + 1].y;
    tp.width = width;
    tx.add_track(tp);

    Track tn;
    tn.net = n_net;
    tn.layer = nl;
    tn.x1 = n_pts[i].x; tn.y1 = n_pts[i].y;
    tn.x2 = n_pts[i + 1].x; tn.y2 = n_pts[i + 1].y;
    tn.width = width;
    tx.add_track(tn);
  }

  if (add_transition_vias) {
    std::string el = norm_layer(end_layer);
    geom::Vec2 end_p = p_pts.back();
    geom::Vec2 end_n = n_pts.back();
    geom::Vec2 pair_dir = (end_p - end_n).normalized();
    double vd = board.rules.default_via_d_mm;
    double vh = board.rules.default_via_hole_mm;
    // Ensure signal vias don't violate min_clearance
    double min_center_dist = std::max(vd + board.rules.min_clearance_mm + 0.05,
                                      vh + board.rules.min_hole_to_hole_mm + 0.05);
    geom::Vec2 mid = (end_p + end_n) * 0.5;
    geom::Vec2 vp_pos = end_p;
    geom::Vec2 vn_pos = end_n;
    if (geom::dist(vp_pos, vn_pos) < min_center_dist) {
      vp_pos = mid + pair_dir * (min_center_dist * 0.5);
      vn_pos = mid - pair_dir * (min_center_dist * 0.5);
    }

    Via vp; vp.net = p_net; vp.x = vp_pos.x; vp.y = vp_pos.y;
    vp.diameter = vd; vp.hole = vh; vp.start_layer = nl; vp.end_layer = el;
    tx.add_via(vp);

    Via vn; vn.net = n_net; vn.x = vn_pos.x; vn.y = vn_pos.y;
    vn.diameter = vd; vn.hole = vh; vn.start_layer = nl; vn.end_layer = el;
    tx.add_via(vn);

    // Symmetric GND return stitching vias flanking the signal pair
    double gnd_offset = std::max(min_center_dist * 1.5, vd + board.rules.min_drill_to_copper_mm + 0.4);
    geom::Vec2 vg1_pos = mid + pair_dir * gnd_offset;
    geom::Vec2 vg2_pos = mid - pair_dir * gnd_offset;

    Via vg1; vg1.net = gnd_net; vg1.x = vg1_pos.x; vg1.y = vg1_pos.y;
    vg1.diameter = vd; vg1.hole = vh; vg1.start_layer = nl; vg1.end_layer = el;
    tx.add_via(vg1);

    Via vg2; vg2.net = gnd_net; vg2.x = vg2_pos.x; vg2.y = vg2_pos.y;
    vg2.diameter = vd; vg2.hole = vh; vg2.start_layer = nl; vg2.end_layer = el;
    tx.add_via(vg2);
  }

  Violation v;
  if (!tx.commit(log, &v)) {
    if (log) log->record_blocked("route_diff_centerline", p_net + "/" + n_net, p_net, v.kind, v.x, v.y);
    return {false, "collision: " + v.kind, v};
  }
  return {true, "ok", {}};
}

// 4. place_power_via_array: search collision-free slots around (x, y) using spatial hash
inline int place_power_via_array(
    Board& board,
    PatchLog* log,
    const std::string& net,
    double x,
    double y,
    int count = 4,
    double diameter = 0.0,
    double hole = 0.0,
    double pitch = 0.0,
    const std::string& start_layer = "Top",
    const std::string& end_layer = "Bottom",
    int max_rings = 6) {
  double vd = diameter > 0.0 ? diameter : board.rules.default_via_d_mm;
  double vh = hole > 0.0 ? hole : board.rules.default_via_hole_mm;
  double min_pitch = std::max(vd + 0.15, vh + board.rules.min_hole_to_hole_mm + 0.05);
  double step = pitch >= min_pitch ? pitch : min_pitch;

  int placed = 0;
  for (int r = 0; r <= max_rings && placed < count; ++r) {
    for (int gy = -r; gy <= r && placed < count; ++gy) {
      for (int gx = -r; gx <= r && placed < count; ++gx) {
        if (r > 0 && std::max(std::abs(gx), std::abs(gy)) != r) continue;
        Via cand;
        cand.net = net;
        cand.x = x + gx * step;
        cand.y = y + gy * step;
        cand.diameter = vd;
        cand.hole = vh;
        cand.start_layer = norm_layer(start_layer);
        cand.end_layer = norm_layer(end_layer);

        Transaction tx(board);
        tx.begin();
        tx.add_via(cand);
        if (tx.commit(log)) {
          ++placed;
        }
      }
    }
  }
  return placed;
}

// 5. inspect_zone: entity inventory + minimum navigable corridor_gap_mm
inline json::Value inspect_zone(const Board& board, double x, double y, double radius_mm) {
  geom::AABB qbox{x - radius_mm, y - radius_mm, x + radius_mm, y + radius_mm};
  auto cands = board.grid.query(qbox);

  struct Obstacle {
    EntityRef ref;
    std::string net;
    std::string layer;
  };
  std::vector<Obstacle> obs;

  json::Value tracks_j = json::Value::array();
  json::Value vias_j = json::Value::array();
  json::Value pads_j = json::Value::array();
  json::Value comps_j = json::Value::array();

  geom::Vec2 center{x, y};
  for (const auto& ref : cands) {
    if (ref.kind == EntityKind::Track) {
      const auto& t = board.tracks[ref.index];
      if (!t.alive) continue;
      if (geom::dist_point_segment(center, t.a(), t.b()) - t.width * 0.5 <= radius_mm) {
        tracks_j.push_back(t.to_json());
        obs.push_back({ref, t.net, t.layer});
      }
    } else if (ref.kind == EntityKind::Via) {
      const auto& v = board.vias[ref.index];
      if (!v.alive) continue;
      if (geom::dist(center, {v.x, v.y}) - v.diameter * 0.5 <= radius_mm) {
        vias_j.push_back(v.to_json());
        obs.push_back({ref, v.net, "Multi"});
      }
    } else if (ref.kind == EntityKind::Pad) {
      const auto& p = board.pads[ref.index];
      if (geom::dist_point_obb(center, p.obb()) <= radius_mm) {
        json::Value pj = json::Value::object();
        pj.set("id", p.id);
        pj.set("comp_id", p.comp_id);
        pj.set("net", p.net);
        pj.set("layer", p.layer);
        pj.set("x", p.x);
        pj.set("y", p.y);
        pj.set("w", p.w);
        pj.set("h", p.h);
        pj.set("rotation", p.rotation_deg);
        pads_j.push_back(std::move(pj));
        obs.push_back({ref, p.net, p.is_th ? "Multi" : p.layer});
      }
    } else if (ref.kind == EntityKind::Component) {
      const auto& c = board.components[ref.index];
      if (geom::dist_point_obb(center, c.obb()) <= radius_mm) {
        json::Value cj = json::Value::object();
        cj.set("ref", c.ref);
        cj.set("layer", c.layer);
        cj.set("x", c.x);
        cj.set("y", c.y);
        cj.set("w", c.w);
        cj.set("h", c.h);
        cj.set("rotation", c.rotation_deg);
        comps_j.push_back(std::move(cj));
      }
    }
  }

  // Compute exact minimum edge-to-edge corridor gap between distinct-net copper obstacles
  double min_gap = radius_mm * 2.0;
  bool found_pair = false;
  auto pair_clearance = [&](const Obstacle& a, const Obstacle& b) -> double {
    if (a.ref.kind == EntityKind::Track && b.ref.kind == EntityKind::Track) {
      return geom::clearance_capsule_capsule(board.tracks[a.ref.index].seg(), board.tracks[b.ref.index].seg());
    }
    if (a.ref.kind == EntityKind::Track && b.ref.kind == EntityKind::Via) {
      return geom::clearance_capsule_circle(board.tracks[a.ref.index].seg(), board.vias[b.ref.index].copper_circle());
    }
    if (a.ref.kind == EntityKind::Via && b.ref.kind == EntityKind::Track) {
      return geom::clearance_capsule_circle(board.tracks[b.ref.index].seg(), board.vias[a.ref.index].copper_circle());
    }
    if (a.ref.kind == EntityKind::Track && b.ref.kind == EntityKind::Pad) {
      return geom::clearance_capsule_obb(board.tracks[a.ref.index].seg(), board.pads[b.ref.index].obb());
    }
    if (a.ref.kind == EntityKind::Pad && b.ref.kind == EntityKind::Track) {
      return geom::clearance_capsule_obb(board.tracks[b.ref.index].seg(), board.pads[a.ref.index].obb());
    }
    if (a.ref.kind == EntityKind::Via && b.ref.kind == EntityKind::Via) {
      return geom::clearance_circle_circle(board.vias[a.ref.index].copper_circle(), board.vias[b.ref.index].copper_circle());
    }
    if (a.ref.kind == EntityKind::Via && b.ref.kind == EntityKind::Pad) {
      return geom::clearance_circle_obb(board.vias[a.ref.index].copper_circle(), board.pads[b.ref.index].obb());
    }
    if (a.ref.kind == EntityKind::Pad && b.ref.kind == EntityKind::Via) {
      return geom::clearance_circle_obb(board.vias[b.ref.index].copper_circle(), board.pads[a.ref.index].obb());
    }
    return geom::dist_obb_obb(board.pads[a.ref.index].obb(), board.pads[b.ref.index].obb());
  };

  for (size_t i = 0; i < obs.size(); ++i) {
    for (size_t j = i + 1; j < obs.size(); ++j) {
      if (!obs[i].net.empty() && obs[i].net == obs[j].net) continue;
      if (!layers_conflict(obs[i].layer, obs[j].layer)) continue;
      double g = pair_clearance(obs[i], obs[j]);
      if (!found_pair || g < min_gap) {
        min_gap = g;
        found_pair = true;
      }
    }
  }

  json::Value out = json::Value::object();
  out.set("x", x);
  out.set("y", y);
  out.set("radius_mm", radius_mm);
  out.set("corridor_gap_mm", found_pair ? min_gap : radius_mm * 2.0);
  out.set("counts", [&]() {
    json::Value c = json::Value::object();
    c.set("tracks", static_cast<int>(tracks_j.as_array().size()));
    c.set("vias", static_cast<int>(vias_j.as_array().size()));
    c.set("pads", static_cast<int>(pads_j.as_array().size()));
    c.set("components", static_cast<int>(comps_j.as_array().size()));
    return c;
  }());
  out.set("tracks", std::move(tracks_j));
  out.set("vias", std::move(vias_j));
  out.set("pads", std::move(pads_j));
  out.set("components", std::move(comps_j));
  return out;
}

// 6. nudge_component: transactional move + stretch attached track endpoints
inline PrimitiveResult nudge_component(
    Board& board,
    PatchLog* log,
    const std::string& ref,
    double dx,
    double dy) {
  size_t comp_idx = static_cast<size_t>(-1);
  for (size_t i = 0; i < board.components.size(); ++i) {
    if (board.components[i].ref == ref) {
      comp_idx = i;
      break;
    }
  }
  if (comp_idx == static_cast<size_t>(-1)) {
    return {false, "component_not_found: " + ref, {}};
  }

  const auto& comp = board.components[comp_idx];
  std::vector<size_t> attached_pads;
  for (size_t i = 0; i < board.pads.size(); ++i) {
    const auto& p = board.pads[i];
    if (p.comp_id == ref || (p.comp_id.empty() && geom::point_in_obb({p.x, p.y}, comp.obb(), 0.25))) {
      attached_pads.push_back(i);
    }
  }

  Transaction tx(board);
  tx.begin();
  tx.move_component(comp_idx, dx, dy);

  for (size_t pidx : attached_pads) {
    const Pad old_p = board.pads[pidx];
    tx.move_pad(pidx, dx, dy);
    // Stretch any track endpoint anchored on old pad center
    auto cands = board.grid.query(old_p.obb().bbox(0.15));
    for (const auto& cref : cands) {
      if (cref.kind != EntityKind::Track) continue;
      auto& tr = board.tracks[cref.index];
      if (!tr.alive) continue;
      if (!old_p.net.empty() && tr.net != old_p.net) continue;
      bool m1 = geom::dist(tr.a(), {old_p.x, old_p.y}) < 0.08;
      bool m2 = geom::dist(tr.b(), {old_p.x, old_p.y}) < 0.08;
      if (m1 || m2) {
        Track nt = tr;
        if (m1) { nt.x1 += dx; nt.y1 += dy; }
        if (m2) { nt.x2 += dx; nt.y2 += dy; }
        tx.modify_track(cref.index, nt);
      }
    }
  }

  Violation v;
  if (!tx.commit(log, &v)) {
    if (log) log->record_blocked("nudge_component", ref, "", v.kind, v.x, v.y);
    return {false, "collision: " + v.kind, v};
  }
  return {true, "ok", {}};
}

}  // namespace pcb::primitives
