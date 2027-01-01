#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "board.hpp"
#include "geom2d.hpp"
#include "primitives.hpp"

namespace pcb::passes {

using Clock = std::chrono::steady_clock;

inline double elapsed_ms(Clock::time_point t0) {
  return std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
}

// Helper: find alive tracks touching point p (within tol) on same net+layer
inline std::vector<size_t> find_incident_tracks(const Board& board, const std::string& net,
                                                const std::string& layer, geom::Vec2 p,
                                                double tol = 0.015) {
  std::vector<size_t> out;
  auto cands = board.grid.query({p.x - tol, p.y - tol, p.x + tol, p.y + tol});
  for (const auto& ref : cands) {
    if (ref.kind != EntityKind::Track) continue;
    const auto& t = board.tracks[ref.index];
    if (!t.alive || t.net != net || t.layer != layer) continue;
    if (geom::dist(t.a(), p) <= tol || geom::dist(t.b(), p) <= tol) {
      out.push_back(ref.index);
    }
  }
  return out;
}

// =============================================================================
// Pass 1: gloss_pass
// - Collinear merge
// - [85°, 95°] 90-degree corner auto-chamfer to 45-degree miter
// - 3-segment Z micro-jog kink straightening
// - 0°/45° staircase folding
// - Non-standard micro-angle snapping
// =============================================================================
inline PassStats gloss_pass(Board& board, PatchLog& log) {
  auto t0 = Clock::now();
  PassStats stats;
  stats.name = "gloss";
  constexpr double kTol = 0.015;

  // 1a. Collinear merge
  bool merged_any = true;
  int merge_iters = 0;
  while (merged_any && merge_iters < 4) {
    merged_any = false;
    ++merge_iters;
    size_t n = board.tracks.size();
    for (size_t i = 0; i < n; ++i) {
      if (!board.tracks[i].alive) continue;
      Track t1 = board.tracks[i];
      // Check endpoint b
      auto inc = find_incident_tracks(board, t1.net, t1.layer, t1.b(), kTol);
      if (inc.size() != 2) continue;
      size_t j = (inc[0] == i) ? inc[1] : inc[0];
      if (!board.tracks[j].alive || j == i) continue;
      Track t2 = board.tracks[j];
      if (std::fabs(t1.width - t2.width) > 0.005) continue;
      geom::Vec2 p_shared = t1.b();
      geom::Vec2 far2 = (geom::dist(t2.a(), p_shared) <= kTol) ? t2.b() : t2.a();
      geom::Vec2 v1 = p_shared - t1.a();
      geom::Vec2 v2 = far2 - p_shared;
      if (geom::turn_angle_deg(v1, v2) < 1.5 && geom::dist(t1.a(), far2) > t1.length()) {
        Transaction tx(board);
        tx.begin();
        Track merged = t1;
        merged.x2 = far2.x;
        merged.y2 = far2.y;
        tx.remove_track(j);
        tx.modify_track(i, merged);
        if (tx.commit(&log)) {
          ++stats.fixed;
          merged_any = true;
        } else {
          ++stats.rolled_back;
        }
      }
    }
  }

  // 1b. 3-segment Z-shaped micro-jog kink straightening
  size_t n = board.tracks.size();
  for (size_t mid_idx = 0; mid_idx < n; ++mid_idx) {
    if (!board.tracks[mid_idx].alive) continue;
    Track tm = board.tracks[mid_idx];
    double mlen = tm.length();
    if (mlen < 1e-4 || mlen > 0.35) continue;

    auto inc_a = find_incident_tracks(board, tm.net, tm.layer, tm.a(), kTol);
    auto inc_b = find_incident_tracks(board, tm.net, tm.layer, tm.b(), kTol);
    if (inc_a.size() != 2 || inc_b.size() != 2) continue;
    size_t i1 = (inc_a[0] == mid_idx) ? inc_a[1] : inc_a[0];
    size_t i2 = (inc_b[0] == mid_idx) ? inc_b[1] : inc_b[0];
    if (i1 == i2 || !board.tracks[i1].alive || !board.tracks[i2].alive) continue;

    Track t1 = board.tracks[i1];
    Track t2 = board.tracks[i2];
    if (std::fabs(t1.width - tm.width) > 0.01 || std::fabs(t2.width - tm.width) > 0.01) continue;

    geom::Vec2 p0 = (geom::dist(t1.a(), tm.a()) <= kTol) ? t1.b() : t1.a();
    geom::Vec2 p3 = (geom::dist(t2.a(), tm.b()) <= kTol) ? t2.b() : t2.a();
    geom::Vec2 v1 = tm.a() - p0;
    geom::Vec2 v2 = p3 - tm.b();
    double ang1 = geom::angle_deg(v1);
    double ang2 = geom::angle_deg(v2);
    double perp_turn = geom::turn_angle_deg(v1, tm.b() - tm.a());

    // Parallel outer segments with small perpendicular kink between them
    if (geom::abs_angle_diff_deg(ang1, ang2) < 5.0 && perp_turn >= 70.0 && perp_turn <= 110.0) {
      // Straighten by snapping p3 side directly from p0 to p3 (if short angle deviation) or direct line
      double direct_len = geom::dist(p0, p3);
      if (direct_len > mlen * 2.0) {
        Transaction tx(board);
        tx.begin();
        Track direct = t1;
        direct.x1 = p0.x; direct.y1 = p0.y;
        direct.x2 = p3.x; direct.y2 = p3.y;
        tx.remove_track(mid_idx);
        tx.remove_track(i2);
        tx.modify_track(i1, direct);
        if (tx.commit(&log)) {
          ++stats.fixed;
        } else {
          ++stats.rolled_back;
        }
      }
    }
  }

  // 1c. [85°, 95°] 90-degree corner auto-chamfer to 45-degree miter
  n = board.tracks.size();
  for (size_t i = 0; i < n; ++i) {
    if (!board.tracks[i].alive) continue;
    Track t1 = board.tracks[i];
    if (t1.length() < 0.25) continue;
    auto inc = find_incident_tracks(board, t1.net, t1.layer, t1.b(), kTol);
    if (inc.size() != 2) continue;
    size_t j = (inc[0] == i) ? inc[1] : inc[0];
    if (j <= i || !board.tracks[j].alive) continue;
    Track t2 = board.tracks[j];
    if (t2.length() < 0.25) continue;
    if (std::fabs(t1.width - t2.width) > 0.01) continue;

    geom::Vec2 corner = t1.b();
    bool t2_starts_at_corner = geom::dist(t2.a(), corner) <= kTol;
    geom::Vec2 p_other = t2_starts_at_corner ? t2.b() : t2.a();
    geom::Vec2 v1 = corner - t1.a();
    geom::Vec2 v2 = p_other - corner;
    double turn = geom::turn_angle_deg(v1, v2);
    if (turn >= 85.0 && turn <= 95.0) {
      double c = std::min({0.25, t1.length() * 0.35, t2.length() * 0.35});
      if (c < 0.08) continue;
      geom::Vec2 p_in = corner - v1.normalized() * c;
      geom::Vec2 p_out = corner + v2.normalized() * c;

      Track nt1 = t1;
      nt1.x2 = p_in.x; nt1.y2 = p_in.y;

      Track nt2 = t2;
      if (t2_starts_at_corner) {
        nt2.x1 = p_out.x; nt2.y1 = p_out.y;
      } else {
        nt2.x2 = p_out.x; nt2.y2 = p_out.y;
      }

      Track miter;
      miter.net = t1.net;
      miter.layer = t1.layer;
      miter.x1 = p_in.x; miter.y1 = p_in.y;
      miter.x2 = p_out.x; miter.y2 = p_out.y;
      miter.width = t1.width;

      Transaction tx(board);
      tx.begin();
      tx.modify_track(i, nt1);
      tx.modify_track(j, nt2);
      tx.add_track(miter);
      if (tx.commit(&log)) {
        ++stats.fixed;
      } else {
        ++stats.rolled_back;
      }
    }
  }

  // 1d. 0°/45° staircase folding (collapse short alternating micro-steps)
  n = board.tracks.size();
  for (size_t i = 0; i < n; ++i) {
    if (!board.tracks[i].alive) continue;
    Track t1 = board.tracks[i];
    if (t1.length() > 0.35 || t1.length() < 0.03) continue;
    auto inc = find_incident_tracks(board, t1.net, t1.layer, t1.b(), kTol);
    if (inc.size() != 2) continue;
    size_t j = (inc[0] == i) ? inc[1] : inc[0];
    if (!board.tracks[j].alive) continue;
    Track t2 = board.tracks[j];
    if (t2.length() > 0.35 || t2.length() < 0.03) continue;
    if (std::fabs(t1.width - t2.width) > 0.01) continue;
    geom::Vec2 p_end = (geom::dist(t2.a(), t1.b()) <= kTol) ? t2.b() : t2.a();
    geom::Vec2 v1 = t1.b() - t1.a();
    geom::Vec2 v2 = p_end - t1.b();
    double turn = geom::turn_angle_deg(v1, v2);
    if (turn >= 40.0 && turn <= 50.0) {
      double chord_deg = geom::angle_deg(p_end - t1.a());
      if (geom::is_octilinear_deg(chord_deg, 3.0)) {
        Track folded = t1;
        folded.x2 = p_end.x;
        folded.y2 = p_end.y;
        Transaction tx(board);
        tx.begin();
        tx.remove_track(j);
        tx.modify_track(i, folded);
        if (tx.commit(&log)) {
          ++stats.fixed;
        } else {
          ++stats.rolled_back;
        }
      }
    }
  }

  // 1e. Micro-angle snapping (tracks within 3° of octilinear and endpoint shift <= 0.05 mm)
  n = board.tracks.size();
  for (size_t i = 0; i < n; ++i) {
    if (!board.tracks[i].alive) continue;
    Track t = board.tracks[i];
    double deg = geom::angle_deg(t.b() - t.a());
    double target = geom::nearest_octilinear_deg(deg);
    double diff = std::fabs(geom::normalize_deg_180(deg - target));
    if (diff > 0.25 && diff <= 3.0) {
      double len = t.length();
      double rad = target * (geom::kPi / 180.0);
      geom::Vec2 new_b{t.x1 + std::cos(rad) * len, t.y1 + std::sin(rad) * len};
      if (geom::dist(new_b, t.b()) <= 0.05) {
        // Only snap if end is free (no connected tracks at b)
        if (find_incident_tracks(board, t.net, t.layer, t.b(), kTol).size() <= 1) {
          Track nt = t;
          nt.x2 = new_b.x;
          nt.y2 = new_b.y;
          Transaction tx(board);
          tx.begin();
          tx.modify_track(i, nt);
          if (tx.commit(&log)) {
            ++stats.fixed;
          } else {
            ++stats.rolled_back;
          }
        }
      }
    }
  }

  stats.elapsed_ms = elapsed_ms(t0);
  return stats;
}

// =============================================================================
// Pass 2: shove_pass
// - Resolves grazing trace_to_trace_pad_clearance and drill_to_copper violations
// - Steps along normal in 0.05 mm increments up to 0.30 mm
// - Supports 1-level cascading shove of a normal (non-power, non-diff) signal trace
// =============================================================================
inline PassStats shove_pass(Board& board, PatchLog& log) {
  auto t0 = Clock::now();
  PassStats stats;
  stats.name = "shove";

  constexpr double kStep = 0.05;
  constexpr double kMaxShift = 0.30;

  auto compute_push_normal = [&](const Track& t, const Violation& v) -> geom::Vec2 {
    geom::Vec2 mid = (t.a() + t.b()) * 0.5;
    geom::Vec2 n = t.dir().perp();
    geom::Vec2 away = mid - geom::Vec2{v.x, v.y};
    if (away.norm() > geom::kEps && away.dot(n) < 0.0) {
      n = n * -1.0;
    }
    return n;
  };

  size_t n = board.tracks.size();
  for (size_t i = 0; i < n; ++i) {
    if (!board.tracks[i].alive) continue;
    Track t = board.tracks[i];
    Violation v = board.check_track_clearance(t, i);
    if (v.ok) continue;

    // Prefer moving non-power, non-diff tracks first
    geom::Vec2 nrm = compute_push_normal(t, v);
    bool resolved = false;

    for (double shift = kStep; shift <= kMaxShift + 1e-6; shift += kStep) {
      Track moved = t;
      moved.x1 += nrm.x * shift;
      moved.y1 += nrm.y * shift;
      moved.x2 += nrm.x * shift;
      moved.y2 += nrm.y * shift;

      Transaction tx(board);
      tx.begin();
      tx.modify_track(i, moved);
      Violation nv;
      if (tx.commit(&log, &nv)) {
        ++stats.fixed;
        resolved = true;
        break;
      }

      // 1-level cascading shove if blocker is a normal signal track
      if (nv.kind == "trace_to_trace_pad_clearance") {
        size_t blocker_idx = static_cast<size_t>(-1);
        for (size_t k = 0; k < board.tracks.size(); ++k) {
          if (board.tracks[k].alive && board.tracks[k].id == nv.other_id) {
            blocker_idx = k;
            break;
          }
        }
        if (blocker_idx != static_cast<size_t>(-1) && blocker_idx != i) {
          const Track& blk = board.tracks[blocker_idx];
          if (!board.is_power_net(blk.net) && !board.is_diff_net(blk.net)) {
            double blk_shift = std::max(kStep, (nv.required_mm - nv.clearance_mm) + 0.02);
            if (blk_shift <= kMaxShift + 1e-6) {
              Track blk_moved = blk;
              blk_moved.x1 += nrm.x * blk_shift;
              blk_moved.y1 += nrm.y * blk_shift;
              blk_moved.x2 += nrm.x * blk_shift;
              blk_moved.y2 += nrm.y * blk_shift;

              Transaction tx2(board);
              tx2.begin();
              tx2.modify_track(i, moved);
              tx2.modify_track(blocker_idx, blk_moved);
              if (tx2.commit(&log)) {
                ++stats.fixed;
                resolved = true;
                break;
              }
            }
          }
        }
      }
    }

    if (!resolved) {
      ++stats.blocked;
      log.record_blocked("shove", t.id, t.net,
                         v.kind + " (clr=" + std::to_string(v.clearance_mm) +
                         " < req=" + std::to_string(v.required_mm) + ")",
                         v.x, v.y);
    }
  }

  stats.elapsed_ms = elapsed_ms(t0);
  return stats;
}

// =============================================================================
// Pass 3: power_pass
// - Skip pad neck segments <= 0.8 mm on power nets, widen trunk segments in place
// - On isolated single-via layer transitions for power nets, add parallel vias
// =============================================================================
inline PassStats power_pass(Board& board, PatchLog& log) {
  auto t0 = Clock::now();
  PassStats stats;
  stats.name = "power";

  // 3a. Widen narrow power trunk segments (skip neck <= power_neck_max_mm)
  size_t n = board.tracks.size();
  for (size_t i = 0; i < n; ++i) {
    if (!board.tracks[i].alive) continue;
    Track t = board.tracks[i];
    if (!board.is_power_net(t.net)) continue;
    if (t.length() <= board.rules.power_neck_max_mm) continue;

    double target_w = board.target_power_width(t.net);
    if (t.width >= target_w - 0.01) continue;

    Track widened = t;
    widened.width = target_w;
    Transaction tx(board);
    tx.begin();
    tx.modify_track(i, widened);
    Violation v;
    if (tx.commit(&log, &v)) {
      ++stats.fixed;
    } else {
      ++stats.rolled_back;
      ++stats.blocked;
      log.record_blocked("power", t.id, t.net,
                         "widen_blocked: " + v.kind,
                         (t.x1 + t.x2) * 0.5, (t.y1 + t.y2) * 0.5);
    }
  }

  // 3b. Isolated single-via power transitions -> place parallel power vias
  size_t nv = board.vias.size();
  for (size_t i = 0; i < nv; ++i) {
    if (!board.vias[i].alive) continue;
    Via via = board.vias[i];
    if (!board.is_power_net(via.net)) continue;

    // Count same-net vias within 2.0 mm
    auto cands = board.grid.query({via.x - 2.0, via.y - 2.0, via.x + 2.0, via.y + 2.0});
    int sibling_vias = 0;
    for (const auto& ref : cands) {
      if (ref.kind != EntityKind::Via) continue;
      const auto& ov = board.vias[ref.index];
      if (!ov.alive || ov.net != via.net) continue;
      if (geom::dist({via.x, via.y}, {ov.x, ov.y}) <= 2.0) {
        ++sibling_vias;
      }
    }
    int target_cnt = board.target_power_via_count(via.net);
    if (sibling_vias >= 2 && sibling_vias >= target_cnt) continue;

    int needed = std::max(1, target_cnt - sibling_vias);
    int added = primitives::place_power_via_array(
        board, &log, via.net, via.x, via.y, needed,
        via.diameter, via.hole, 0.0, via.start_layer, via.end_layer, 4);
    if (added > 0) {
      stats.fixed += added;
    } else {
      ++stats.blocked;
      log.record_blocked("power", via.id, via.net,
                         "no_legal_parallel_via_slot", via.x, via.y);
    }
  }

  stats.elapsed_ms = elapsed_ms(t0);
  return stats;
}

// =============================================================================
// Pass 4: diff_recouple_pass
// - For each declared DiffPair, find parallel overlapping P/N segment pairs
//   whose spacing deviates from target (width + gap) by > 0.05 mm.
// - Anchor the better-aligned/longer side, recompute the other side at exact
//   parallel offset, and commit transactionally.
// =============================================================================
inline PassStats diff_recouple_pass(Board& board, PatchLog& log) {
  auto t0 = Clock::now();
  PassStats stats;
  stats.name = "diff";

  for (const auto& dp : board.diff_pairs) {
    double target_pitch = dp.target_pitch();
    std::vector<size_t> p_idxs, n_idxs;
    for (size_t i = 0; i < board.tracks.size(); ++i) {
      const auto& t = board.tracks[i];
      if (!t.alive) continue;
      if (t.net == dp.p_net) p_idxs.push_back(i);
      else if (t.net == dp.n_net) n_idxs.push_back(i);
    }

    for (size_t pi : p_idxs) {
      if (!board.tracks[pi].alive) continue;
      const Track tp = board.tracks[pi];
      geom::Vec2 pd = tp.dir();
      double pang = geom::angle_deg(tp.b() - tp.a());

      // Find best matching N segment on same layer
      size_t best_ni = static_cast<size_t>(-1);
      double best_score = std::numeric_limits<double>::infinity();
      double best_cur_pitch = 0.0;

      for (size_t ni : n_idxs) {
        if (!board.tracks[ni].alive) continue;
        const Track& tn = board.tracks[ni];
        if (tn.layer != tp.layer) continue;
        double nang = geom::angle_deg(tn.b() - tn.a());
        double adiff = geom::abs_angle_diff_deg(pang, nang);
        if (adiff > 5.0 && std::fabs(adiff - 180.0) > 5.0) continue;

        double cur_pitch = geom::dist_segment_segment(tp.a(), tp.b(), tn.a(), tn.b());
        if (cur_pitch > target_pitch * 4.0 + 1.0) continue;

        // Check projection overlap along tp direction
        double p0 = tp.a().dot(pd);
        double p1 = tp.b().dot(pd);
        if (p0 > p1) std::swap(p0, p1);
        double n0 = tn.a().dot(pd);
        double n1 = tn.b().dot(pd);
        if (n0 > n1) std::swap(n0, n1);
        double ov = std::min(p1, n1) - std::max(p0, n0);
        if (ov < 0.20) continue;

        if (cur_pitch < best_score) {
          best_score = cur_pitch;
          best_ni = ni;
          best_cur_pitch = cur_pitch;
        }
      }

      if (best_ni == static_cast<size_t>(-1)) continue;
      if (std::fabs(best_cur_pitch - target_pitch) <= 0.05) continue;

      // Anchor the longer track, shift the shorter one to exact target_pitch
      const Track tn = board.tracks[best_ni];
      size_t anchor_idx = (tp.length() >= tn.length()) ? pi : best_ni;
      size_t move_idx = (anchor_idx == pi) ? best_ni : pi;

      const Track& anc = board.tracks[anchor_idx];
      const Track& mv = board.tracks[move_idx];

      geom::Vec2 nrm = anc.dir().perp();
      geom::Vec2 mv_mid = (mv.a() + mv.b()) * 0.5;
      geom::Vec2 anc_mid = (anc.a() + anc.b()) * 0.5;
      if ((mv_mid - anc_mid).dot(nrm) < 0.0) nrm = nrm * -1.0;

      double delta = target_pitch - best_cur_pitch;
      Track recoupled = mv;
      recoupled.x1 += nrm.x * delta;
      recoupled.y1 += nrm.y * delta;
      recoupled.x2 += nrm.x * delta;
      recoupled.y2 += nrm.y * delta;
      recoupled.width = dp.target_width;

      Transaction tx(board);
      tx.begin();
      tx.modify_track(move_idx, recoupled);
      Violation v;
      if (tx.commit(&log, &v)) {
        ++stats.fixed;
      } else {
        ++stats.rolled_back;
        ++stats.blocked;
        log.record_blocked("diff", mv.id, mv.net,
                           "recouple_blocked: " + v.kind,
                           mv_mid.x, mv_mid.y);
      }
    }
  }

  stats.elapsed_ms = elapsed_ms(t0);
  return stats;
}

}  // namespace pcb::passes
