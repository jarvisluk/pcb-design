#include <chrono>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <string>

#include "board.hpp"
#include "geom2d.hpp"
#include "json_min.hpp"
#include "passes.hpp"
#include "primitives.hpp"

using namespace pcb;

#define CHECK(expr) do { \
  if (!(expr)) { \
    std::cerr << "[FAIL] " << __FILE__ << ":" << __LINE__ << ": " #expr "\n"; \
    std::exit(1); \
  } \
} while (0)

static bool approx(double a, double b, double eps = 1e-3) {
  return std::fabs(a - b) <= eps;
}

static void test_geom2d() {
  // Capsule-capsule parallel clearance
  geom::Segment2D s1{{0, 0}, {10, 0}, 0.2};
  geom::Segment2D s2{{0, 0.5}, {10, 0.5}, 0.2};
  CHECK(approx(geom::clearance_capsule_capsule(s1, s2), 0.3));

  // Crossing segments -> distance 0
  geom::Segment2D c1{{0, 0}, {10, 10}, 0.2};
  geom::Segment2D c2{{0, 10}, {10, 0}, 0.2};
  CHECK(approx(geom::dist_segment_segment(c1.a, c1.b, c2.a, c2.b), 0.0));

  // Rotated OBB (45 deg) distance to point
  geom::OBB obb = geom::OBB::from_center_size_deg({0, 0}, 2.0, 2.0, 45.0);
  // Corner is at (sqrt(2), 0) ≈ 1.4142
  CHECK(geom::point_in_obb({1.2, 0.0}, obb));
  CHECK(!geom::point_in_obb({1.5, 0.0}, obb));
  CHECK(approx(geom::dist_point_obb({2.0, 0.0}, obb), 2.0 - std::sqrt(2.0), 1e-3));

  // Capsule to rotated OBB
  geom::Segment2D seg{{-2, 2.0}, {2, 2.0}, 0.2};
  double d_so = geom::clearance_capsule_obb(seg, obb);
  CHECK(approx(d_so, (2.0 - std::sqrt(2.0)) - 0.1, 1e-3));

  // OBB-OBB SAT
  geom::OBB b1 = geom::OBB::from_center_size_deg({0, 0}, 2.0, 1.0, 0.0);
  geom::OBB b2 = geom::OBB::from_center_size_deg({2.5, 0}, 2.0, 1.0, 0.0);
  CHECK(!geom::obb_intersects_obb(b1, b2));
  CHECK(approx(geom::dist_obb_obb(b1, b2), 0.5));
  geom::OBB b3 = geom::OBB::from_center_size_deg({1.5, 0}, 2.0, 1.0, 0.0);
  CHECK(geom::obb_intersects_obb(b1, b3));

  // Circle-circle
  CHECK(approx(geom::clearance_circle_circle({{0, 0}, 0.25}, {{1.0, 0}, 0.25}), 0.5));
  std::cout << "[PASS] test_geom2d\n";
}

static void test_spatial_hash_and_tx() {
  Board b;
  b.rules.min_clearance_mm = 0.15;
  b.rules.min_drill_to_copper_mm = 0.20;

  // Baseline track
  Track t0;
  t0.id = "t0"; t0.net = "NET_A"; t0.layer = "Top";
  t0.x1 = 0; t0.y1 = 0; t0.x2 = 5; t0.y2 = 0; t0.width = 0.2;
  b.raw_add_track(t0);

  // Valid transaction
  {
    Transaction tx(b);
    tx.begin();
    Track t1;
    t1.id = "t1"; t1.net = "NET_B"; t1.layer = "Top";
    t1.x1 = 0; t1.y1 = 0.5; t1.x2 = 5; t1.y2 = 0.5; t1.width = 0.2;
    tx.add_track(t1);
    CHECK(tx.commit());
  }
  CHECK(b.tracks.size() == 2);

  // Invalid transaction (clearance 0.05 < 0.15) -> must rollback cleanly
  {
    Transaction tx(b);
    tx.begin();
    Track t2;
    t2.id = "t2"; t2.net = "NET_C"; t2.layer = "Top";
    t2.x1 = 0; t2.y1 = 0.25; t2.x2 = 5; t2.y2 = 0.25; t2.width = 0.2;
    tx.add_track(t2);
    Violation v;
    CHECK(!tx.commit(nullptr, &v));
    CHECK(v.kind == "trace_to_trace_pad_clearance");
  }
  CHECK(b.tracks.size() == 2);

  // Drill-to-copper violation rollback
  {
    Transaction tx(b);
    tx.begin();
    Via via;
    via.id = "v_bad"; via.net = "NET_D"; via.x = 2.0; via.y = 0.30;
    via.diameter = 0.45; via.hole = 0.30;
    tx.add_via(via);
    Violation v;
    CHECK(!tx.commit(nullptr, &v));
  }
  CHECK(b.vias.empty());
  std::cout << "[PASS] test_spatial_hash_and_tx\n";
}

static void test_primitives() {
  Board b;
  Pad p;
  p.id = "U1.1"; p.comp_id = "U1"; p.net = "SIG1"; p.layer = "Top";
  p.x = 0.0; p.y = 0.0; p.w = 0.4; p.h = 0.6;
  b.pads.push_back(p);
  Component c;
  c.ref = "U1"; c.layer = "Top"; c.x = 0.0; c.y = 0.0; c.w = 2.0; c.h = 2.0;
  b.components.push_back(c);
  b.rebuild_index();

  PatchLog log;
  auto r1 = primitives::fanout_pad(b, &log, "U1.1", 0.0, 0.3, 1.5, 0.5, 0.15);
  CHECK(r1.ok);
  CHECK(b.tracks.size() == 2);
  CHECK(approx(b.tracks[0].length(), 0.5));
  CHECK(approx(b.tracks[1].width, 0.3));

  auto r2 = primitives::route_octilinear(b, &log, "SIG2", "Top", {{0, 5}, {5, 5}, {5, 10}}, 0.15, 0.3);
  CHECK(r2.ok);
  CHECK(b.tracks.size() == 5);  // 2 from fanout + 3 chamfered

  auto r3 = primitives::route_diff_centerline(
      b, &log, "USB_P", "USB_N", "Top", {{0, 15}, {8, 15}}, 0.15, 0.15, true, "Bottom", "GND");
  CHECK(r3.ok);
  CHECK(b.vias.size() == 4);  // P, N + 2 symmetric GND return vias

  int placed = primitives::place_power_via_array(b, &log, "+3V3", 10, 20, 4, 0.5, 0.3, 0.8);
  CHECK(placed == 4);

  auto zone = primitives::inspect_zone(b, 0.0, 5.0, 2.0);
  CHECK(zone.at("counts").at("tracks").as_int() >= 1);

  auto r4 = primitives::nudge_component(b, &log, "U1", 0.0, 0.5);
  CHECK(r4.ok);
  CHECK(approx(b.components[0].y, 0.5));
  CHECK(approx(b.pads[0].y, 0.5));
  // Attached track endpoint moved with pad
  CHECK(approx(b.tracks[0].y1, 0.5));
  std::cout << "[PASS] test_primitives\n";
}

static void test_passes() {
  Board b;
  // 1) 90-degree corner for gloss_pass
  Track g1{"g1", "GLS", "Top", 0, 0, 2, 0, 0.15, true};
  Track g2{"g2", "GLS", "Top", 2, 0, 2, 2, 0.15, true};
  b.raw_add_track(g1);
  b.raw_add_track(g2);

  // 2) Grazing clearance violation for shove_pass
  Track s1{"s1", "SA", "Top", 10, 0, 15, 0, 0.2, true};
  Track s2{"s2", "SB", "Top", 10, 0.28, 15, 0.28, 0.2, true};  // clr = 0.08 < 0.15
  b.raw_add_track(s1);
  b.raw_add_track(s2);

  // 3) Power net narrow trunk + neck (at 45 deg so collinear gloss does not merge them) + single via
  b.rail_currents_a["+3V3"] = 2.0;  // target width ~0.76, target vias = 10
  Track p_neck{"pn", "+3V3", "Top", 20, 0, 20.5, 0, 0.20, true};  // <= 0.8 mm skip
  Track p_trunk{"pt", "+3V3", "Top", 20.5, 0, 25, 4.5, 0.20, true};
  b.raw_add_track(p_neck);
  b.raw_add_track(p_trunk);
  Via pv{"pv1", "+3V3", 25, 4.5, 0.5, 0.3, "Top", "Bottom", "through", true};
  b.raw_add_via(pv);

  // 4) Uncoupled diff pair
  b.diff_pairs.push_back({"USB", "DP", "DN", 0.15, 0.15});  // target pitch 0.30
  Track dp1{"dp1", "DP", "Top", 0, 10, 6, 10, 0.15, true};
  Track dn1{"dn1", "DN", "Top", 0, 10.65, 4, 10.65, 0.15, true};  // pitch 0.65 -> recouple to 0.30
  b.raw_add_track(dp1);
  b.raw_add_track(dn1);

  PatchLog log;
  auto sg = passes::gloss_pass(b, log);
  CHECK(sg.fixed >= 1);

  auto ss = passes::shove_pass(b, log);
  CHECK(ss.fixed >= 1);

  auto find_track = [&](const std::string& id) -> const Track& {
    for (const auto& t : b.tracks) {
      if (t.alive && t.id == id) return t;
    }
    std::cerr << "[FAIL] track not found: " << id << "\n";
    std::exit(1);
  };

  auto sp = passes::power_pass(b, log);
  CHECK(sp.fixed >= 2);  // widened trunk + added parallel vias
  // Neck stayed untouched
  CHECK(approx(find_track("pn").width, 0.20));
  // Trunk widened
  CHECK(find_track("pt").width >= 0.70);

  auto sd = passes::diff_recouple_pass(b, log);
  CHECK(sd.fixed == 1);
  const Track& dp_after = find_track("dp1");
  const Track& dn_after = find_track("dn1");
  double new_pitch = geom::dist_segment_segment(
      dp_after.a(), dp_after.b(), dn_after.a(), dn_after.b());
  CHECK(approx(new_pitch, 0.30, 0.02));

  std::cout << "[PASS] test_passes (gloss=" << sg.fixed << ", shove=" << ss.fixed
            << ", power=" << sp.fixed << ", diff=" << sd.fixed << ")\n";
}

static void test_perf_benchmark() {
  Board b;
  // 2000 tracks in a 100x50 mm grid
  for (int i = 0; i < 2000; ++i) {
    int row = i / 20;
    int col = i % 20;
    Track t;
    t.id = "bench_" + std::to_string(i);
    t.net = "N" + std::to_string(i);
    t.layer = (i % 2 == 0) ? "Top" : "Bottom";
    t.x1 = col * 5.0;
    t.y1 = row * 0.6;
    t.x2 = t.x1 + 4.0;
    t.y2 = t.y1;
    t.width = 0.15;
    b.raw_add_track(t);
  }
  PatchLog log;
  auto t0 = std::chrono::steady_clock::now();
  auto sg = passes::gloss_pass(b, log);
  auto ss = passes::shove_pass(b, log);
  double ms = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - t0).count();
  std::cout << "[BENCH] 2000 tracks gloss+shove: " << ms << " ms"
            << " (gloss_ms=" << sg.elapsed_ms << ", shove_ms=" << ss.elapsed_ms << ")\n";
}

int main() {
  test_geom2d();
  test_spatial_hash_and_tx();
  test_primitives();
  test_passes();
  test_perf_benchmark();
  std::cout << "ALL C++ TESTS PASSED\n";
  return 0;
}
