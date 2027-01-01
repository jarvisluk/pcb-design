#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

namespace pcb::geom {

constexpr double kPi = 3.14159265358979323846;
constexpr double kEps = 1e-9;

struct Vec2 {
  double x = 0.0;
  double y = 0.0;

  Vec2 operator+(const Vec2& o) const { return {x + o.x, y + o.y}; }
  Vec2 operator-(const Vec2& o) const { return {x - o.x, y - o.y}; }
  Vec2 operator*(double s) const { return {x * s, y * s}; }
  Vec2 operator/(double s) const { return {x / s, y / s}; }
  Vec2& operator+=(const Vec2& o) { x += o.x; y += o.y; return *this; }
  Vec2& operator-=(const Vec2& o) { x -= o.x; y -= o.y; return *this; }

  double dot(const Vec2& o) const { return x * o.x + y * o.y; }
  double cross(const Vec2& o) const { return x * o.y - y * o.x; }
  double norm2() const { return x * x + y * y; }
  double norm() const { return std::hypot(x, y); }
  Vec2 perp() const { return {-y, x}; }
  Vec2 normalized() const {
    double n = norm();
    return n > kEps ? Vec2{x / n, y / n} : Vec2{0.0, 0.0};
  }
};

inline double dist(const Vec2& a, const Vec2& b) {
  return std::hypot(a.x - b.x, a.y - b.y);
}

inline double dist2(const Vec2& a, const Vec2& b) {
  double dx = a.x - b.x;
  double dy = a.y - b.y;
  return dx * dx + dy * dy;
}

struct AABB {
  double min_x = 0.0;
  double min_y = 0.0;
  double max_x = 0.0;
  double max_y = 0.0;

  bool intersects(const AABB& o) const {
    return !(max_x < o.min_x || min_x > o.max_x || max_y < o.min_y || min_y > o.max_y);
  }

  AABB expanded(double margin) const {
    return {min_x - margin, min_y - margin, max_x + margin, max_y + margin};
  }
};

struct Segment2D {
  Vec2 a;
  Vec2 b;
  double width = 0.0;  // capsule diameter

  double length() const { return dist(a, b); }
  Vec2 dir() const { return (b - a).normalized(); }
  double radius() const { return width * 0.5; }

  AABB bbox(double margin = 0.0) const {
    double r = radius() + margin;
    return {
        std::min(a.x, b.x) - r,
        std::min(a.y, b.y) - r,
        std::max(a.x, b.x) + r,
        std::max(a.y, b.y) + r,
    };
  }
};

struct Circle {
  Vec2 c;
  double r = 0.0;

  AABB bbox(double margin = 0.0) const {
    double rad = r + margin;
    return {c.x - rad, c.y - rad, c.x + rad, c.y + rad};
  }
};

struct OBB {
  Vec2 center;
  double hx = 0.0;  // half width along local X
  double hy = 0.0;  // half height along local Y
  double c = 1.0;   // cos(rotation)
  double s = 0.0;   // sin(rotation)

  static OBB from_center_size_deg(Vec2 center, double w, double h, double deg) {
    double rad = deg * (kPi / 180.0);
    return {center, w * 0.5, h * 0.5, std::cos(rad), std::sin(rad)};
  }

  Vec2 axis_x() const { return {c, s}; }
  Vec2 axis_y() const { return {-s, c}; }

  Vec2 to_local(const Vec2& p) const {
    Vec2 d = p - center;
    return {d.x * c + d.y * s, -d.x * s + d.y * c};
  }

  Vec2 to_world(const Vec2& local) const {
    return {center.x + local.x * c - local.y * s, center.y + local.x * s + local.y * c};
  }

  std::array<Vec2, 4> corners() const {
    Vec2 ax = axis_x() * hx;
    Vec2 ay = axis_y() * hy;
    return {center - ax - ay, center + ax - ay, center + ax + ay, center - ax + ay};
  }

  AABB bbox(double margin = 0.0) const {
    double ex = std::fabs(c) * hx + std::fabs(s) * hy + margin;
    double ey = std::fabs(s) * hx + std::fabs(c) * hy + margin;
    return {center.x - ex, center.y - ey, center.x + ex, center.y + ey};
  }
};

// Point to line segment
inline Vec2 closest_point_on_segment(const Vec2& p, const Vec2& a, const Vec2& b) {
  Vec2 ab = b - a;
  double ab2 = ab.norm2();
  if (ab2 < kEps) return a;
  double t = std::clamp((p - a).dot(ab) / ab2, 0.0, 1.0);
  return a + ab * t;
}

inline double dist_point_segment(const Vec2& p, const Vec2& a, const Vec2& b) {
  return dist(p, closest_point_on_segment(p, a, b));
}

// Segment to segment intersection check (including collinear overlap)
inline bool segments_intersect(const Vec2& a, const Vec2& b, const Vec2& c, const Vec2& d) {
  auto orient = [](const Vec2& p, const Vec2& q, const Vec2& r) {
    return (q - p).cross(r - p);
  };
  auto on_seg = [](const Vec2& p, const Vec2& q, const Vec2& r) {
    return q.x >= std::min(p.x, r.x) - kEps && q.x <= std::max(p.x, r.x) + kEps &&
           q.y >= std::min(p.y, r.y) - kEps && q.y <= std::max(p.y, r.y) + kEps;
  };
  double o1 = orient(a, b, c);
  double o2 = orient(a, b, d);
  double o3 = orient(c, d, a);
  double o4 = orient(c, d, b);

  if (((o1 > kEps && o2 < -kEps) || (o1 < -kEps && o2 > kEps)) &&
      ((o3 > kEps && o4 < -kEps) || (o3 < -kEps && o4 > kEps))) {
    return true;
  }
  if (std::fabs(o1) <= kEps && on_seg(a, c, b)) return true;
  if (std::fabs(o2) <= kEps && on_seg(a, d, b)) return true;
  if (std::fabs(o3) <= kEps && on_seg(c, a, d)) return true;
  if (std::fabs(o4) <= kEps && on_seg(c, b, d)) return true;
  return false;
}

// Exact centerline-to-centerline distance between two segments
inline double dist_segment_segment(const Vec2& a, const Vec2& b, const Vec2& c, const Vec2& d) {
  if (segments_intersect(a, b, c, d)) return 0.0;
  double d1 = dist_point_segment(a, c, d);
  double d2 = dist_point_segment(b, c, d);
  double d3 = dist_point_segment(c, a, b);
  double d4 = dist_point_segment(d, a, b);
  return std::min({d1, d2, d3, d4});
}

// Point inside/distance to OBB
inline bool point_in_obb(const Vec2& p, const OBB& obb, double margin = 0.0) {
  Vec2 lp = obb.to_local(p);
  return std::fabs(lp.x) <= obb.hx + margin + kEps &&
         std::fabs(lp.y) <= obb.hy + margin + kEps;
}

inline double dist_point_obb(const Vec2& p, const OBB& obb) {
  Vec2 lp = obb.to_local(p);
  double dx = std::max(0.0, std::fabs(lp.x) - obb.hx);
  double dy = std::max(0.0, std::fabs(lp.y) - obb.hy);
  return std::hypot(dx, dy);
}

// Exact distance between line segment and OBB (0 if intersecting or inside)
inline double dist_segment_obb(const Vec2& a, const Vec2& b, const OBB& obb) {
  if (point_in_obb(a, obb) || point_in_obb(b, obb)) return 0.0;
  auto cs = obb.corners();
  double min_d = std::numeric_limits<double>::infinity();
  for (int i = 0; i < 4; ++i) {
    double d = dist_segment_segment(a, b, cs[i], cs[(i + 1) & 3]);
    if (d < min_d) min_d = d;
    if (min_d <= kEps) return 0.0;
  }
  return min_d;
}

// SAT overlap check between two OBBs
inline bool obb_intersects_obb(const OBB& a, const OBB& b, double margin = 0.0) {
  std::array<Vec2, 4> axes = {a.axis_x(), a.axis_y(), b.axis_x(), b.axis_y()};
  Vec2 d = b.center - a.center;
  for (const auto& axis : axes) {
    double proj_d = std::fabs(d.dot(axis));
    double ra = std::fabs(a.axis_x().dot(axis)) * (a.hx + margin) +
                std::fabs(a.axis_y().dot(axis)) * (a.hy + margin);
    double rb = std::fabs(b.axis_x().dot(axis)) * b.hx +
                std::fabs(b.axis_y().dot(axis)) * b.hy;
    if (proj_d > ra + rb + kEps) return false;
  }
  return true;
}

inline double dist_obb_obb(const OBB& a, const OBB& b) {
  if (obb_intersects_obb(a, b, 0.0)) return 0.0;
  auto ca = a.corners();
  auto cb = b.corners();
  double min_d = std::numeric_limits<double>::infinity();
  for (int i = 0; i < 4; ++i) {
    min_d = std::min(min_d, dist_segment_obb(ca[i], ca[(i + 1) & 3], b));
    min_d = std::min(min_d, dist_segment_obb(cb[i], cb[(i + 1) & 3], a));
    if (min_d <= kEps) return 0.0;
  }
  return min_d;
}

// Edge-to-edge clearances (negative means overlap)
inline double clearance_capsule_capsule(const Segment2D& s1, const Segment2D& s2) {
  return dist_segment_segment(s1.a, s1.b, s2.a, s2.b) - s1.radius() - s2.radius();
}

inline double clearance_capsule_circle(const Segment2D& s, const Circle& c) {
  return dist_point_segment(c.c, s.a, s.b) - s.radius() - c.r;
}

inline double clearance_capsule_obb(const Segment2D& s, const OBB& obb) {
  return dist_segment_obb(s.a, s.b, obb) - s.radius();
}

inline double clearance_circle_circle(const Circle& c1, const Circle& c2) {
  return dist(c1.c, c2.c) - c1.r - c2.r;
}

inline double clearance_circle_obb(const Circle& c, const OBB& obb) {
  return dist_point_obb(c.c, obb) - c.r;
}

// Angle helpers
inline double angle_deg(const Vec2& v) {
  return std::atan2(v.y, v.x) * (180.0 / kPi);
}

inline double normalize_deg_180(double deg) {
  while (deg <= -180.0) deg += 360.0;
  while (deg > 180.0) deg -= 360.0;
  return deg;
}

inline double abs_angle_diff_deg(double a_deg, double b_deg) {
  return std::fabs(normalize_deg_180(a_deg - b_deg));
}

inline double turn_angle_deg(const Vec2& v1, const Vec2& v2) {
  // Unsigned angle between directed vectors v1 -> v2 in [0, 180]
  double n1 = v1.norm();
  double n2 = v2.norm();
  if (n1 < kEps || n2 < kEps) return 0.0;
  double cos_t = std::clamp(v1.dot(v2) / (n1 * n2), -1.0, 1.0);
  return std::acos(cos_t) * (180.0 / kPi);
}

inline double nearest_octilinear_deg(double deg) {
  return std::round(deg / 45.0) * 45.0;
}

inline bool is_octilinear_deg(double deg, double tol_deg = 1.0) {
  double r = std::fabs(normalize_deg_180(deg - nearest_octilinear_deg(deg)));
  return r <= tol_deg;
}

}  // namespace pcb::geom
