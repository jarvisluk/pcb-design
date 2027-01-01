#pragma once

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <initializer_list>
#include <limits>
#include <set>
#include <string>
#include <string_view>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "geom2d.hpp"
#include "json_min.hpp"

namespace pcb {

constexpr double kMilToMm = 0.0254;

inline std::string to_lower(std::string s) {
  for (char& c : s) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
  return s;
}

inline std::string to_upper(std::string s) {
  for (char& c : s) c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
  return s;
}

inline std::string norm_layer(std::string_view raw) {
  std::string s(raw);
  // trim
  while (!s.empty() && std::isspace(static_cast<unsigned char>(s.front()))) s.erase(s.begin());
  while (!s.empty() && std::isspace(static_cast<unsigned char>(s.back()))) s.pop_back();
  if (s.empty()) return "Top";
  std::string l = to_lower(s);
  if (l == "1" || l == "top" || l == "toplayer" || l == "top_layer" || l == "f.cu" || l == "f_cu" || l == "gtl" || l == "l1" || l == "layer1") {
    return "Top";
  }
  if (l == "2" || l == "bottom" || l == "bottomlayer" || l == "bottom_layer" || l == "b.cu" || l == "b_cu" || l == "gbl" || l == "l2" || l == "layer2") {
    return "Bottom";
  }
  if (l == "12" || l == "multi" || l == "multilayer" || l == "all" || l == "through" || l == "*.cu") {
    return "Multi";
  }
  return s;
}

inline bool layers_conflict(const std::string& l1, const std::string& l2) {
  if (l1 == "Multi" || l2 == "Multi") return true;
  return l1 == l2;
}

struct Track {
  std::string id;
  std::string net;
  std::string layer;
  double x1 = 0.0;
  double y1 = 0.0;
  double x2 = 0.0;
  double y2 = 0.0;
  double width = 0.15;
  bool alive = true;

  geom::Segment2D seg() const { return {{x1, y1}, {x2, y2}, width}; }
  double length() const { return std::hypot(x2 - x1, y2 - y1); }
  geom::Vec2 dir() const { return geom::Vec2{x2 - x1, y2 - y1}.normalized(); }
  geom::Vec2 a() const { return {x1, y1}; }
  geom::Vec2 b() const { return {x2, y2}; }

  json::Value to_json() const {
    json::Value o = json::Value::object();
    o.set("id", id);
    o.set("net", net);
    o.set("layer", layer);
    o.set("x1", x1);
    o.set("y1", y1);
    o.set("x2", x2);
    o.set("y2", y2);
    o.set("width", width);
    return o;
  }
};

struct Via {
  std::string id;
  std::string net;
  double x = 0.0;
  double y = 0.0;
  double diameter = 0.50;
  double hole = 0.30;
  std::string start_layer = "Top";
  std::string end_layer = "Bottom";
  std::string layer_span = "through";
  bool alive = true;

  geom::Circle copper_circle() const { return {{x, y}, diameter * 0.5}; }
  geom::Circle drill_circle() const { return {{x, y}, hole * 0.5}; }

  json::Value to_json() const {
    json::Value o = json::Value::object();
    o.set("id", id);
    o.set("net", net);
    o.set("x", x);
    o.set("y", y);
    o.set("diameter", diameter);
    o.set("hole", hole);
    o.set("startLayer", start_layer);
    o.set("endLayer", end_layer);
    o.set("layer_span", layer_span);
    return o;
  }
};

struct Pad {
  std::string id;
  std::string comp_id;
  std::string net;
  std::string layer = "Top";
  double x = 0.0;
  double y = 0.0;
  double w = 0.6;
  double h = 0.6;
  double rotation_deg = 0.0;
  std::string shape = "rect";
  double drill = 0.0;
  bool is_th = false;

  geom::OBB obb() const {
    return geom::OBB::from_center_size_deg({x, y}, w, h, rotation_deg);
  }
  geom::Circle drill_circle() const { return {{x, y}, drill * 0.5}; }
};

struct Component {
  std::string ref;
  std::string layer = "Top";
  double x = 0.0;
  double y = 0.0;
  double w = 1.0;
  double h = 1.0;
  double rotation_deg = 0.0;

  geom::OBB obb() const {
    return geom::OBB::from_center_size_deg({x, y}, w, h, rotation_deg);
  }
};

struct DiffPair {
  std::string name;
  std::string p_net;
  std::string n_net;
  double target_width = 0.15;
  double target_gap = 0.15;
  double target_pitch() const { return target_width + target_gap; }
};

struct Pour {
  std::string id;
  std::string net;
  std::string layer = "Top";
  geom::AABB bbox;
};

struct RuleConfig {
  double min_clearance_mm = 0.15;
  double min_drill_to_copper_mm = 0.20;
  double min_hole_to_hole_mm = 0.25;
  double grid_cell_mm = 2.0;
  double fanout_neck_max_mm = 0.6;
  double power_neck_max_mm = 0.8;
  double default_signal_width_mm = 0.15;
  double default_power_width_mm = 0.50;
  double default_copper_oz = 1.0;
  double default_via_d_mm = 0.50;
  double default_via_hole_mm = 0.30;
  std::string gnd_net = "GND";
};

enum class EntityKind : uint8_t {
  Track = 0,
  Via = 1,
  Pad = 2,
  Component = 3,
};

struct EntityRef {
  EntityKind kind;
  size_t index;

  bool operator==(const EntityRef& o) const {
    return kind == o.kind && index == o.index;
  }
};

struct EntityRefHash {
  size_t operator()(const EntityRef& r) const {
    return (static_cast<size_t>(r.kind) << 56) ^ (r.index * 0x9e3779b97f4a7c15ULL);
  }
};

struct CellKey {
  int32_t cx;
  int32_t cy;
  bool operator==(const CellKey& o) const { return cx == o.cx && cy == o.cy; }
};

struct CellKeyHash {
  size_t operator()(const CellKey& k) const {
    uint64_t h = (static_cast<uint64_t>(static_cast<uint32_t>(k.cx)) << 32) |
                 static_cast<uint32_t>(k.cy);
    h ^= h >> 30;
    h *= 0xbf58476d1ce4e5b9ULL;
    h ^= h >> 27;
    h *= 0x94d049bb133111ebULL;
    h ^= h >> 31;
    return static_cast<size_t>(h);
  }
};

class SpatialHashGrid {
public:
  explicit SpatialHashGrid(double cell_size = 2.0) : cell_size_(cell_size > 0.1 ? cell_size : 2.0) {}

  void clear() {
    cells_.clear();
    entity_boxes_.clear();
  }

  void insert(EntityRef ref, const geom::AABB& box) {
    entity_boxes_[ref] = box;
    auto [x0, y0, x1, y1] = range(box);
    for (int32_t cy = y0; cy <= y1; ++cy) {
      for (int32_t cx = x0; cx <= x1; ++cx) {
        cells_[{cx, cy}].push_back(ref);
      }
    }
  }

  void remove(EntityRef ref) {
    auto it = entity_boxes_.find(ref);
    if (it == entity_boxes_.end()) return;
    auto [x0, y0, x1, y1] = range(it->second);
    for (int32_t cy = y0; cy <= y1; ++cy) {
      for (int32_t cx = x0; cx <= x1; ++cx) {
        auto cit = cells_.find({cx, cy});
        if (cit == cells_.end()) continue;
        auto& vec = cit->second;
        for (size_t i = 0; i < vec.size(); ++i) {
          if (vec[i] == ref) {
            vec[i] = vec.back();
            vec.pop_back();
            break;
          }
        }
        if (vec.empty()) cells_.erase(cit);
      }
    }
    entity_boxes_.erase(it);
  }

  void update(EntityRef ref, const geom::AABB& new_box) {
    remove(ref);
    insert(ref, new_box);
  }

  std::vector<EntityRef> query(const geom::AABB& box) const {
    std::vector<EntityRef> out;
    std::unordered_set<EntityRef, EntityRefHash> seen;
    auto [x0, y0, x1, y1] = range(box);
    for (int32_t cy = y0; cy <= y1; ++cy) {
      for (int32_t cx = x0; cx <= x1; ++cx) {
        auto cit = cells_.find({cx, cy});
        if (cit == cells_.end()) continue;
        for (const auto& ref : cit->second) {
          if (seen.insert(ref).second) {
            out.push_back(ref);
          }
        }
      }
    }
    return out;
  }

  size_t cell_count() const { return cells_.size(); }

private:
  double cell_size_;
  std::unordered_map<CellKey, std::vector<EntityRef>, CellKeyHash> cells_;
  std::unordered_map<EntityRef, geom::AABB, EntityRefHash> entity_boxes_;

  struct CellRange {
    int32_t x0, y0, x1, y1;
  };

  CellRange range(const geom::AABB& box) const {
    return {
        static_cast<int32_t>(std::floor(box.min_x / cell_size_)),
        static_cast<int32_t>(std::floor(box.min_y / cell_size_)),
        static_cast<int32_t>(std::floor(box.max_x / cell_size_)),
        static_cast<int32_t>(std::floor(box.max_y / cell_size_)),
    };
  }
};

struct Violation {
  bool ok = true;
  std::string kind;
  std::string other_id;
  std::string other_net;
  double clearance_mm = 0.0;
  double required_mm = 0.0;
  double x = 0.0;
  double y = 0.0;
};

struct PassStats {
  std::string name;
  int fixed = 0;
  int rolled_back = 0;
  int blocked = 0;
  double elapsed_ms = 0.0;

  json::Value to_json() const {
    json::Value o = json::Value::object();
    o.set("name", name);
    o.set("fixed", fixed);
    o.set("rolled_back", rolled_back);
    o.set("blocked", blocked);
    o.set("elapsed_ms", elapsed_ms);
    return o;
  }
};

struct BlockedItem {
  std::string pass;
  std::string entity_id;
  std::string net;
  std::string reason;
  double x = 0.0;
  double y = 0.0;

  json::Value to_json() const {
    json::Value o = json::Value::object();
    o.set("pass", pass);
    o.set("entity_id", entity_id);
    o.set("net", net);
    o.set("reason", reason);
    o.set("x", x);
    o.set("y", y);
    return o;
  }
};

struct PatchLog {
  std::vector<Track> tracks_removed;
  std::vector<Track> tracks_added;
  std::vector<Via> vias_added;
  std::vector<json::Value> vias_moved;
  std::vector<json::Value> components_moved;
  std::vector<BlockedItem> blocked_items;
  std::vector<PassStats> pass_stats;

  void record_track_removed(const Track& t) { tracks_removed.push_back(t); }
  void record_track_added(const Track& t) { tracks_added.push_back(t); }
  void record_via_added(const Via& v) { vias_added.push_back(v); }
  void record_via_moved(const std::string& id, const std::string& net,
                        double ox, double oy, double nx, double ny) {
    json::Value o = json::Value::object();
    o.set("id", id);
    o.set("net", net);
    o.set("old_x", ox);
    o.set("old_y", oy);
    o.set("new_x", nx);
    o.set("new_y", ny);
    vias_moved.push_back(std::move(o));
  }
  void record_component_moved(const std::string& ref, double dx, double dy,
                              double nx, double ny) {
    json::Value o = json::Value::object();
    o.set("ref", ref);
    o.set("dx", dx);
    o.set("dy", dy);
    o.set("new_x", nx);
    o.set("new_y", ny);
    components_moved.push_back(std::move(o));
  }
  void record_blocked(std::string pass, std::string id, std::string net,
                      std::string reason, double x, double y) {
    blocked_items.push_back({std::move(pass), std::move(id), std::move(net),
                             std::move(reason), x, y});
  }

  json::Value to_json(double total_ms) const {
    int total_fixed = 0;
    int total_rb = 0;
    for (const auto& s : pass_stats) {
      total_fixed += s.fixed;
      total_rb += s.rolled_back;
    }
    json::Value summary = json::Value::object();
    summary.set("total_fixed", total_fixed);
    summary.set("total_rolled_back", total_rb);
    summary.set("total_blocked", static_cast<int>(blocked_items.size()));
    summary.set("total_elapsed_ms", total_ms);
    json::Value passes = json::Value::array();
    for (const auto& s : pass_stats) passes.push_back(s.to_json());
    summary.set("passes", std::move(passes));

    json::Value out = json::Value::object();
    out.set("summary", std::move(summary));

    json::Value tr_rem = json::Value::array();
    for (const auto& t : tracks_removed) tr_rem.push_back(t.to_json());
    out.set("tracks_removed", std::move(tr_rem));

    json::Value tr_add = json::Value::array();
    for (const auto& t : tracks_added) tr_add.push_back(t.to_json());
    out.set("tracks_added", std::move(tr_add));

    json::Value v_add = json::Value::array();
    for (const auto& v : vias_added) v_add.push_back(v.to_json());
    out.set("vias_added", std::move(v_add));

    json::Value v_mov = json::Value::array();
    for (const auto& v : vias_moved) v_mov.push_back(v);
    out.set("vias_moved", std::move(v_mov));

    json::Value c_mov = json::Value::array();
    for (const auto& c : components_moved) c_mov.push_back(c);
    out.set("components_moved", std::move(c_mov));

    json::Value blk = json::Value::array();
    for (const auto& b : blocked_items) blk.push_back(b.to_json());
    out.set("blocked_items", std::move(blk));
    return out;
  }
};

class Board {
public:
  RuleConfig rules;
  std::vector<Track> tracks;
  std::vector<Via> vias;
  std::vector<Pad> pads;
  std::vector<Component> components;
  std::vector<DiffPair> diff_pairs;
  std::vector<Pour> pours;
  std::unordered_map<std::string, double> rail_currents_a;
  SpatialHashGrid grid;
  size_t next_id_ = 1;

  Board() : grid(2.0) {}

  std::string make_id(const std::string& prefix) {
    return prefix + "_" + std::to_string(next_id_++);
  }

  static double first_num(const json::Value& o, std::initializer_list<const char*> keys, double def = 0.0) {
    for (const char* k : keys) {
      if (const auto* v = o.find(k); v && !v->is_null()) {
        return v->as_double(def);
      }
    }
    return def;
  }

  static std::string first_str(const json::Value& o, std::initializer_list<const char*> keys, std::string def = "") {
    for (const char* k : keys) {
      if (const auto* v = o.find(k); v && v->is_string()) {
        return v->as_string();
      }
    }
    return def;
  }

  static double detect_scale(const json::Value& raw) {
    std::string u = to_lower(first_str(raw, {"units", "unit"}));
    if (u == "mm" || u == "millimeter" || u == "millimeters") return 1.0;
    if (u == "mil" || u == "mils" || u == "thou") return kMilToMm;

    std::vector<double> widths;
    const json::Value* tracks_v = raw.find("tracks");
    if (!tracks_v) tracks_v = raw.find("segments");
    if (!tracks_v) tracks_v = raw.find("lines");
    if (tracks_v && tracks_v->is_array()) {
      for (const auto& t : tracks_v->as_array()) {
        if (!t.is_object()) continue;
        double w = first_num(t, {"w", "width", "lineWidth", "line_width"}, 0.0);
        if (w > 0) widths.push_back(w);
        if (widths.size() >= 200) break;
      }
    }
    if (!widths.empty()) {
      std::sort(widths.begin(), widths.end());
      double med = widths[widths.size() / 2];
      if (med >= 2.5) return kMilToMm;
    }
    return 1.0;
  }

  void load_json(const json::Value& raw) {
    tracks.clear();
    vias.clear();
    pads.clear();
    components.clear();
    diff_pairs.clear();
    pours.clear();
    rail_currents_a.clear();
    grid = SpatialHashGrid(rules.grid_cell_mm);

    double scale = detect_scale(raw);

    // Tracks / segments / lines
    const json::Value* tr_arr = raw.find("tracks");
    if (!tr_arr) tr_arr = raw.find("segments");
    if (!tr_arr) tr_arr = raw.find("lines");
    if (tr_arr && tr_arr->is_object()) tr_arr = tr_arr->find("result");
    if (tr_arr && tr_arr->is_array()) {
      size_t idx = 0;
      for (const auto& t : tr_arr->as_array()) {
        if (!t.is_object()) continue;
        std::string net = first_str(t, {"net"});
        if (net.empty()) continue;
        Track tr;
        tr.id = first_str(t, {"id", "seg_id"}, "seg_" + std::to_string(idx++));
        tr.net = std::move(net);
        tr.layer = norm_layer(first_str(t, {"layer"}, "Top"));
        tr.x1 = first_num(t, {"sx", "startX", "x1"}) * scale;
        tr.y1 = first_num(t, {"sy", "startY", "y1"}) * scale;
        tr.x2 = first_num(t, {"ex", "endX", "x2"}) * scale;
        tr.y2 = first_num(t, {"ey", "endY", "y2"}) * scale;
        tr.width = first_num(t, {"w", "width", "lineWidth", "line_width"}, rules.default_signal_width_mm / scale) * scale;
        if (tr.length() < 1e-6) continue;
        tracks.push_back(std::move(tr));
      }
    }

    // Vias
    const json::Value* via_arr = raw.find("vias");
    if (via_arr && via_arr->is_object()) via_arr = via_arr->find("result");
    if (via_arr && via_arr->is_array()) {
      size_t idx = 0;
      for (const auto& v : via_arr->as_array()) {
        if (!v.is_object()) continue;
        std::string net = first_str(v, {"net"});
        if (net.empty()) continue;
        Via via;
        via.id = first_str(v, {"id", "via_id"}, "via_" + std::to_string(idx++));
        via.net = std::move(net);
        via.x = first_num(v, {"x", "centerX", "cx"}) * scale;
        via.y = first_num(v, {"y", "centerY", "cy"}) * scale;
        via.diameter = first_num(v, {"d", "diameter", "outerDiameter"}, rules.default_via_d_mm / scale) * scale;
        via.hole = first_num(v, {"hole", "holeDiameter", "drill"}, rules.default_via_hole_mm / scale) * scale;
        via.start_layer = norm_layer(first_str(v, {"startLayer", "start_layer", "fromLayer"}, "Top"));
        via.end_layer = norm_layer(first_str(v, {"endLayer", "end_layer", "toLayer"}, "Bottom"));
        via.layer_span = first_str(v, {"layer_span", "viaType"}, "through");
        vias.push_back(std::move(via));
      }
    }

    // Pads
    const json::Value* pad_arr = raw.find("pads");
    if (pad_arr && pad_arr->is_object()) pad_arr = pad_arr->find("result");
    if (pad_arr && pad_arr->is_array()) {
      size_t idx = 0;
      for (const auto& p : pad_arr->as_array()) {
        if (!p.is_object()) continue;
        Pad pad;
        pad.id = first_str(p, {"id", "pad_id"}, "pad_" + std::to_string(idx++));
        pad.comp_id = first_str(p, {"comp_id", "compId", "component_id", "componentId", "ref", "designator"});
        pad.net = first_str(p, {"net"});
        pad.layer = norm_layer(first_str(p, {"layer"}, "Top"));
        pad.x = first_num(p, {"x", "centerX", "cx"}) * scale;
        pad.y = first_num(p, {"y", "centerY", "cy"}) * scale;
        pad.w = first_num(p, {"width", "w", "sizeX"}, 0.6 / scale) * scale;
        pad.h = first_num(p, {"height", "h", "sizeY"}, 0.6 / scale) * scale;
        if (const auto* ps = p.find("pad"); ps && ps->is_array() && ps->as_array().size() >= 3) {
          pad.w = ps->as_array()[1].as_double(pad.w / scale) * scale;
          pad.h = ps->as_array()[2].as_double(pad.h / scale) * scale;
        }
        pad.rotation_deg = first_num(p, {"rotation", "angle", "rot"}, 0.0);
        pad.shape = to_lower(first_str(p, {"shape", "padShape", "pad_shape"}, "rect"));
        pad.drill = first_num(p, {"holeDiameter", "drill"}, 0.0) * scale;
        if (pad.drill <= 0.0) {
          if (const auto* h = p.find("hole"); h && h->is_number()) {
            pad.drill = h->as_double(0.0) * scale;
          }
        }
        pad.is_th = pad.drill > 0.0 || pad.layer == "Multi";
        pads.push_back(std::move(pad));
      }
    }

    // Components
    const json::Value* comp_arr = raw.find("components");
    if (comp_arr && comp_arr->is_object()) comp_arr = comp_arr->find("result");
    if (comp_arr && comp_arr->is_array()) {
      size_t idx = 0;
      for (const auto& c : comp_arr->as_array()) {
        if (!c.is_object()) continue;
        Component comp;
        comp.ref = first_str(c, {"ref", "designator", "id", "comp_id"}, "U" + std::to_string(idx++));
        comp.layer = norm_layer(first_str(c, {"layer"}, "Top"));
        comp.x = first_num(c, {"x", "centerX", "cx"}) * scale;
        comp.y = first_num(c, {"y", "centerY", "cy"}) * scale;
        comp.w = first_num(c, {"width", "w", "bodyWidth", "sizeX"}, 1.0 / scale) * scale;
        comp.h = first_num(c, {"height", "h", "bodyHeight", "sizeY"}, 1.0 / scale) * scale;
        comp.rotation_deg = first_num(c, {"rotation", "angle", "rot"}, 0.0);
        components.push_back(std::move(comp));
      }
    }

    // DiffPairs
    if (const auto* dp_arr = raw.find("diffPairs"); dp_arr && dp_arr->is_array()) {
      for (const auto& d : dp_arr->as_array()) {
        if (!d.is_object()) continue;
        DiffPair dp;
        dp.name = first_str(d, {"name", "id"}, "diff");
        dp.p_net = first_str(d, {"p", "p_net", "pos", "positive"});
        dp.n_net = first_str(d, {"n", "n_net", "neg", "negative"});
        if (dp.p_net.empty() || dp.n_net.empty()) continue;
        dp.target_width = first_num(d, {"width", "target_width", "w"}, 0.15);
        dp.target_gap = first_num(d, {"gap", "spacing", "target_gap", "s"}, 0.15);
        diff_pairs.push_back(std::move(dp));
      }
    }

    // Pours
    if (const auto* pr_arr = raw.find("pours"); pr_arr && pr_arr->is_array()) {
      size_t idx = 0;
      for (const auto& pr : pr_arr->as_array()) {
        if (!pr.is_object()) continue;
        Pour pour;
        pour.id = first_str(pr, {"id"}, "pour_" + std::to_string(idx++));
        pour.net = first_str(pr, {"net"});
        pour.layer = norm_layer(first_str(pr, {"layer"}, "Top"));
        double x1 = first_num(pr, {"x1", "min_x"}, 0.0) * scale;
        double y1 = first_num(pr, {"y1", "min_y"}, 0.0) * scale;
        double x2 = first_num(pr, {"x2", "max_x"}, 0.0) * scale;
        double y2 = first_num(pr, {"y2", "max_y"}, 0.0) * scale;
        pour.bbox = {std::min(x1, x2), std::min(y1, y2), std::max(x1, x2), std::max(y1, y2)};
        pours.push_back(std::move(pour));
      }
    }

    // rail_currents_a
    const json::Value* rc = raw.find("rail_currents_a");
    if (!rc) rc = raw.find("railCurrentsA");
    if (rc && rc->is_object()) {
      for (const auto& [k, v] : rc->as_object()) {
        double amps = v.as_double(0.0);
        if (amps > 0.0) rail_currents_a[k] = amps;
      }
    }

    rebuild_index();
  }

  void rebuild_index() {
    grid.clear();
    for (size_t i = 0; i < tracks.size(); ++i) {
      if (tracks[i].alive) grid.insert({EntityKind::Track, i}, tracks[i].seg().bbox());
    }
    for (size_t i = 0; i < vias.size(); ++i) {
      if (vias[i].alive) grid.insert({EntityKind::Via, i}, vias[i].copper_circle().bbox());
    }
    for (size_t i = 0; i < pads.size(); ++i) {
      grid.insert({EntityKind::Pad, i}, pads[i].obb().bbox());
    }
    for (size_t i = 0; i < components.size(); ++i) {
      grid.insert({EntityKind::Component, i}, components[i].obb().bbox());
    }
  }

  bool is_power_net(const std::string& net) const {
    if (net.empty()) return false;
    std::string u = to_upper(net);
    if (u == "GND" || u == "AGND" || u == "DGND" || u == "PGND" || u == "VSS") return false;
    if (rail_currents_a.find(net) != rail_currents_a.end()) return true;
    static const char* kPrefixes[] = {"VCC", "VDD", "VBUS", "VBAT", "VIN", "VSYS", "+3V3", "+5V", "+12V", "+1V8", "3V3", "5V", "12V", "1V8"};
    for (const char* p : kPrefixes) {
      if (u.find(p) != std::string::npos) return true;
    }
    return false;
  }

  bool is_diff_net(const std::string& net) const {
    for (const auto& dp : diff_pairs) {
      if (dp.p_net == net || dp.n_net == net) return true;
    }
    return false;
  }

  double target_power_width(const std::string& net) const {
    auto it = rail_currents_a.find(net);
    if (it != rail_currents_a.end() && it->second > 0.0) {
      double w = 0.38 * it->second / std::max(0.5, rules.default_copper_oz);
      return std::clamp(w, rules.default_power_width_mm, 2.5);
    }
    return rules.default_power_width_mm;
  }

  int target_power_via_count(const std::string& net) const {
    auto it = rail_currents_a.find(net);
    if (it != rail_currents_a.end() && it->second > 0.0) {
      int n = static_cast<int>(std::ceil(it->second / 0.20));
      return std::clamp(n, 2, 16);
    }
    return 2;
  }

  Violation check_track_clearance(const Track& tr, size_t ignore_track_idx = static_cast<size_t>(-1),
                                  const std::unordered_set<size_t>* extra_ignore_tracks = nullptr) const {
    double max_req = std::max(rules.min_clearance_mm, rules.min_drill_to_copper_mm);
    auto seg = tr.seg();
    auto qbox = seg.bbox(max_req + 0.05);
    auto cands = grid.query(qbox);
    for (const auto& ref : cands) {
      if (ref.kind == EntityKind::Track) {
        if (ref.index == ignore_track_idx) continue;
        if (extra_ignore_tracks && extra_ignore_tracks->count(ref.index)) continue;
        const auto& other = tracks[ref.index];
        if (!other.alive || other.net == tr.net) continue;
        if (!layers_conflict(tr.layer, other.layer)) continue;
        double clr = geom::clearance_capsule_capsule(seg, other.seg());
        if (clr < rules.min_clearance_mm - 1e-6) {
          return {false, "trace_to_trace_pad_clearance", other.id, other.net, clr,
                  rules.min_clearance_mm, (tr.x1 + tr.x2) * 0.5, (tr.y1 + tr.y2) * 0.5};
        }
      } else if (ref.kind == EntityKind::Pad) {
        const auto& p = pads[ref.index];
        if (!p.net.empty() && p.net == tr.net) continue;
        if (!layers_conflict(tr.layer, p.is_th ? "Multi" : p.layer)) continue;
        double clr = geom::clearance_capsule_obb(seg, p.obb());
        if (clr < rules.min_clearance_mm - 1e-6) {
          return {false, "trace_to_trace_pad_clearance", p.id, p.net, clr,
                  rules.min_clearance_mm, p.x, p.y};
        }
        if (p.drill > 0.0) {
          double d2c = geom::clearance_capsule_circle(seg, p.drill_circle());
          if (d2c < rules.min_drill_to_copper_mm - 1e-6) {
            return {false, "drill_to_copper", p.id, p.net, d2c,
                    rules.min_drill_to_copper_mm, p.x, p.y};
          }
        }
      } else if (ref.kind == EntityKind::Via) {
        const auto& v = vias[ref.index];
        if (!v.alive || v.net == tr.net) continue;
        double clr = geom::clearance_capsule_circle(seg, v.copper_circle());
        if (clr < rules.min_clearance_mm - 1e-6) {
          return {false, "trace_to_trace_pad_clearance", v.id, v.net, clr,
                  rules.min_clearance_mm, v.x, v.y};
        }
        double d2c = geom::clearance_capsule_circle(seg, v.drill_circle());
        if (d2c < rules.min_drill_to_copper_mm - 1e-6) {
          return {false, "drill_to_copper", v.id, v.net, d2c,
                  rules.min_drill_to_copper_mm, v.x, v.y};
        }
      }
    }
    return {};
  }

  Violation check_via_clearance(const Via& via, size_t ignore_via_idx = static_cast<size_t>(-1)) const {
    double max_req = std::max({rules.min_clearance_mm, rules.min_drill_to_copper_mm, rules.min_hole_to_hole_mm});
    auto cc = via.copper_circle();
    auto dc = via.drill_circle();
    auto cands = grid.query(cc.bbox(max_req + 0.05));
    for (const auto& ref : cands) {
      if (ref.kind == EntityKind::Via) {
        if (ref.index == ignore_via_idx) continue;
        const auto& other = vias[ref.index];
        if (!other.alive) continue;
        double h2h = geom::clearance_circle_circle(dc, other.drill_circle());
        if (h2h < rules.min_hole_to_hole_mm - 1e-6) {
          return {false, "hole_to_hole", other.id, other.net, h2h,
                  rules.min_hole_to_hole_mm, via.x, via.y};
        }
        if (other.net == via.net) continue;
        double clr = geom::clearance_circle_circle(cc, other.copper_circle());
        if (clr < rules.min_clearance_mm - 1e-6) {
          return {false, "via_to_via_clearance", other.id, other.net, clr,
                  rules.min_clearance_mm, via.x, via.y};
        }
        double d2c = geom::clearance_circle_circle(dc, other.copper_circle());
        if (d2c < rules.min_drill_to_copper_mm - 1e-6) {
          return {false, "drill_to_copper", other.id, other.net, d2c,
                  rules.min_drill_to_copper_mm, via.x, via.y};
        }
      } else if (ref.kind == EntityKind::Track) {
        const auto& tr = tracks[ref.index];
        if (!tr.alive || tr.net == via.net) continue;
        double clr = geom::clearance_capsule_circle(tr.seg(), cc);
        if (clr < rules.min_clearance_mm - 1e-6) {
          return {false, "trace_to_trace_pad_clearance", tr.id, tr.net, clr,
                  rules.min_clearance_mm, via.x, via.y};
        }
        double d2c = geom::clearance_capsule_circle(tr.seg(), dc);
        if (d2c < rules.min_drill_to_copper_mm - 1e-6) {
          return {false, "drill_to_copper", tr.id, tr.net, d2c,
                  rules.min_drill_to_copper_mm, via.x, via.y};
        }
      } else if (ref.kind == EntityKind::Pad) {
        const auto& p = pads[ref.index];
        if (!p.net.empty() && p.net == via.net) continue;
        double clr = geom::clearance_circle_obb(cc, p.obb());
        if (clr < rules.min_clearance_mm - 1e-6) {
          return {false, "via_pad_clearance", p.id, p.net, clr,
                  rules.min_clearance_mm, via.x, via.y};
        }
        double d2c = geom::clearance_circle_obb(dc, p.obb());
        if (d2c < rules.min_drill_to_copper_mm - 1e-6) {
          return {false, "drill_to_copper", p.id, p.net, d2c,
                  rules.min_drill_to_copper_mm, via.x, via.y};
        }
      }
    }
    return {};
  }

  Violation check_component_collision(const Component& comp, size_t ignore_idx = static_cast<size_t>(-1)) const {
    auto obb = comp.obb();
    auto cands = grid.query(obb.bbox(0.05));
    for (const auto& ref : cands) {
      if (ref.kind != EntityKind::Component || ref.index == ignore_idx) continue;
      const auto& other = components[ref.index];
      if (!layers_conflict(comp.layer, other.layer)) continue;
      if (geom::obb_intersects_obb(obb, other.obb(), 0.0)) {
        return {false, "component_body_collision", other.ref, "", 0.0, 0.0, comp.x, comp.y};
      }
    }
    return {};
  }

  // Raw internal mutations (used by Transaction)
  size_t raw_add_track(const Track& tr) {
    size_t idx = tracks.size();
    tracks.push_back(tr);
    tracks.back().alive = true;
    grid.insert({EntityKind::Track, idx}, tracks.back().seg().bbox());
    return idx;
  }

  void raw_remove_track(size_t idx) {
    if (!tracks[idx].alive) return;
    tracks[idx].alive = false;
    grid.remove({EntityKind::Track, idx});
  }

  void raw_restore_track(size_t idx, const Track& old_tr) {
    grid.remove({EntityKind::Track, idx});
    tracks[idx] = old_tr;
    if (old_tr.alive) grid.insert({EntityKind::Track, idx}, old_tr.seg().bbox());
  }

  size_t raw_add_via(const Via& via) {
    size_t idx = vias.size();
    vias.push_back(via);
    vias.back().alive = true;
    grid.insert({EntityKind::Via, idx}, vias.back().copper_circle().bbox());
    return idx;
  }

  void raw_remove_via(size_t idx) {
    if (!vias[idx].alive) return;
    vias[idx].alive = false;
    grid.remove({EntityKind::Via, idx});
  }

  void raw_restore_via(size_t idx, const Via& old_v) {
    grid.remove({EntityKind::Via, idx});
    vias[idx] = old_v;
    if (old_v.alive) grid.insert({EntityKind::Via, idx}, old_v.copper_circle().bbox());
  }
};

class Transaction {
public:
  explicit Transaction(Board& board) : board_(board) {}

  void begin() {
    active_ = true;
    undo_tracks_.clear();
    undo_vias_.clear();
    undo_pads_.clear();
    undo_comps_.clear();
    added_track_indices_.clear();
    added_via_indices_.clear();
    removed_track_indices_.clear();
    moved_via_records_.clear();
    moved_comp_records_.clear();
    touched_tracks_.clear();
    touched_vias_.clear();
    touched_comps_.clear();
    initial_tracks_len_ = board_.tracks.size();
    initial_vias_len_ = board_.vias.size();
  }

  size_t add_track(Track tr) {
    if (tr.id.empty()) tr.id = board_.make_id("opt_seg");
    size_t idx = board_.raw_add_track(tr);
    added_track_indices_.push_back(idx);
    touched_tracks_.insert(idx);
    return idx;
  }

  void remove_track(size_t idx) {
    if (idx >= board_.tracks.size() || !board_.tracks[idx].alive) return;
    if (undo_tracks_.find(idx) == undo_tracks_.end() && idx < initial_tracks_len_) {
      undo_tracks_[idx] = board_.tracks[idx];
    }
    board_.raw_remove_track(idx);
    removed_track_indices_.push_back(idx);
  }

  void modify_track(size_t idx, const Track& new_tr) {
    if (idx >= board_.tracks.size()) return;
    if (undo_tracks_.find(idx) == undo_tracks_.end() && idx < initial_tracks_len_) {
      undo_tracks_[idx] = board_.tracks[idx];
    }
    board_.grid.remove({EntityKind::Track, idx});
    board_.tracks[idx] = new_tr;
    board_.tracks[idx].alive = true;
    board_.grid.insert({EntityKind::Track, idx}, board_.tracks[idx].seg().bbox());
    touched_tracks_.insert(idx);
  }

  size_t add_via(Via via) {
    if (via.id.empty()) via.id = board_.make_id("opt_via");
    size_t idx = board_.raw_add_via(via);
    added_via_indices_.push_back(idx);
    touched_vias_.insert(idx);
    return idx;
  }

  void move_via(size_t idx, double nx, double ny) {
    if (idx >= board_.vias.size() || !board_.vias[idx].alive) return;
    if (undo_vias_.find(idx) == undo_vias_.end() && idx < initial_vias_len_) {
      undo_vias_[idx] = board_.vias[idx];
    }
    double ox = board_.vias[idx].x;
    double oy = board_.vias[idx].y;
    board_.grid.remove({EntityKind::Via, idx});
    board_.vias[idx].x = nx;
    board_.vias[idx].y = ny;
    board_.grid.insert({EntityKind::Via, idx}, board_.vias[idx].copper_circle().bbox());
    touched_vias_.insert(idx);
    moved_via_records_.push_back({board_.vias[idx].id, board_.vias[idx].net, ox, oy, nx, ny});
  }

  void move_pad(size_t idx, double dx, double dy) {
    if (idx >= board_.pads.size()) return;
    if (undo_pads_.find(idx) == undo_pads_.end()) {
      undo_pads_[idx] = board_.pads[idx];
    }
    board_.grid.remove({EntityKind::Pad, idx});
    board_.pads[idx].x += dx;
    board_.pads[idx].y += dy;
    board_.grid.insert({EntityKind::Pad, idx}, board_.pads[idx].obb().bbox());
  }

  void move_component(size_t idx, double dx, double dy) {
    if (idx >= board_.components.size()) return;
    if (undo_comps_.find(idx) == undo_comps_.end()) {
      undo_comps_[idx] = board_.components[idx];
    }
    board_.grid.remove({EntityKind::Component, idx});
    board_.components[idx].x += dx;
    board_.components[idx].y += dy;
    board_.grid.insert({EntityKind::Component, idx}, board_.components[idx].obb().bbox());
    touched_comps_.insert(idx);
    moved_comp_records_.push_back({board_.components[idx].ref, dx, dy,
                                   board_.components[idx].x, board_.components[idx].y});
  }

  Violation validate() const {
    for (size_t idx : touched_tracks_) {
      if (idx >= board_.tracks.size() || !board_.tracks[idx].alive) continue;
      Violation v = board_.check_track_clearance(board_.tracks[idx], idx);
      if (!v.ok) return v;
    }
    for (size_t idx : touched_vias_) {
      if (idx >= board_.vias.size() || !board_.vias[idx].alive) continue;
      Violation v = board_.check_via_clearance(board_.vias[idx], idx);
      if (!v.ok) return v;
    }
    for (size_t idx : touched_comps_) {
      if (idx >= board_.components.size()) continue;
      Violation v = board_.check_component_collision(board_.components[idx], idx);
      if (!v.ok) return v;
    }
    return {};
  }

  bool commit(PatchLog* log = nullptr, Violation* out_violation = nullptr, bool skip_validation = false) {
    if (!active_) return false;
    if (!skip_validation) {
      Violation v = validate();
      if (!v.ok) {
        if (out_violation) *out_violation = v;
        rollback();
        return false;
      }
    }
    if (log) {
      for (const auto& [idx, old_tr] : undo_tracks_) {
        log->record_track_removed(old_tr);
        if (board_.tracks[idx].alive) {
          log->record_track_added(board_.tracks[idx]);
        }
      }
      for (size_t idx : added_track_indices_) {
        if (idx < board_.tracks.size() && board_.tracks[idx].alive) {
          log->record_track_added(board_.tracks[idx]);
        }
      }
      for (size_t idx : added_via_indices_) {
        if (idx < board_.vias.size() && board_.vias[idx].alive) {
          log->record_via_added(board_.vias[idx]);
        }
      }
      for (const auto& m : moved_via_records_) {
        log->record_via_moved(m.id, m.net, m.ox, m.oy, m.nx, m.ny);
      }
      for (const auto& c : moved_comp_records_) {
        log->record_component_moved(c.ref, c.dx, c.dy, c.nx, c.ny);
      }
    }
    active_ = false;
    return true;
  }

  void rollback() {
    if (!active_) return;
    // Remove added vias/tracks from back to front
    while (board_.vias.size() > initial_vias_len_) {
      size_t idx = board_.vias.size() - 1;
      board_.grid.remove({EntityKind::Via, idx});
      board_.vias.pop_back();
    }
    while (board_.tracks.size() > initial_tracks_len_) {
      size_t idx = board_.tracks.size() - 1;
      board_.grid.remove({EntityKind::Track, idx});
      board_.tracks.pop_back();
    }
    for (const auto& [idx, old_tr] : undo_tracks_) {
      board_.raw_restore_track(idx, old_tr);
    }
    for (const auto& [idx, old_v] : undo_vias_) {
      board_.raw_restore_via(idx, old_v);
    }
    for (const auto& [idx, old_p] : undo_pads_) {
      board_.grid.remove({EntityKind::Pad, idx});
      board_.pads[idx] = old_p;
      board_.grid.insert({EntityKind::Pad, idx}, old_p.obb().bbox());
    }
    for (const auto& [idx, old_c] : undo_comps_) {
      board_.grid.remove({EntityKind::Component, idx});
      board_.components[idx] = old_c;
      board_.grid.insert({EntityKind::Component, idx}, old_c.obb().bbox());
    }
    active_ = false;
  }

  ~Transaction() {
    if (active_) rollback();
  }

private:
  struct ViaMoveRec {
    std::string id, net;
    double ox, oy, nx, ny;
  };
  struct CompMoveRec {
    std::string ref;
    double dx, dy, nx, ny;
  };

  Board& board_;
  bool active_ = false;
  size_t initial_tracks_len_ = 0;
  size_t initial_vias_len_ = 0;
  std::unordered_map<size_t, Track> undo_tracks_;
  std::unordered_map<size_t, Via> undo_vias_;
  std::unordered_map<size_t, Pad> undo_pads_;
  std::unordered_map<size_t, Component> undo_comps_;
  std::vector<size_t> added_track_indices_;
  std::vector<size_t> added_via_indices_;
  std::vector<size_t> removed_track_indices_;
  std::vector<ViaMoveRec> moved_via_records_;
  std::vector<CompMoveRec> moved_comp_records_;
  std::unordered_set<size_t> touched_tracks_;
  std::unordered_set<size_t> touched_vias_;
  std::unordered_set<size_t> touched_comps_;
};

}  // namespace pcb
