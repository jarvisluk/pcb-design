#include <chrono>
#include <cstring>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#include "board.hpp"
#include "json_min.hpp"
#include "passes.hpp"
#include "primitives.hpp"

namespace {

std::vector<std::string> split_csv(const std::string& s) {
  std::vector<std::string> out;
  std::stringstream ss(s);
  std::string item;
  while (std::getline(ss, item, ',')) {
    if (!item.empty()) out.push_back(item);
  }
  return out;
}

std::vector<pcb::geom::Vec2> parse_points(const pcb::json::Value& arr) {
  std::vector<pcb::geom::Vec2> pts;
  if (!arr.is_array()) return pts;
  for (const auto& item : arr.as_array()) {
    if (item.is_array() && item.as_array().size() >= 2) {
      pts.push_back({item.as_array()[0].as_double(), item.as_array()[1].as_double()});
    } else if (item.is_object()) {
      pts.push_back({item.at("x").as_double(), item.at("y").as_double()});
    }
  }
  return pts;
}

void print_usage() {
  std::cerr
      << "Usage:\n"
      << "  pcb_opt --mode auto-fix --in board.json --out patch.json [--passes gloss,shove,power,diff] [--clearance 0.15] [--drill-clearance 0.20]\n"
      << "  pcb_opt --mode inspect-zone --in board.json --x 10 --y 20 --radius 3.0 [--out out.json]\n"
      << "  pcb_opt --mode primitive --in board.json --cmd cmd.json --out patch.json\n";
}

}  // namespace

int main(int argc, char** argv) {
  std::string mode;
  std::string in_path;
  std::string out_path;
  std::string cmd_path;
  std::string passes_str = "gloss,shove,power,diff";
  double x = 0.0, y = 0.0, radius = 3.0;
  double clearance = 0.15;
  double drill_clearance = 0.20;

  for (int i = 1; i < argc; ++i) {
    std::string a = argv[i];
    auto next = [&]() -> std::string {
      if (i + 1 >= argc) throw std::runtime_error("Missing value for " + a);
      return argv[++i];
    };
    if (a == "--mode") mode = next();
    else if (a == "--in") in_path = next();
    else if (a == "--out") out_path = next();
    else if (a == "--cmd") cmd_path = next();
    else if (a == "--passes") passes_str = next();
    else if (a == "--x") x = std::stod(next());
    else if (a == "--y") y = std::stod(next());
    else if (a == "--radius") radius = std::stod(next());
    else if (a == "--clearance") clearance = std::stod(next());
    else if (a == "--drill-clearance") drill_clearance = std::stod(next());
    else if (a == "--help" || a == "-h") {
      print_usage();
      return 0;
    } else {
      std::cerr << "Unknown argument: " << a << "\n";
      print_usage();
      return 2;
    }
  }

  if (mode.empty() || in_path.empty()) {
    print_usage();
    return 2;
  }

  try {
    auto t_start = std::chrono::steady_clock::now();
    pcb::Board board;
    board.rules.min_clearance_mm = clearance;
    board.rules.min_drill_to_copper_mm = drill_clearance;
    board.load_json(pcb::json::load_file(in_path));

    if (mode == "inspect-zone") {
      pcb::json::Value res = pcb::primitives::inspect_zone(board, x, y, radius);
      if (!out_path.empty()) {
        pcb::json::save_file(out_path, res, 2);
      } else {
        std::cout << res.dump(2) << '\n';
      }
      return 0;
    }

    pcb::PatchLog log;

    if (mode == "auto-fix") {
      auto pass_list = split_csv(passes_str);
      for (const auto& p : pass_list) {
        if (p == "gloss") log.pass_stats.push_back(pcb::passes::gloss_pass(board, log));
        else if (p == "shove") log.pass_stats.push_back(pcb::passes::shove_pass(board, log));
        else if (p == "power") log.pass_stats.push_back(pcb::passes::power_pass(board, log));
        else if (p == "diff" || p == "diff_recouple") log.pass_stats.push_back(pcb::passes::diff_recouple_pass(board, log));
        else throw std::runtime_error("Unknown pass: " + p);
      }
      double total_ms = std::chrono::duration<double, std::milli>(
          std::chrono::steady_clock::now() - t_start).count();
      pcb::json::Value patch = log.to_json(total_ms);
      if (!out_path.empty()) {
        pcb::json::save_file(out_path, patch, 2);
      } else {
        std::cout << patch.dump(2) << '\n';
      }
      return 0;
    }

    if (mode == "primitive") {
      if (cmd_path.empty()) {
        std::cerr << "--cmd is required for --mode primitive\n";
        return 2;
      }
      pcb::json::Value cmd = pcb::json::load_file(cmd_path);
      std::string op = cmd.at("op").as_string_or(cmd.at("primitive").as_string());
      pcb::primitives::PrimitiveResult pr;
      bool handled = false;
      int extra_placed = 0;

      if (op == "fanout_pad") {
        handled = true;
        pr = pcb::primitives::fanout_pad(
            board, &log,
            cmd.at("pad_id").as_string(),
            cmd.at("dir_deg").as_double(0.0),
            cmd.at("trunk_width").as_double(board.rules.default_signal_width_mm),
            cmd.at("total_len").as_double(1.2),
            cmd.at("neck_len").as_double(0.5),
            cmd.at("neck_width").as_double(0.15));
      } else if (op == "route_octilinear") {
        handled = true;
        pr = pcb::primitives::route_octilinear(
            board, &log,
            cmd.at("net").as_string(),
            cmd.at("layer").as_string_or("Top"),
            parse_points(cmd.at("waypoints")),
            cmd.at("width").as_double(board.rules.default_signal_width_mm),
            cmd.at("chamfer_mm").as_double(0.25));
      } else if (op == "route_diff_centerline") {
        handled = true;
        pr = pcb::primitives::route_diff_centerline(
            board, &log,
            cmd.at("p_net").as_string(),
            cmd.at("n_net").as_string(),
            cmd.at("layer").as_string_or("Top"),
            parse_points(cmd.at("centerline")),
            cmd.at("width").as_double(0.15),
            cmd.at("gap").as_double(0.15),
            cmd.at("add_transition_vias").as_bool(false),
            cmd.at("end_layer").as_string_or("Bottom"),
            cmd.at("gnd_net").as_string_or("GND"));
      } else if (op == "place_power_via_array") {
        handled = true;
        extra_placed = pcb::primitives::place_power_via_array(
            board, &log,
            cmd.at("net").as_string(),
            cmd.at("x").as_double(),
            cmd.at("y").as_double(),
            cmd.at("count").as_int(4),
            cmd.at("diameter").as_double(0.0),
            cmd.at("hole").as_double(0.0),
            cmd.at("pitch").as_double(0.0),
            cmd.at("start_layer").as_string_or("Top"),
            cmd.at("end_layer").as_string_or("Bottom"));
        pr = {extra_placed > 0, "placed=" + std::to_string(extra_placed), {}};
      } else if (op == "nudge_component") {
        handled = true;
        pr = pcb::primitives::nudge_component(
            board, &log,
            cmd.at("ref").as_string(),
            cmd.at("dx").as_double(),
            cmd.at("dy").as_double());
      } else if (op == "inspect_zone") {
        pcb::json::Value res = pcb::primitives::inspect_zone(
            board,
            cmd.at("x").as_double(),
            cmd.at("y").as_double(),
            cmd.at("radius_mm").as_double(3.0));
        if (!out_path.empty()) pcb::json::save_file(out_path, res, 2);
        else std::cout << res.dump(2) << '\n';
        return 0;
      }

      if (!handled) throw std::runtime_error("Unknown primitive op: " + op);

      double total_ms = std::chrono::duration<double, std::milli>(
          std::chrono::steady_clock::now() - t_start).count();
      pcb::PassStats ps;
      ps.name = op;
      ps.fixed = (op == "place_power_via_array") ? extra_placed : (pr.ok ? 1 : 0);
      ps.rolled_back = pr.ok ? 0 : 1;
      ps.blocked = static_cast<int>(log.blocked_items.size());
      ps.elapsed_ms = total_ms;
      log.pass_stats.push_back(ps);

      pcb::json::Value patch = log.to_json(total_ms);
      patch.set("ok", pr.ok);
      patch.set("message", pr.message);
      if (!out_path.empty()) {
        pcb::json::save_file(out_path, patch, 2);
      } else {
        std::cout << patch.dump(2) << '\n';
      }
      return 0;
    }

    std::cerr << "Unknown mode: " << mode << "\n";
    return 2;
  } catch (const std::exception& e) {
    std::cerr << "ERROR: " << e.what() << "\n";
    return 1;
  }
}
