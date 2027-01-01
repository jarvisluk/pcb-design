#pragma once

#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <variant>
#include <vector>

namespace pcb::json {

class Value {
public:
  using Array = std::vector<Value>;
  using Object = std::vector<std::pair<std::string, Value>>;
  using Storage = std::variant<std::nullptr_t, bool, double, std::string, Array, Object>;

  Value() : data_(nullptr) {}
  Value(std::nullptr_t) : data_(nullptr) {}
  Value(bool b) : data_(b) {}
  Value(int v) : data_(static_cast<double>(v)) {}
  Value(int64_t v) : data_(static_cast<double>(v)) {}
  Value(size_t v) : data_(static_cast<double>(v)) {}
  Value(double d) : data_(d) {}
  Value(const char* s) : data_(std::string(s)) {}
  Value(std::string s) : data_(std::move(s)) {}
  Value(Array a) : data_(std::move(a)) {}
  Value(Object o) : data_(std::move(o)) {}

  static Value object() { return Value(Object{}); }
  static Value array() { return Value(Array{}); }

  bool is_null() const { return std::holds_alternative<std::nullptr_t>(data_); }
  bool is_bool() const { return std::holds_alternative<bool>(data_); }
  bool is_number() const { return std::holds_alternative<double>(data_); }
  bool is_string() const { return std::holds_alternative<std::string>(data_); }
  bool is_array() const { return std::holds_alternative<Array>(data_); }
  bool is_object() const { return std::holds_alternative<Object>(data_); }

  bool as_bool(bool def = false) const {
    return is_bool() ? std::get<bool>(data_) : def;
  }
  double as_double(double def = 0.0) const {
    if (is_number()) return std::get<double>(data_);
    if (is_string()) {
      const auto& s = std::get<std::string>(data_);
      char* end = nullptr;
      double v = std::strtod(s.c_str(), &end);
      if (end != s.c_str()) return v;
    }
    return def;
  }
  int as_int(int def = 0) const {
    return is_number() ? static_cast<int>(std::llround(std::get<double>(data_))) : def;
  }
  const std::string& as_string() const {
    static const std::string empty;
    return is_string() ? std::get<std::string>(data_) : empty;
  }
  std::string as_string_or(std::string def) const {
    return is_string() ? std::get<std::string>(data_) : std::move(def);
  }
  const Array& as_array() const {
    static const Array empty;
    return is_array() ? std::get<Array>(data_) : empty;
  }
  Array& as_array_mut() { return std::get<Array>(data_); }
  const Object& as_object() const {
    static const Object empty;
    return is_object() ? std::get<Object>(data_) : empty;
  }
  Object& as_object_mut() { return std::get<Object>(data_); }

  const Value* find(std::string_view key) const {
    if (!is_object()) return nullptr;
    for (const auto& [k, v] : std::get<Object>(data_)) {
      if (k == key) return &v;
    }
    return nullptr;
  }

  Value* find_mut(std::string_view key) {
    if (!is_object()) return nullptr;
    for (auto& [k, v] : std::get<Object>(data_)) {
      if (k == key) return &v;
    }
    return nullptr;
  }

  bool contains(std::string_view key) const { return find(key) != nullptr; }

  const Value& at(std::string_view key) const {
    static const Value null_val;
    const Value* p = find(key);
    return p ? *p : null_val;
  }

  void set(std::string key, Value val) {
    if (!is_object()) data_ = Object{};
    auto& obj = std::get<Object>(data_);
    for (auto& [k, v] : obj) {
      if (k == key) {
        v = std::move(val);
        return;
      }
    }
    obj.emplace_back(std::move(key), std::move(val));
  }

  void push_back(Value val) {
    if (!is_array()) data_ = Array{};
    std::get<Array>(data_).push_back(std::move(val));
  }

  std::string dump(int indent = -1) const {
    std::string out;
    out.reserve(256);
    dump_to(out, indent, 0);
    return out;
  }

private:
  Storage data_;

  static void escape_string(std::string& out, std::string_view s) {
    out.push_back('"');
    for (unsigned char c : s) {
      switch (c) {
        case '"': out += "\\\""; break;
        case '\\': out += "\\\\"; break;
        case '\b': out += "\\b"; break;
        case '\f': out += "\\f"; break;
        case '\n': out += "\\n"; break;
        case '\r': out += "\\r"; break;
        case '\t': out += "\\t"; break;
        default:
          if (c < 0x20) {
            char buf[8];
            std::snprintf(buf, sizeof(buf), "\\u%04x", c);
            out += buf;
          } else {
            out.push_back(static_cast<char>(c));
          }
      }
    }
    out.push_back('"');
  }

  static void format_number(std::string& out, double d) {
    if (!std::isfinite(d)) {
      out += "null";
      return;
    }
    if (std::fabs(d) < 1e-12) {
      out += "0";
      return;
    }
    double rounded = std::round(d);
    if (std::fabs(d - rounded) < 1e-10 && std::fabs(d) < 1e15) {
      char buf[32];
      std::snprintf(buf, sizeof(buf), "%.0f", rounded);
      out += buf;
      return;
    }
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%.6f", d);
    // Strip trailing zeros
    size_t len = std::strlen(buf);
    while (len > 0 && buf[len - 1] == '0') --len;
    if (len > 0 && buf[len - 1] == '.') --len;
    buf[len] = '\0';
    if (std::strcmp(buf, "-0") == 0) {
      out += "0";
    } else {
      out += buf;
    }
  }

  static void add_indent(std::string& out, int indent, int depth) {
    if (indent >= 0) {
      out.push_back('\n');
      out.append(static_cast<size_t>(indent * depth), ' ');
    }
  }

  void dump_to(std::string& out, int indent, int depth) const {
    if (is_null()) {
      out += "null";
    } else if (is_bool()) {
      out += std::get<bool>(data_) ? "true" : "false";
    } else if (is_number()) {
      format_number(out, std::get<double>(data_));
    } else if (is_string()) {
      escape_string(out, std::get<std::string>(data_));
    } else if (is_array()) {
      const auto& arr = std::get<Array>(data_);
      if (arr.empty()) {
        out += "[]";
        return;
      }
      out.push_back('[');
      for (size_t i = 0; i < arr.size(); ++i) {
        if (i > 0) out.push_back(',');
        add_indent(out, indent, depth + 1);
        arr[i].dump_to(out, indent, depth + 1);
      }
      add_indent(out, indent, depth);
      out.push_back(']');
    } else if (is_object()) {
      const auto& obj = std::get<Object>(data_);
      if (obj.empty()) {
        out += "{}";
        return;
      }
      out.push_back('{');
      for (size_t i = 0; i < obj.size(); ++i) {
        if (i > 0) out.push_back(',');
        add_indent(out, indent, depth + 1);
        escape_string(out, obj[i].first);
        out.push_back(':');
        if (indent >= 0) out.push_back(' ');
        obj[i].second.dump_to(out, indent, depth + 1);
      }
      add_indent(out, indent, depth);
      out.push_back('}');
    }
  }
};

class Parser {
public:
  explicit Parser(std::string_view src) : src_(src), pos_(0) {}

  Value parse() {
    skip_ws();
    Value v = parse_value();
    skip_ws();
    if (pos_ != src_.size()) {
      throw std::runtime_error("JSON trailing characters at offset " + std::to_string(pos_));
    }
    return v;
  }

private:
  std::string_view src_;
  size_t pos_;

  void skip_ws() {
    while (pos_ < src_.size()) {
      char c = src_[pos_];
      if (c == ' ' || c == '\t' || c == '\r' || c == '\n') {
        ++pos_;
      } else {
        break;
      }
    }
  }

  char peek() const {
    return pos_ < src_.size() ? src_[pos_] : '\0';
  }

  char next() {
    if (pos_ >= src_.size()) throw std::runtime_error("JSON unexpected EOF");
    return src_[pos_++];
  }

  void expect(char c) {
    char got = next();
    if (got != c) {
      throw std::runtime_error(std::string("JSON expected '") + c + "' got '" + got + "' at offset " + std::to_string(pos_));
    }
  }

  Value parse_value() {
    skip_ws();
    char c = peek();
    if (c == '{') return parse_object();
    if (c == '[') return parse_array();
    if (c == '"') return Value(parse_string());
    if (c == 't') return parse_literal("true", Value(true));
    if (c == 'f') return parse_literal("false", Value(false));
    if (c == 'n') return parse_literal("null", Value(nullptr));
    if (c == '-' || std::isdigit(static_cast<unsigned char>(c))) return parse_number();
    throw std::runtime_error(std::string("JSON unexpected char '") + c + "' at offset " + std::to_string(pos_));
  }

  Value parse_literal(std::string_view lit, Value val) {
    if (src_.substr(pos_, lit.size()) != lit) {
      throw std::runtime_error("JSON invalid literal at offset " + std::to_string(pos_));
    }
    pos_ += lit.size();
    return val;
  }

  static uint32_t hex4(std::string_view s) {
    uint32_t v = 0;
    for (int i = 0; i < 4; ++i) {
      char c = s[i];
      v <<= 4;
      if (c >= '0' && c <= '9') v |= static_cast<uint32_t>(c - '0');
      else if (c >= 'a' && c <= 'f') v |= static_cast<uint32_t>(10 + c - 'a');
      else if (c >= 'A' && c <= 'F') v |= static_cast<uint32_t>(10 + c - 'A');
      else throw std::runtime_error("JSON invalid unicode escape");
    }
    return v;
  }

  static void append_utf8(std::string& out, uint32_t cp) {
    if (cp <= 0x7F) {
      out.push_back(static_cast<char>(cp));
    } else if (cp <= 0x7FF) {
      out.push_back(static_cast<char>(0xC0 | (cp >> 6)));
      out.push_back(static_cast<char>(0x80 | (cp & 0x3F)));
    } else if (cp <= 0xFFFF) {
      out.push_back(static_cast<char>(0xE0 | (cp >> 12)));
      out.push_back(static_cast<char>(0x80 | ((cp >> 6) & 0x3F)));
      out.push_back(static_cast<char>(0x80 | (cp & 0x3F)));
    } else {
      out.push_back(static_cast<char>(0xF0 | (cp >> 18)));
      out.push_back(static_cast<char>(0x80 | ((cp >> 12) & 0x3F)));
      out.push_back(static_cast<char>(0x80 | ((cp >> 6) & 0x3F)));
      out.push_back(static_cast<char>(0x80 | (cp & 0x3F)));
    }
  }

  std::string parse_string() {
    expect('"');
    std::string out;
    while (pos_ < src_.size()) {
      char c = next();
      if (c == '"') return out;
      if (c == '\\') {
        char e = next();
        switch (e) {
          case '"': out.push_back('"'); break;
          case '\\': out.push_back('\\'); break;
          case '/': out.push_back('/'); break;
          case 'b': out.push_back('\b'); break;
          case 'f': out.push_back('\f'); break;
          case 'n': out.push_back('\n'); break;
          case 'r': out.push_back('\r'); break;
          case 't': out.push_back('\t'); break;
          case 'u': {
            if (pos_ + 4 > src_.size()) throw std::runtime_error("JSON truncated unicode escape");
            uint32_t cp = hex4(src_.substr(pos_, 4));
            pos_ += 4;
            if (cp >= 0xD800 && cp <= 0xDBFF && pos_ + 6 <= src_.size() && src_[pos_] == '\\' && src_[pos_ + 1] == 'u') {
              uint32_t low = hex4(src_.substr(pos_ + 2, 4));
              pos_ += 6;
              cp = 0x10000 + (((cp - 0xD800) << 10) | (low - 0xDC00));
            }
            append_utf8(out, cp);
            break;
          }
          default:
            throw std::runtime_error("JSON invalid escape");
        }
      } else {
        out.push_back(c);
      }
    }
    throw std::runtime_error("JSON unterminated string");
  }

  Value parse_number() {
    size_t start = pos_;
    if (peek() == '-') ++pos_;
    while (pos_ < src_.size() && std::isdigit(static_cast<unsigned char>(src_[pos_]))) ++pos_;
    if (pos_ < src_.size() && src_[pos_] == '.') {
      ++pos_;
      while (pos_ < src_.size() && std::isdigit(static_cast<unsigned char>(src_[pos_]))) ++pos_;
    }
    if (pos_ < src_.size() && (src_[pos_] == 'e' || src_[pos_] == 'E')) {
      ++pos_;
      if (pos_ < src_.size() && (src_[pos_] == '+' || src_[pos_] == '-')) ++pos_;
      while (pos_ < src_.size() && std::isdigit(static_cast<unsigned char>(src_[pos_]))) ++pos_;
    }
    std::string num_str(src_.substr(start, pos_ - start));
    char* end = nullptr;
    double d = std::strtod(num_str.c_str(), &end);
    if (end == num_str.c_str()) {
      throw std::runtime_error("JSON invalid number: " + num_str);
    }
    return Value(d);
  }

  Value parse_array() {
    expect('[');
    Value::Array arr;
    skip_ws();
    if (peek() == ']') {
      ++pos_;
      return Value(std::move(arr));
    }
    while (true) {
      arr.push_back(parse_value());
      skip_ws();
      char c = peek();
      if (c == ',') {
        ++pos_;
        continue;
      }
      if (c == ']') {
        ++pos_;
        break;
      }
      throw std::runtime_error("JSON expected ',' or ']' in array");
    }
    return Value(std::move(arr));
  }

  Value parse_object() {
    expect('{');
    Value::Object obj;
    skip_ws();
    if (peek() == '}') {
      ++pos_;
      return Value(std::move(obj));
    }
    while (true) {
      skip_ws();
      std::string key = parse_string();
      skip_ws();
      expect(':');
      Value val = parse_value();
      obj.emplace_back(std::move(key), std::move(val));
      skip_ws();
      char c = peek();
      if (c == ',') {
        ++pos_;
        continue;
      }
      if (c == '}') {
        ++pos_;
        break;
      }
      throw std::runtime_error("JSON expected ',' or '}' in object");
    }
    return Value(std::move(obj));
  }
};

inline Value parse(std::string_view src) {
  return Parser(src).parse();
}

inline Value load_file(const std::string& path) {
  std::ifstream ifs(path);
  if (!ifs) throw std::runtime_error("Failed to open file: " + path);
  std::ostringstream oss;
  oss << ifs.rdbuf();
  return parse(oss.str());
}

inline void save_file(const std::string& path, const Value& v, int indent = 2) {
  std::ofstream ofs(path);
  if (!ofs) throw std::runtime_error("Failed to write file: " + path);
  ofs << v.dump(indent) << '\n';
}

}  // namespace pcb::json
