#include "scout_base/protocol.hpp"

#include <charconv>
#include <cmath>
#include <cstdio>

namespace scout_base::protocol
{

namespace
{

const std::pair<uint16_t, const char *> kFlagNames[] = {
  {FLAG_DROP, "DROP"}, {FLAG_FWD_BLOCKED, "FWD_BLOCKED"}, {FLAG_WATCHDOG, "WATCHDOG"},
  {FLAG_ESTOP, "ESTOP"}, {FLAG_OVERRIDE, "OVERRIDE"}, {FLAG_SONAR_BLOCK, "SONAR_BLOCK"},
  {FLAG_LOW_BATT, "LOW_BATT"}, {FLAG_CRIT_BATT, "CRIT_BATT"}, {FLAG_LINE, "LINE"},
  {FLAG_BUTTON, "BUTTON"}, {FLAG_RX_ERROR, "RX_ERROR"},
};

std::string_view strip(std::string_view s)
{
  const char * ws = " \t\r\n";
  const size_t a = s.find_first_not_of(ws);
  if (a == std::string_view::npos) {return {};}
  const size_t b = s.find_last_not_of(ws);
  return s.substr(a, b - a + 1);
}

std::vector<std::string_view> split(std::string_view s, char sep)
{
  std::vector<std::string_view> out;
  size_t start = 0;
  while (true) {
    const size_t p = s.find(sep, start);
    if (p == std::string_view::npos) {
      out.push_back(s.substr(start));
      return out;
    }
    out.push_back(s.substr(start, p - start));
    start = p + 1;
  }
}

int64_t toInt(std::string_view f, const std::string & what)
{
  if (!f.empty() && f.front() == '+') {f.remove_prefix(1);}
  int64_t v = 0;
  const auto r = std::from_chars(f.data(), f.data() + f.size(), v);
  if (f.empty() || r.ec != std::errc() || r.ptr != f.data() + f.size()) {
    throw ProtocolError(what + ": not a number: '" + std::string(f) + "'");
  }
  return v;
}

std::vector<int64_t> ints(const std::vector<std::string_view> & args, size_t n,
  const std::string & what)
{
  if (args.size() != n) {
    throw ProtocolError(what + ": expected " + std::to_string(n) + " fields, got " +
            std::to_string(args.size()));
  }
  std::vector<int64_t> v;
  v.reserve(n);
  for (const auto & a : args) {v.push_back(toInt(a, what));}
  return v;
}

std::string encode(std::initializer_list<std::string> fields)
{
  std::string body;
  for (const auto & f : fields) {
    if (!body.empty()) {body += ',';}
    body += f;
  }
  return frame(body);
}

}  // namespace

const char * irName(int ir_class)
{
  switch (ir_class) {
    case IR_FLOOR: return "floor";
    case IR_LINE: return "line";
    case IR_VOID: return "void";
    case IR_DARK: return "dark";
    default: return "?";
  }
}

const std::vector<std::pair<std::string, std::string>> & configKeys()
{
  static const std::vector<std::pair<std::string, std::string>> keys = {
    {"watchdog_ms", "WDG"},
    {"ramp_pwm_per_s", "RMP"},
    {"motor_flags", "FLG"},
    {"ir_reflex", "IRE"},
    {"ir_dark_level", "IRP"},
    {"ir_line_threshold", "IRL"},
    {"ir_void_threshold", "IRV"},
    {"ir_debounce_ms", "IRT"},
    {"sonar_stop_mm", "SON"},
    {"servo_center", "SCN"},
    {"servo_sign", "SSG"},
    {"creep_pwm", "CRP"},
    {"vbat_low_mv", "VLO"},
    {"vbat_crit_mv", "VCR"},
    {"max_pwm", "MXP"},
    {"corner_dark_level", "IRC"},
  };
  return keys;
}

std::string configKey(const std::string & param_name)
{
  for (const auto & [name, key] : configKeys()) {
    if (name == param_name) {return key;}
  }
  return "";
}

std::vector<std::string> Telemetry::flagNames() const
{
  std::vector<std::string> names;
  for (const auto & [bit, name] : kFlagNames) {
    if (flags & bit) {names.emplace_back(name);}
  }
  return names;
}

std::string McuWarning::text() const
{
  switch (code) {
    case 1: return "line too long";
    case 2: return "bad checksum";
    case 3: return "unknown command";
    case 4: return "bad arguments";
    default: return "warning " + std::to_string(code);
  }
}

uint8_t checksum(std::string_view body)
{
  uint8_t cs = 0;
  for (char c : body) {cs ^= static_cast<uint8_t>(c);}
  return cs;
}

std::string frame(const std::string & body)
{
  char tail[8];
  std::snprintf(tail, sizeof(tail), "*%02X\n", checksum(body));
  return "$" + body + tail;
}

std::string motorCommand(int left, int right)
{
  return encode({"M", std::to_string(left), std::to_string(right)});
}

std::string sonarSweep(int center_deg, int half_width_deg, int step_deg)
{
  return encode({"S", std::to_string(center_deg), std::to_string(half_width_deg),
      std::to_string(step_deg)});
}

std::string configCommand(const std::string & key, int value)
{
  return encode({"C", key, std::to_string(value)});
}

std::string overrideCommand(int ms) {return encode({"O", std::to_string(ms)});}

std::string estopCommand(bool on) {return encode({"E", on ? "1" : "0"});}

std::string queryCommand() {return encode({"Q"});}

Message parseLine(std::string_view raw)
{
  const std::string_view line = strip(raw);
  if (line.empty() || line.front() != '$') {
    throw ProtocolError("not a frame: '" + std::string(line) + "'");
  }
  const size_t star = line.rfind('*');
  if (star == std::string_view::npos || line.size() != star + 3) {
    throw ProtocolError("no checksum: '" + std::string(line) + "'");
  }
  const std::string_view body = line.substr(1, star - 1);
  unsigned cs = 0;
  const char * digits = line.data() + star + 1;
  const auto r = std::from_chars(digits, digits + 2, cs, 16);
  if (r.ec != std::errc() || r.ptr != digits + 2) {
    throw ProtocolError("bad checksum digits: '" + std::string(line) + "'");
  }
  if (cs != checksum(body)) {
    throw ProtocolError("checksum mismatch: '" + std::string(line) + "'");
  }
  auto fields = split(body, ',');
  const std::string_view kind = fields.front();
  const std::vector<std::string_view> args(fields.begin() + 1, fields.end());

  if (kind == "T") {
    const auto v = ints(args, 6 + kNumIr, "T");
    Telemetry t;
    t.mcu_ms = v[0];
    const int64_t cls = v[1 + kNumIr];
    for (int i = 0; i < kNumIr; ++i) {
      t.ir_raw[i] = static_cast<int>(v[1 + i]);
      t.ir_class[i] = static_cast<uint8_t>((cls >> (2 * i)) & 3);
    }
    t.flags = static_cast<uint16_t>(v[2 + kNumIr]);
    t.pwm_left = static_cast<int>(v[3 + kNumIr]);
    t.pwm_right = static_cast<int>(v[4 + kNumIr]);
    t.vbat_mv = static_cast<int>(v[5 + kNumIr]);
    return t;
  }
  if (kind == "R") {
    const auto v = ints(args, 3, "R");
    SonarReading s;
    s.mcu_ms = v[0];
    s.angle_rad = (static_cast<double>(v[1]) / 100.0) * M_PI / 180.0;
    if (v[2] > 0) {s.range_m = static_cast<double>(v[2]) / 1000.0;}
    return s;
  }
  if (kind == "H") {
    if (args.size() != 4) {throw ProtocolError("H: expected 4 fields");}
    Hello h;
    h.version = std::string(args[0]);
    h.protocol = static_cast<int>(toInt(args[1], "H"));
    h.profile = static_cast<int>(toInt(args[2], "H"));
    const int64_t feat = toInt(args[3], "H");
    h.analog_ir = feat & 1;
    h.has_vbat = feat & 2;
    h.has_button = feat & 4;
    h.corner_ir = feat & 8;
    return h;
  }
  if (kind == "K") {
    if (args.size() != 2) {throw ProtocolError("K: expected 2 fields");}
    return ConfigEcho{std::string(args[0]), static_cast<int>(toInt(args[1], "K"))};
  }
  if (kind == "W") {
    return McuWarning{static_cast<int>(ints(args, 1, "W")[0])};
  }
  throw ProtocolError("unknown frame type '" + std::string(kind) + "'");
}

std::string describe(const Message & msg)
{
  char buf[256];
  if (const auto * h = std::get_if<Hello>(&msg)) {
    std::snprintf(buf, sizeof(buf),
      "Hello(version=%s, protocol=%d, profile=%d, analog_ir=%d, has_vbat=%d, has_button=%d,"
      " corner_ir=%d)", h->version.c_str(), h->protocol, h->profile, h->analog_ir,
      h->has_vbat, h->has_button, h->corner_ir);
  } else if (const auto * k = std::get_if<ConfigEcho>(&msg)) {
    std::snprintf(buf, sizeof(buf), "ConfigEcho(key=%s, value=%d)", k->key.c_str(), k->value);
  } else if (const auto * w = std::get_if<McuWarning>(&msg)) {
    std::snprintf(buf, sizeof(buf), "McuWarning(code=%d: %s)", w->code, w->text().c_str());
  } else if (const auto * s = std::get_if<SonarReading>(&msg)) {
    char range[32] = "no echo";
    if (s->range_m) {std::snprintf(range, sizeof(range), "%.3f m", *s->range_m);}
    std::snprintf(buf, sizeof(buf), "SonarReading(angle=%+.1f deg, range=%s)",
      s->angle_rad * 180.0 / M_PI, range);
  } else {
    const auto & t = std::get<Telemetry>(msg);
    std::snprintf(buf, sizeof(buf), "Telemetry(ms=%lld, flags=%u, pwm=%d/%d)",
      static_cast<long long>(t.mcu_ms), t.flags, t.pwm_left, t.pwm_right);
  }
  return buf;
}

std::vector<std::string> LineAssembler::feed(const char * data, size_t n)
{
  buf_.append(data, n);
  std::vector<std::string> lines;
  while (true) {
    const size_t nl = buf_.find('\n');
    if (nl == std::string::npos) {
      if (buf_.size() > kMaxLine) {buf_.clear();}  // garbage with no newline
      return lines;
    }
    std::string raw = buf_.substr(0, nl);
    buf_.erase(0, nl + 1);
    const size_t start = raw.rfind('$');
    if (start == std::string::npos) {continue;}
    std::string line = raw.substr(start);
    bool ascii = true;
    for (char c : line) {
      if (static_cast<unsigned char>(c) > 127) {ascii = false;}
    }
    if (!ascii) {continue;}
    while (!line.empty() && line.back() == '\r') {line.pop_back();}
    lines.push_back(std::move(line));
  }
}

}  // namespace scout_base::protocol
