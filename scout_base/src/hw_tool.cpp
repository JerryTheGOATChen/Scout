// Bring-up tool for the Uno, without ROS: `ros2 run scout_base scout_hw <command>`.
//
//   monitor   live line sensors, flags, PWM and sonar
//   wheels    guided wheel test that works out motor_flags (wheels off the ground!)
//   ir        line-sensor readings and threshold suggestions
//   sonar     sweep the sonar and print a range per angle
//   send      send one raw frame body, e.g.  scout_hw send "C,IRE,0"
//
// Stop the ROS driver first: only one program can hold the serial port.
#include <csignal>

#include <algorithm>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <iostream>
#include <map>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <variant>
#include <vector>

#include "scout_base/protocol.hpp"
#include "scout_base/serial_port.hpp"

namespace proto = scout_base::protocol;

namespace
{

const char * kUsage =
  "usage: scout_hw [--port /dev/elegoo] [--baud 115200] <command>\n"
  "\n"
  "  monitor            live line sensors, flags, PWM and sonar\n"
  "  wheels [--pwm N]   guided wheel test that works out motor_flags (wheels off the ground!)\n"
  "  ir                 line-sensor readings and threshold suggestions\n"
  "  sonar              sweep the sonar and print a range per angle\n"
  "  send <body>        send one raw frame body, e.g.  scout_hw send \"C,IRE,0\"\n"
  "\n"
  "Stop the ROS driver first: only one program can hold the serial port.\n";

std::atomic<bool> g_abort{false};

void onSignal(int) {g_abort = true;}

struct Aborted {};

double mono()
{
  return std::chrono::duration<double>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

void checkAbort()
{
  if (g_abort) {throw Aborted{};}
}

class Link
{
public:
  Link(const std::string & port, int baud)
  {
    ser_.open(port, baud, true);
    std::printf("opened %s; waiting for the Uno to boot...\n", port.c_str());
    std::fflush(stdout);
    const double deadline = mono() + 6.0;
    double last_q = 0.0;
    while (!hello) {
      checkAbort();
      if (mono() > deadline) {
        throw std::runtime_error("no reply from the Uno: wrong port, firmware not flashed,"
                " or the Bluetooth module is still plugged in");
      }
      if (mono() - last_q > 0.5) {
        send(proto::queryCommand());
        last_q = mono();
      }
      poll();
    }
    std::printf("firmware %s, protocol %d, profile %d, %s line sensors\n",
      hello->version.c_str(), hello->protocol, hello->profile,
      hello->analog_ir ? "analog" : "digital");
  }

  void send(const std::string & data) {ser_.write(data);}

  std::vector<proto::Message> poll(double duration = 0.0)
  {
    const double end = mono() + duration;
    std::vector<proto::Message> msgs;
    char buf[256];
    while (true) {
      checkAbort();
      const size_t n = ser_.read(buf, sizeof(buf), 20);
      for (const auto & line : asm_.feed(buf, n)) {
        proto::Message m;
        try {
          m = proto::parseLine(line);
        } catch (const proto::ProtocolError &) {
          continue;
        }
        if (const auto * h = std::get_if<proto::Hello>(&m)) {
          hello = *h;
        } else if (const auto * t = std::get_if<proto::Telemetry>(&m)) {
          last_t = *t;
        } else if (const auto * s = std::get_if<proto::SonarReading>(&m)) {
          last_sonar[static_cast<int>(std::lround(s->angle_rad * 180.0 / M_PI))] = *s;
        } else if (const auto * w = std::get_if<proto::McuWarning>(&m)) {
          std::printf("  [Uno warning: %s]\n", w->text().c_str());
        }
        msgs.push_back(m);
      }
      if (mono() >= end) {return msgs;}
    }
  }

  void drive(int left, int right, double seconds)
  {
    const double end = mono() + seconds;
    while (mono() < end) {
      send(proto::motorCommand(left, right));
      poll(0.05);
    }
    send(proto::motorCommand(0, 0));
  }

  std::optional<proto::Hello> hello;
  std::optional<proto::Telemetry> last_t;
  std::map<int, proto::SonarReading> last_sonar;  // by angle, degrees

private:
  scout_base::SerialPort ser_;
  proto::LineAssembler asm_;
};

std::string input(const std::string & prompt)
{
  std::cout << prompt << std::flush;
  std::string line;
  if (!std::getline(std::cin, line) || g_abort) {throw Aborted{};}
  return line;
}

char ask(const std::string & question, const std::string & options)
{
  std::string shown;
  for (char c : options) {
    if (!shown.empty()) {shown += '/';}
    shown += c;
  }
  while (true) {
    const std::string a = input(question + " [" + shown + "] ");
    const size_t i = a.find_first_not_of(" \t");
    if (i == std::string::npos) {continue;}
    const char c = static_cast<char>(std::tolower(static_cast<unsigned char>(a[i])));
    if (options.find(c) != std::string::npos) {return c;}
  }
}

std::string fmtIr(const proto::Telemetry & t)
{
  std::string s = "L/M/R";
  char b[32];
  for (int i = 0; i < proto::kNumIr; ++i) {
    std::snprintf(b, sizeof(b), " %5s(%4d)", proto::irName(t.ir_class[i]), t.ir_raw[i]);
    s += b;
  }
  return s;
}

void cmdMonitor(Link & link)
{
  link.send(proto::sonarSweep(0, 45, 15));
  std::printf("Ctrl-C to stop\n");
  while (true) {
    link.send(proto::motorCommand(0, 0));
    link.poll(0.1);
    if (!link.last_t) {continue;}
    const auto & t = *link.last_t;
    std::string sonar;
    char b[48];
    for (const auto & [deg, s] : link.last_sonar) {
      char r[16] = "--";
      if (s.range_m) {std::snprintf(r, sizeof(r), "%.2f", *s.range_m);}
      std::snprintf(b, sizeof(b), "%s%+d:%4s", sonar.empty() ? "" : " ", deg, r);
      sonar += b;
    }
    std::string vb;
    if (t.vbat_mv) {
      std::snprintf(b, sizeof(b), "%.2fV ", t.vbat_mv / 1000.0);
      vb = b;
    }
    std::string flags;
    for (const auto & n : t.flagNames()) {
      if (n != "WATCHDOG") {flags += (flags.empty() ? "" : ",") + n;}
    }
    if (flags.empty()) {flags = "-";}
    std::printf("\r%s  pwm %4d/%4d %s[%s]  sonar %s   ", fmtIr(t).c_str(), t.pwm_left,
      t.pwm_right, vb.c_str(), flags.c_str(), sonar.c_str());
    std::fflush(stdout);
  }
}

void cmdWheels(Link & link, int pwm)
{
  std::printf("\nPut the car on a box so all four wheels are OFF the ground.\n");
  input("Press Enter when ready...");
  int flags = 0;
  bool worked_out = false;
  for (int attempt = 0; attempt < 3; ++attempt) {
    link.send(proto::configCommand("FLG", flags));
    link.send(proto::configCommand("IRE", 0));  // lifted car: sensors see nothing
    link.poll(0.2);
    std::printf("\nDriving the LEFT side forward at PWM %d for 2 s...\n", pwm);
    std::fflush(stdout);
    link.drive(pwm, 0, 2.0);
    const char which = ask("Which wheels turned? left, right, none, both", "lrnb");
    if (which == 'n') {
      if (flags & proto::MF_SWAP_PWM) {
        throw std::runtime_error("Still nothing: check the battery switch and motor wiring.");
      }
      std::printf("-> The enable pins are crossed (common on V3 kits). Setting MF_SWAP_PWM.\n");
      flags |= proto::MF_SWAP_PWM;
      continue;
    }
    if (which == 'b') {
      throw std::runtime_error("Both sides turned: the L298N jumpers/wiring are not standard.");
    }
    if (which == 'r') {
      if (flags & proto::MF_SWAP_SIDES) {
        throw std::runtime_error("Swapping sides did not help: check the motor wiring.");
      }
      std::printf("-> Left and right are swapped. Setting MF_SWAP_SIDES.\n");
      flags |= proto::MF_SWAP_SIDES;
      continue;
    }
    if (ask("Did they turn forward (the way the car drives forward)?", "yn") == 'n') {
      flags |= proto::MF_INVERT_LEFT;
    }
    worked_out = true;
    break;
  }
  if (!worked_out) {throw std::runtime_error("Could not work out the wiring; see docs/BRINGUP.md");}

  link.send(proto::configCommand("FLG", flags));
  std::printf("\nDriving the RIGHT side forward at PWM %d for 2 s...\n", pwm);
  std::fflush(stdout);
  link.drive(0, pwm, 2.0);
  if (ask("Did the right wheels turn forward?", "yn") == 'n') {
    flags |= proto::MF_INVERT_RIGHT;
    link.send(proto::configCommand("FLG", flags));
  }

  std::printf("\nCheck: both sides forward for 2 s.\n");
  std::fflush(stdout);
  link.drive(pwm, pwm, 2.0);
  const bool ok = ask("Did all four wheels turn forward?", "yn") == 'y';
  link.send(proto::configCommand("IRE", 1));
  std::printf("\nmotor_flags: %d%s\n", flags, ok ? "" : "   (but the final check failed!)");
  std::printf("Put this in scout_bringup/config/hardware.yaml under base_bridge.\n");
}

std::string levels(const std::set<int> & s)
{
  std::string out = "[";
  for (int v : s) {out += (out.size() > 1 ? ", " : "") + std::to_string(v);}
  return out + "]";
}

void cmdIr(Link & link)
{
  using Sample = std::vector<std::vector<int>>;  // per sensor L/M/R
  auto sample = [&link](const std::string & label) {
      input("\nPlace the car " + label + ", then press Enter...");
      Sample vals(3);
      const double end = mono() + 1.5;
      while (mono() < end) {
        link.send(proto::motorCommand(0, 0));
        link.poll(0.05);
        if (link.last_t) {
          for (int i = 0; i < 3; ++i) {vals[i].push_back(link.last_t->ir_raw[i]);}
        }
      }
      if (vals[0].empty()) {throw std::runtime_error("no telemetry from the Uno");}
      std::string line = "  L/M/R";
      for (const auto & v : vals) {
        double mean = 0.0;
        for (int x : v) {mean += static_cast<double>(x) / v.size();}
        char b[64];
        std::snprintf(b, sizeof(b), "  %d..%d (mean %.0f)",
          *std::min_element(v.begin(), v.end()), *std::max_element(v.begin(), v.end()), mean);
        line += b;
      }
      std::printf("%s\n", line.c_str());
      return vals;
    };
  auto lo = [](const Sample & s) {
      int m = 1 << 30;
      for (const auto & v : s) {m = std::min(m, *std::min_element(v.begin(), v.end()));}
      return m;
    };
  auto hi = [](const Sample & s) {
      int m = -(1 << 30);
      for (const auto & v : s) {m = std::max(m, *std::max_element(v.begin(), v.end()));}
      return m;
    };
  auto set_of = [](const Sample & s) {
      std::set<int> out;
      for (const auto & v : s) {out.insert(v.begin(), v.end());}
      return out;
    };

  const bool analog = link.hello->analog_ir;
  const bool use_tape = ask("Will you use tape (dock strip, no-go lines)?"
      " Without it only drop-offs are calibrated.", "yn") == 'y';
  const Sample floor_s = sample("on the floor it will explore (all three sensors over floor)");
  const Sample tape_s = use_tape ?
    sample("with all three sensors over the dark tape you will use") : Sample{};
  const Sample air_s = sample("lifted 5 cm off the floor (the sensors see nothing)");
  std::printf("\n");
  if (!analog) {
    // Digital modules read tape and "nothing" alike: the lifted level is dark.
    const auto f = set_of(floor_s), a = set_of(air_s);
    std::printf("digital levels: floor %s, lifted %s\n", levels(f).c_str(), levels(a).c_str());
    if (f.size() != 1 || a.size() != 1 || f == a) {
      std::printf("The floor and lifted readings did not separate cleanly. If the line module"
        " has potentiometers, adjust them; or the floor may be too dark for IR.\n");
      return;
    }
    std::printf("ir_dark_level: %d\n", *a.begin());
    if (use_tape && set_of(tape_s) != a) {
      std::printf("warning: the tape did not read dark on every sensor, so the dock strip"
        " and no-go lines may go unnoticed.\n");
    }
    return;
  }
  const int floor = hi(floor_s), air = lo(air_s);
  if (floor >= air) {
    std::printf("Floor and lifted overlap: the sensors can't see a drop-off on this floor"
      " (docs/BRINGUP.md, phase 2).\n");
    return;
  }
  if (!use_tape) {
    // line threshold = void threshold: nothing is ever classed as tape
    const int v = (floor + air) / 2;
    std::printf("ir_void_threshold: %d\nir_line_threshold: %d\n", v, v);
    return;
  }
  const int tape_lo = lo(tape_s), tape_hi = hi(tape_s);
  if (floor >= tape_lo) {
    std::printf("Floor and tape overlap: this floor is too dark for tape boundaries."
      " Drop-off detection can still work:\n");
  } else {
    std::printf("ir_line_threshold: %d\n", (floor + tape_lo) / 2);
  }
  if (tape_hi >= air) {
    std::printf("Tape and lifted overlap; keep ir_void_threshold near %d and avoid tape"
      " boundaries.\n", air - 20);
  } else {
    std::printf("ir_void_threshold: %d\n", (tape_hi + air) / 2);
  }
}

void cmdSonar(Link & link)
{
  link.send(proto::sonarSweep(0, 60, 15));
  std::printf("sweeping +-60 deg; Ctrl-C to stop\n");
  while (true) {
    link.send(proto::motorCommand(0, 0));
    for (const auto & m : link.poll(0.05)) {
      const auto * s = std::get_if<proto::SonarReading>(&m);
      if (!s) {continue;}
      const int deg = static_cast<int>(std::lround(s->angle_rad * 57.2958));
      char r[24] = "no echo";
      if (s->range_m) {std::snprintf(r, sizeof(r), "%.3f m", *s->range_m);}
      const std::string bar(static_cast<size_t>(s->range_m.value_or(0.0) * 20), '#');
      std::printf("%+4d deg  %9s  %s\n", deg, r, bar.c_str());
    }
    std::fflush(stdout);
  }
}

void cmdSend(Link & link, const std::string & body)
{
  link.send(proto::frame(body));
  for (const auto & m : link.poll(0.5)) {
    if (!std::holds_alternative<proto::Telemetry>(m) &&
      !std::holds_alternative<proto::SonarReading>(m))
    {
      std::printf("%s\n", proto::describe(m).c_str());
    }
  }
}

}  // namespace

int main(int argc, char ** argv)
{
  std::string port = "/dev/elegoo", cmd, body;
  int baud = 115200, pwm = 150;
  try {
    for (int i = 1; i < argc; ++i) {
      const std::string a = argv[i];
      auto value = [&]() -> std::string {
          if (i + 1 >= argc) {throw std::invalid_argument(a + " needs a value");}
          return argv[++i];
        };
      if (a == "--ros-args") {break;}
      if (a == "-h" || a == "--help") {
        std::printf("%s", kUsage);
        return 0;
      } else if (a == "--port") {
        port = value();
      } else if (a == "--baud") {
        baud = std::stoi(value());
      } else if (a == "--pwm") {
        pwm = std::stoi(value());
      } else if (cmd.empty()) {
        cmd = a;
      } else if (cmd == "send" && body.empty()) {
        body = a;
      } else {
        throw std::invalid_argument("unexpected argument " + a);
      }
    }
    const std::set<std::string> commands = {"monitor", "wheels", "ir", "sonar", "send"};
    if (!commands.count(cmd)) {throw std::invalid_argument("missing or unknown command");}
    if (cmd == "send" && body.empty()) {throw std::invalid_argument("send needs a frame body");}
  } catch (const std::exception & e) {
    std::fprintf(stderr, "scout_hw: %s\n\n%s", e.what(), kUsage);
    return 2;
  }

  struct sigaction sa {};
  sa.sa_handler = onSignal;
  sigemptyset(&sa.sa_mask);
  sigaction(SIGINT, &sa, nullptr);  // no SA_RESTART: a blocked read returns
  sigaction(SIGTERM, &sa, nullptr);

  std::optional<Link> link;
  int code = 0;
  try {
    link.emplace(port, baud);
    if (cmd == "monitor") {
      cmdMonitor(*link);
    } else if (cmd == "wheels") {
      cmdWheels(*link, pwm);
    } else if (cmd == "ir") {
      cmdIr(*link);
    } else if (cmd == "sonar") {
      cmdSonar(*link);
    } else {
      cmdSend(*link, body);
    }
  } catch (const Aborted &) {
  } catch (const std::exception & e) {
    std::fprintf(stderr, "\n%s\n", e.what());
    code = 1;
  }
  if (link) {
    try {
      link->send(proto::motorCommand(0, 0));
    } catch (const std::exception &) {
    }
  }
  std::printf("\n");
  return code;
}
