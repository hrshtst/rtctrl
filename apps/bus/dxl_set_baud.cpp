// dxl_set_baud: switch every servo of the config from one line speed to
// another by writing its Baud Rate register (EEPROM address 8), with
// checks before the first write and verification after (sequence and
// re-run safety: bus/baud_switch.hpp).
//
// Usage:
//   dxl_set_baud [--config F] [--port P] --from <baud> --to <baud> [--yes]
//                [id ...]
//
// The servo ids are the config's joints, in config order. Trailing ids
// select a subset (to trial one servo before the rest): each must be a
// joint id of the config, given once; only they are probed, checked,
// written and verified, and the others are left at whatever speed they
// run. The port is the config's unless --port is given. Without --yes the
// plan is printed and the operator must type yes on stdin; any other
// answer, or end of input, writes nothing. The tool writes only the Baud
// Rate register and never writes Torque Enable: every servo must already
// be torque-off.
//
// Exit status: 0 every servo is at --to (switched and verified, or
// already there); 1 refused, declined, or not every servo verified (the
// last lines say which); 2 a usage or config error, before bus contact.

#include <chrono>
#include <cstdint>
#include <cstdio>
#include <exception>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

#include "bus/baud_switch.hpp"
#include "common/x7_common.hpp"
#include "rtctrl/dxl/port.hpp"
#include "rtctrl/hw/config.hpp"

namespace dxl = rtctrl::dxl;
namespace hw = rtctrl::hw;
namespace bs = rtctrl::apps::baud_switch;

namespace {

void usage() {
  std::fprintf(stderr,
               "usage: dxl_set_baud [--config F] [--port P] --from <baud> "
               "--to <baud> [--yes] [id ...]\n");
}

bool parseBaud(const char* flag, const char* text, int* out) {
  long value = 0;
  if (!x7::parseStrictLong(text, &value) || value <= 0 ||
      value > 100000000) {
    std::fprintf(stderr, "%s: invalid baud rate '%s'\n", flag, text);
    return false;
  }
  *out = static_cast<int>(value);
  return true;
}

bool parseId(const char* text, std::uint8_t* out) {
  long value = 0;
  if (!x7::parseStrictLong(text, &value) || value < 0 || value > 252) {
    std::fprintf(stderr, "invalid servo id '%s' (expected 0..252)\n", text);
    return false;
  }
  *out = static_cast<std::uint8_t>(value);
  return true;
}

}  // namespace

int main(int argc, char* argv[]) {
  const x7::Cli cli = x7::parseCli(argc, argv);
  if (!cli.ok) return 2;
  int from = 0;
  int to = 0;
  bool yes = false;
  std::vector<std::uint8_t> selected;  // trailing ids
  for (std::size_t i = 0; i < cli.rest.size(); ++i) {
    const std::string flag = cli.rest[i];
    const bool is_flag = !flag.empty() && flag[0] == '-';
    if (!is_flag) {
      std::uint8_t id = 0;
      if (!parseId(cli.rest[i], &id)) return 2;
      selected.push_back(id);
    } else if (!selected.empty()) {
      std::fprintf(stderr, "'%s' after the servo ids: flags come first\n",
                   flag.c_str());
      usage();
      return 2;
    } else if (flag == "--yes") {
      yes = true;
    } else if (flag == "--from" || flag == "--to") {
      if (i + 1 >= cli.rest.size()) {
        std::fprintf(stderr, "%s requires a value\n", flag.c_str());
        return 2;
      }
      if (!parseBaud(flag.c_str(), cli.rest[++i],
                     flag == "--from" ? &from : &to)) {
        return 2;
      }
    } else {
      std::fprintf(stderr, "unknown argument '%s'\n", flag.c_str());
      usage();
      return 2;
    }
  }
  if (from == 0 || to == 0) {
    usage();
    return 2;
  }
  if (const std::string why = bs::checkSpeeds(from, to); !why.empty()) {
    std::fprintf(stderr, "refused: %s\n", why.c_str());
    return 2;
  }

  hw::Config config;
  try {
    config = hw::Config::load(cli.config_path);
  } catch (const std::exception& e) {
    std::fprintf(stderr, "config: %s\n", e.what());
    return 2;
  }
  const std::string port_path =
      cli.port_override.empty() ? config.port : cli.port_override;

  bs::Request request;
  request.from = from;
  request.to = to;
  for (const hw::JointConfig& joint : config.joints) {
    request.ids.push_back(joint.id);
  }
  request.selected = selected;
  request.settle = std::chrono::milliseconds(200);
  std::vector<std::uint8_t> targets;
  if (const std::string why =
          bs::selectServos(request.ids, request.selected, &targets);
      !why.empty()) {
    std::fprintf(stderr, "%s (%s)\n", why.c_str(), cli.config_path.c_str());
    usage();
    return 2;
  }

  std::cout << "bus: " << port_path << ", " << request.ids.size()
            << " servo(s) from " << cli.config_path << "\n";
  const bs::OpenBus open_bus =
      [&port_path](int baud) -> std::unique_ptr<dxl::PacketIO> {
    return std::make_unique<dxl::Port>(port_path, baud);
  };
  const bs::Confirm confirm = [yes]() {
    if (yes) {
      std::cout << "--yes given: writing without asking\n";
      return true;
    }
    std::cout << "type yes to write the Baud Rate register of the servos "
                 "that will switch: "
              << std::flush;
    std::string line;
    if (!std::getline(std::cin, line)) return false;
    if (!line.empty() && line.back() == '\r') line.pop_back();
    return line == "yes";
  };

  const bs::Result result = bs::run(request, open_bus, std::cout, confirm);
  std::cout << std::flush;
  if (result.ok() && config.baudrate != to) {
    std::cout << "note: " << cli.config_path << " sets baudrate = "
              << config.baudrate << "; tools that read it open the bus at "
              << "that speed\n";
  }
  return result.ok() ? 0 : 1;
}
