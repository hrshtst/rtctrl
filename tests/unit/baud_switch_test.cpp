#include "bus/baud_switch.hpp"

#include <array>
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>
#include <chrono>
#include <map>
#include <memory>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "rtctrl/dxl/control_table.hpp"
#include "rtctrl/dxl/error.hpp"
#include "rtctrl/dxl/packet_io.hpp"

namespace bs = rtctrl::apps::baud_switch;
namespace dxl = rtctrl::dxl;
namespace reg = rtctrl::dxl::reg;
using Catch::Matchers::ContainsSubstring;

namespace {

constexpr int kRxTimeout = -3001;  // the SDK's COMM_RX_TIMEOUT
constexpr int k3M = 3000000;
constexpr int k4M = 4000000;
constexpr int k1M = 1000000;
const std::vector<std::uint8_t> kIds = {2, 3, 4, 5, 6, 7, 8, 9};

// The line speed a Baud Rate register value selects, for the fake (kept
// apart from the code under test).
int speedOfCode(std::uint8_t code) {
  switch (code) {
    case 3: return k1M;
    case 5: return k3M;
    case 6: return k4M;
    default: return 0;
  }
}

std::uint8_t codeOfSpeed(int speed) {
  switch (speed) {
    case k1M: return 3;
    case k3M: return 5;
    case k4M: return 6;
    default: return 0xFF;
  }
}

// One servo on a bus that models line speed: it hears and answers only a
// host opened at its present speed, and takes on a new speed as soon as
// its Baud Rate register is written.
struct Servo {
  int speed = k3M;
  std::array<std::uint8_t, 256> table{};
  bool replies_to_baud_write = false;  // default: the reply is lost
  // Faults: the Baud Rate write is not applied at all; or it is stored
  // but the line speed stays; or the servo ends at this speed instead.
  bool ignores_baud_write = false;
  bool keeps_speed_after_baud_write = false;
  int speed_after_baud_write = 0;
};

// Every write instruction the host sent, heard by its servo or not.
struct Sent {
  int baud;
  std::uint8_t id;
  std::uint16_t addr;
  std::vector<std::uint8_t> data;
};

class SpeedBus;

class SpeedLink : public dxl::PacketIO {
 public:
  SpeedLink(SpeedBus& bus, int baud);
  ~SpeedLink() override;

  dxl::IoResult ping(std::uint8_t id, std::uint16_t* model) override {
    Servo* s = hearing(id);
    if (s == nullptr) return {kRxTimeout, dxl::kErrNone};
    if (model != nullptr) {
      *model = static_cast<std::uint16_t>(s->table[0] | (s->table[1] << 8));
    }
    return {};
  }
  dxl::IoResult read(std::uint8_t id, std::uint16_t addr, std::uint8_t* data,
                     std::uint16_t len) override {
    Servo* s = hearing(id);
    if (s == nullptr) return {kRxTimeout, dxl::kErrNone};
    for (std::uint16_t i = 0; i < len; ++i) data[i] = s->table[addr + i];
    return {};
  }
  dxl::IoResult write(std::uint8_t id, std::uint16_t addr,
                      const std::uint8_t* data, std::uint16_t len) override;
  dxl::IoResult syncRead(std::uint16_t, std::uint16_t,
                         const std::vector<std::uint8_t>&,
                         std::vector<std::uint8_t>&) override;
  dxl::IoResult syncWrite(std::uint16_t, std::uint16_t,
                          const std::vector<std::uint8_t>&,
                          const std::vector<std::uint8_t>&) override;

 private:
  Servo* hearing(std::uint8_t id);

  SpeedBus& bus_;
  int baud_;
};

class SpeedBus {
 public:
  Servo& add(std::uint8_t id, int speed, std::uint8_t baud_code,
             std::uint8_t torque = 0) {
    Servo& s = servos[id];
    s.speed = speed;
    s.table[reg::kModelNumber.addr] = dxl::kModelXm430W350 & 0xFF;
    s.table[reg::kModelNumber.addr + 1] = dxl::kModelXm430W350 >> 8;
    s.table[reg::kId.addr] = id;
    s.table[reg::kBaudRate.addr] = baud_code;
    s.table[reg::kTorqueEnable.addr] = torque;
    return s;
  }
  // All eight servos at one speed, their registers consistent with it.
  void addAll(int speed) {
    for (const auto id : kIds) add(id, speed, codeOfSpeed(speed));
  }

  bs::OpenBus opener() {
    return [this](int baud) -> std::unique_ptr<dxl::PacketIO> {
      opens.push_back(baud);
      return std::make_unique<SpeedLink>(*this, baud);
    };
  }

  std::map<std::uint8_t, Servo> servos;
  std::set<std::uint8_t> addressed;  // ids any instruction was sent to
  std::vector<Sent> writes;
  std::vector<int> opens;  // speeds opened, in order
  int grouped = 0;         // grouped instructions sent
  int live = 0;            // links open now
  int max_live = 0;
};

SpeedLink::SpeedLink(SpeedBus& bus, int baud) : bus_(bus), baud_(baud) {
  ++bus_.live;
  if (bus_.live > bus_.max_live) bus_.max_live = bus_.live;
}

SpeedLink::~SpeedLink() { --bus_.live; }

Servo* SpeedLink::hearing(std::uint8_t id) {
  bus_.addressed.insert(id);
  const auto it = bus_.servos.find(id);
  if (it == bus_.servos.end() || it->second.speed != baud_) return nullptr;
  return &it->second;
}

dxl::IoResult SpeedLink::write(std::uint8_t id, std::uint16_t addr,
                               const std::uint8_t* data, std::uint16_t len) {
  bus_.writes.push_back({baud_, id, addr, {data, data + len}});
  Servo* s = hearing(id);
  if (s == nullptr) return {kRxTimeout, dxl::kErrNone};
  if (s->table[reg::kTorqueEnable.addr] != 0 && dxl::isEepromAddr(addr)) {
    return {0, dxl::kErrAccess};
  }
  const bool baud_write = addr == reg::kBaudRate.addr;
  if (baud_write && s->ignores_baud_write) return {kRxTimeout, dxl::kErrNone};
  for (std::uint16_t i = 0; i < len; ++i) s->table[addr + i] = data[i];
  if (baud_write && !s->keeps_speed_after_baud_write) {
    s->speed = s->speed_after_baud_write != 0 ? s->speed_after_baud_write
                                              : speedOfCode(data[0]);
    if (!s->replies_to_baud_write) return {kRxTimeout, dxl::kErrNone};
  }
  return {};
}

dxl::IoResult SpeedLink::syncRead(std::uint16_t, std::uint16_t,
                                  const std::vector<std::uint8_t>&,
                                  std::vector<std::uint8_t>&) {
  ++bus_.grouped;
  return {dxl::kCommNotAvailable, dxl::kErrNone};
}

dxl::IoResult SpeedLink::syncWrite(std::uint16_t, std::uint16_t,
                                   const std::vector<std::uint8_t>&,
                                   const std::vector<std::uint8_t>&) {
  ++bus_.grouped;
  return {dxl::kCommNotAvailable, dxl::kErrNone};
}

struct Harness {
  explicit Harness(int from, int to, bool answer_yes = true)
      : yes(answer_yes) {
    request.from = from;
    request.to = to;
    request.ids = kIds;
    request.settle = std::chrono::milliseconds(0);
  }

  bs::Result run() {
    return bs::run(request, bus.opener(), out, [this] {
      ++confirmations;
      return yes;
    });
  }

  std::string report() const { return out.str(); }
  void clearReport() { out.str(""); }

  // Every write the host sent was a one-byte Baud Rate write of `code`.
  bool onlyBaudWrites(std::uint8_t code) const {
    for (const Sent& w : bus.writes) {
      if (w.addr != reg::kBaudRate.addr || w.data.size() != 1 ||
          w.data[0] != code) {
        return false;
      }
    }
    return bus.grouped == 0;
  }

  std::vector<std::uint8_t> writtenIds() const {
    std::vector<std::uint8_t> ids;
    for (const Sent& w : bus.writes) ids.push_back(w.id);
    return ids;
  }

  SpeedBus bus;
  bs::Request request;
  std::ostringstream out;
  bool yes;
  int confirmations = 0;
};

}  // namespace

TEST_CASE("baud switch: speeds must differ, be X-series values and open",
          "[baud_switch]") {
  CHECK(bs::checkSpeeds(k3M, k4M).empty());
  CHECK(bs::checkSpeeds(k4M, k3M).empty());
  CHECK_FALSE(bs::checkSpeeds(k3M, k3M).empty());
  CHECK_FALSE(bs::checkSpeeds(k3M, 19200).empty());    // no register value
  CHECK_FALSE(bs::checkSpeeds(4500000, k3M).empty());  // dxl::Port refuses
  CHECK_FALSE(bs::checkSpeeds(k3M, 9600).empty());     // dxl::Port refuses
  CHECK(bs::baudForRegister(5) == k3M);
  CHECK(bs::baudForRegister(6) == k4M);
  CHECK_FALSE(bs::baudForRegister(9).has_value());

  Harness h(k3M, k3M);
  h.bus.addAll(k3M);
  const bs::Result r = h.run();
  CHECK(r.outcome == bs::Outcome::kRefused);
  CHECK(h.bus.opens.empty());
  CHECK(h.bus.writes.empty());
}

TEST_CASE("baud switch: all eight at the source speed switch and verify",
          "[baud_switch]") {
  Harness h(k3M, k4M);
  h.bus.addAll(k3M);
  const bs::Result r = h.run();

  CHECK(r.outcome == bs::Outcome::kSwitched);
  CHECK(r.ok());
  CHECK(r.unverified.empty());
  CHECK(r.written == kIds);
  CHECK(h.writtenIds() == kIds);  // once each, in config order
  CHECK(h.onlyBaudWrites(6));
  for (const Sent& w : h.bus.writes) CHECK(w.baud == k3M);
  for (const auto& [id, s] : h.bus.servos) {
    CHECK(s.speed == k4M);
    CHECK(s.table[reg::kTorqueEnable.addr] == 0);
  }
  CHECK(h.confirmations == 1);
  // Probe at the target, check at the source, verify at the target; one
  // bus open at a time.
  CHECK(h.bus.opens == std::vector<int>{k4M, k3M, k4M});
  CHECK(h.bus.max_live == 1);
  CHECK(h.bus.live == 0);
  CHECK_THAT(h.report(), ContainsSubstring("all 8 servo(s) verified"));
}

TEST_CASE("baud switch: a status reply that survives the switch is fine too",
          "[baud_switch]") {
  Harness h(k3M, k4M);
  h.bus.addAll(k3M);
  for (auto& [id, s] : h.bus.servos) s.replies_to_baud_write = true;
  const bs::Result r = h.run();
  CHECK(r.outcome == bs::Outcome::kSwitched);
  CHECK(h.writtenIds() == kIds);
}

TEST_CASE("baud switch: resume writes only the servos still at the source",
          "[baud_switch]") {
  Harness h(k3M, k4M);
  for (const auto id : kIds) {
    const bool done = id <= 4;  // a previous run switched 2, 3 and 4
    h.bus.add(id, done ? k4M : k3M, done ? 6 : 5);
  }
  const bs::Result r = h.run();

  CHECK(r.outcome == bs::Outcome::kSwitched);
  const std::vector<std::uint8_t> rest = {5, 6, 7, 8, 9};
  CHECK(r.written == rest);
  CHECK(h.writtenIds() == rest);
  CHECK(h.onlyBaudWrites(6));
  for (const auto& [id, s] : h.bus.servos) CHECK(s.speed == k4M);
  CHECK(h.confirmations == 1);
  CHECK_THAT(h.report(), ContainsSubstring("id   2  already at 4000000"));
  CHECK_THAT(h.report(), ContainsSubstring("id   5  will switch"));
}

TEST_CASE("baud switch: all already at the target: no writes, no question",
          "[baud_switch]") {
  Harness h(k3M, k4M);
  h.bus.addAll(k4M);
  const bs::Result r = h.run();

  CHECK(r.outcome == bs::Outcome::kAlreadyAtTarget);
  CHECK(r.ok());
  CHECK(h.bus.writes.empty());
  CHECK(h.confirmations == 0);
  CHECK(h.bus.opens == std::vector<int>{k4M});
  CHECK_THAT(h.report(), ContainsSubstring("nothing to switch"));
}

TEST_CASE("baud switch: a servo at neither speed refuses with zero writes",
          "[baud_switch]") {
  Harness h(k3M, k4M);
  h.bus.addAll(k3M);
  h.bus.add(6, k1M, 3);  // left at 1 Mbps
  const bs::Result r = h.run();

  CHECK(r.outcome == bs::Outcome::kRefused);
  CHECK_FALSE(r.ok());
  CHECK(h.bus.writes.empty());
  CHECK(h.confirmations == 0);
  CHECK_THAT(h.report(), ContainsSubstring("id(s) 6 answer at neither"));
  CHECK_THAT(h.report(), ContainsSubstring("nothing was written"));

  SECTION("a missing servo is listed the same way") {
    Harness g(k3M, k4M);
    g.bus.addAll(k3M);
    g.bus.servos.erase(9);
    g.bus.servos.erase(3);
    CHECK(g.run().outcome == bs::Outcome::kRefused);
    CHECK(g.bus.writes.empty());
    CHECK_THAT(g.report(), ContainsSubstring("id(s) 3, 9 answer at neither"));
  }
}

TEST_CASE("baud switch: one servo with torque on refuses, writing nothing",
          "[baud_switch]") {
  SECTION("at the source speed") {
    Harness h(k3M, k4M);
    h.bus.addAll(k3M);
    h.bus.servos[8].table[reg::kTorqueEnable.addr] = 1;
    const bs::Result r = h.run();
    CHECK(r.outcome == bs::Outcome::kRefused);
    CHECK(h.bus.writes.empty());
    CHECK(h.confirmations == 0);
    CHECK_THAT(h.report(), ContainsSubstring("id   8"));
    CHECK_THAT(h.report(), ContainsSubstring("torque ON"));
  }
  SECTION("already at the target speed") {
    Harness h(k3M, k4M);
    for (const auto id : kIds) {
      h.bus.add(id, id == 2 ? k4M : k3M, id == 2 ? 6 : 5, id == 2 ? 1 : 0);
    }
    const bs::Result r = h.run();
    CHECK(r.outcome == bs::Outcome::kRefused);
    CHECK(h.bus.writes.empty());
    CHECK(h.confirmations == 0);
    CHECK_THAT(h.report(), ContainsSubstring("torque ON"));
  }
}

TEST_CASE("baud switch: a register inconsistent with the speed refuses",
          "[baud_switch]") {
  SECTION("answers at the target, register says the source (the emulator)") {
    Harness h(k3M, k4M);
    h.bus.addAll(k3M);
    h.bus.add(4, k4M, 5);
    const bs::Result r = h.run();
    CHECK(r.outcome == bs::Outcome::kRefused);
    CHECK(h.bus.writes.empty());
    CHECK(h.bus.opens == std::vector<int>{k4M});
    CHECK_THAT(h.report(), ContainsSubstring("id   4"));
    CHECK_THAT(h.report(), ContainsSubstring("inconsistent"));
  }
  SECTION("answers at the source, register says the target") {
    Harness h(k3M, k4M);
    h.bus.addAll(k3M);
    h.bus.add(7, k3M, 6);
    const bs::Result r = h.run();
    CHECK(r.outcome == bs::Outcome::kRefused);
    CHECK(h.bus.writes.empty());
    CHECK_THAT(h.report(), ContainsSubstring("id   7"));
    CHECK_THAT(h.report(), ContainsSubstring("inconsistent"));
  }
}

TEST_CASE("baud switch: a declined confirmation writes nothing",
          "[baud_switch]") {
  Harness h(k3M, k4M, /*answer_yes=*/false);
  h.bus.addAll(k3M);
  const bs::Result r = h.run();

  CHECK(r.outcome == bs::Outcome::kDeclined);
  CHECK_FALSE(r.ok());
  CHECK(h.confirmations == 1);
  CHECK(h.bus.writes.empty());
  for (const auto& [id, s] : h.bus.servos) CHECK(s.speed == k3M);
  CHECK_THAT(h.report(), ContainsSubstring("nothing was written"));
}

TEST_CASE("baud switch: a servo that ignores the write fails and is named",
          "[baud_switch]") {
  Harness h(k3M, k4M);
  h.bus.addAll(k3M);
  h.bus.servos[5].ignores_baud_write = true;
  const bs::Result r = h.run();

  CHECK(r.outcome == bs::Outcome::kUnverified);
  CHECK_FALSE(r.ok());
  CHECK(r.written == kIds);
  CHECK(r.unverified == std::vector<std::uint8_t>{5});
  CHECK(h.writtenIds() == kIds);  // one write each, no retry
  CHECK(h.onlyBaudWrites(6));
  // Verification at the target, then the probe again at the source.
  CHECK(h.bus.opens == std::vector<int>{k4M, k3M, k4M, k3M});
  CHECK(h.bus.max_live == 1);
  CHECK(h.bus.live == 0);
  const std::string report = h.report();
  CHECK_THAT(report, ContainsSubstring("1 servo(s) NOT verified"));
  CHECK_THAT(report, ContainsSubstring("id   5  no answer"));
  CHECK_THAT(report,
             ContainsSubstring("id   5  still answers at 3000000 baud only"));
  CHECK_THAT(report, ContainsSubstring("Re-running the same command is safe"));

  SECTION("re-running the same command finishes the switch") {
    h.bus.servos[5].ignores_baud_write = false;
    h.bus.writes.clear();
    const bs::Result again = h.run();
    CHECK(again.outcome == bs::Outcome::kSwitched);
    CHECK(h.writtenIds() == std::vector<std::uint8_t>{5});
    CHECK(h.onlyBaudWrites(6));
    for (const auto& [id, s] : h.bus.servos) CHECK(s.speed == k4M);
  }
}

TEST_CASE("baud switch: a register stored without the speed change",
          "[baud_switch]") {
  Harness h(k3M, k4M);
  h.bus.addAll(k3M);
  h.bus.servos[7].keeps_speed_after_baud_write = true;
  const bs::Result r = h.run();
  CHECK(r.outcome == bs::Outcome::kUnverified);
  CHECK(r.unverified == std::vector<std::uint8_t>{7});
  CHECK_THAT(h.report(),
             ContainsSubstring("id   7  still answers at 3000000 baud only "
                               "(Baud Rate register at 3000000 baud: 6"));

  SECTION("the re-run refuses that state, writing nothing") {
    h.bus.writes.clear();
    CHECK(h.run().outcome == bs::Outcome::kRefused);
    CHECK(h.bus.writes.empty());
  }
}

TEST_CASE("baud switch: a servo answering at neither speed after the write",
          "[baud_switch]") {
  Harness h(k3M, k4M);
  h.bus.addAll(k3M);
  h.bus.servos[3].speed_after_baud_write = k1M;
  const bs::Result r = h.run();
  CHECK(r.outcome == bs::Outcome::kUnverified);
  CHECK(r.unverified == std::vector<std::uint8_t>{3});
  CHECK_THAT(h.report(),
             ContainsSubstring("id   3  answers at neither 4000000 baud nor "
                               "3000000 baud"));
}

TEST_CASE("baud switch: re-running a finished switch is a no-op",
          "[baud_switch]") {
  Harness h(k3M, k4M);
  h.bus.addAll(k3M);
  REQUIRE(h.run().outcome == bs::Outcome::kSwitched);
  h.bus.writes.clear();
  const int asked = h.confirmations;
  CHECK(h.run().outcome == bs::Outcome::kAlreadyAtTarget);
  CHECK(h.bus.writes.empty());
  CHECK(h.confirmations == asked);
}

TEST_CASE("baud switch: the reverse direction, 4 Mbps to 3 Mbps",
          "[baud_switch]") {
  SECTION("all switch") {
    Harness h(k4M, k3M);
    h.bus.addAll(k4M);
    const bs::Result r = h.run();
    CHECK(r.outcome == bs::Outcome::kSwitched);
    CHECK(h.writtenIds() == kIds);
    CHECK(h.onlyBaudWrites(5));
    for (const Sent& w : h.bus.writes) CHECK(w.baud == k4M);
    for (const auto& [id, s] : h.bus.servos) CHECK(s.speed == k3M);
    CHECK(h.bus.opens == std::vector<int>{k3M, k4M, k3M});
  }
  SECTION("resume") {
    Harness h(k4M, k3M);
    for (const auto id : kIds) {
      h.bus.add(id, id == 9 ? k3M : k4M, id == 9 ? 5 : 6);
    }
    const bs::Result r = h.run();
    CHECK(r.outcome == bs::Outcome::kSwitched);
    CHECK(h.writtenIds() == std::vector<std::uint8_t>{2, 3, 4, 5, 6, 7, 8});
    CHECK(h.onlyBaudWrites(5));
  }
  SECTION("a servo that ignores the write") {
    Harness h(k4M, k3M);
    h.bus.addAll(k4M);
    h.bus.servos[2].ignores_baud_write = true;
    const bs::Result r = h.run();
    CHECK(r.outcome == bs::Outcome::kUnverified);
    CHECK(r.unverified == std::vector<std::uint8_t>{2});
    CHECK_THAT(h.report(),
               ContainsSubstring("id   2  still answers at 4000000 baud only"));
  }
}

TEST_CASE("baud switch: a bus that will not open refuses or reports",
          "[baud_switch]") {
  SECTION("before any write: refused") {
    Harness h(k3M, k4M);
    h.bus.addAll(k3M);
    const bs::Result r = bs::run(
        h.request,
        [](int) -> std::unique_ptr<dxl::PacketIO> {
          throw std::runtime_error("Port: cannot open /dev/null-test");
        },
        h.out, [] { return true; });
    CHECK(r.outcome == bs::Outcome::kRefused);
    CHECK(h.bus.writes.empty());
    CHECK_THAT(h.report(), ContainsSubstring("cannot open the bus"));
  }
  SECTION("for verification: every servo unverified") {
    Harness h(k3M, k4M);
    h.bus.addAll(k3M);
    const bs::OpenBus opener = h.bus.opener();
    const bs::Result r = bs::run(
        h.request,
        [&](int baud) -> std::unique_ptr<dxl::PacketIO> {
          if (!h.bus.writes.empty() && baud == k4M) return nullptr;
          return opener(baud);
        },
        h.out, [] { return true; });
    CHECK(r.outcome == bs::Outcome::kUnverified);
    CHECK(r.unverified == kIds);
    CHECK_THAT(h.report(), ContainsSubstring("to verify"));
  }
}

TEST_CASE("baud switch: a subset of one, then the rest", "[baud_switch]") {
  Harness h(k3M, k4M);
  h.bus.addAll(k3M);
  h.request.selected = {5};
  const bs::Result r = h.run();

  CHECK(r.outcome == bs::Outcome::kSwitched);
  CHECK(r.written == std::vector<std::uint8_t>{5});
  CHECK(h.writtenIds() == std::vector<std::uint8_t>{5});
  CHECK(h.onlyBaudWrites(6));
  CHECK(h.bus.addressed == std::set<std::uint8_t>{5});  // others untouched
  CHECK(h.bus.opens == std::vector<int>{k4M, k3M, k4M});
  for (const auto& [id, s] : h.bus.servos) {
    CHECK(s.speed == (id == 5 ? k4M : k3M));
    CHECK(s.table[reg::kBaudRate.addr] == (id == 5 ? 6 : 5));
  }
  CHECK_THAT(h.report(), ContainsSubstring("switching 1 of 8 servo(s)"));
  CHECK_THAT(h.report(),
             ContainsSubstring("selected: ids 5; ids 2, 3, 4, 6, 7, 8, 9 are "
                               "left as they are"));
  CHECK_THAT(h.report(),
             ContainsSubstring("reminder: the bus now runs at mixed speeds"));

  SECTION("a run over all ids resumes and switches the remaining seven") {
    h.bus.writes.clear();
    h.bus.opens.clear();
    h.clearReport();
    h.request.selected.clear();
    const bs::Result all = h.run();
    CHECK(all.outcome == bs::Outcome::kSwitched);
    const std::vector<std::uint8_t> rest = {2, 3, 4, 6, 7, 8, 9};
    CHECK(all.written == rest);
    CHECK(h.writtenIds() == rest);
    CHECK(h.onlyBaudWrites(6));
    for (const auto& [id, s] : h.bus.servos) CHECK(s.speed == k4M);
    CHECK_THAT(h.report(), ContainsSubstring("id   5  already at 4000000"));
    CHECK(h.report().find("reminder") == std::string::npos);
  }
}

TEST_CASE("baud switch: unselected servos may be in any state",
          "[baud_switch]") {
  Harness h(k3M, k4M);
  h.bus.addAll(k3M);
  h.bus.add(2, k1M, 3, /*torque=*/1);  // would refuse a full run
  h.bus.servos.erase(8);
  h.request.selected = {9, 4};  // switched in config order
  const bs::Result r = h.run();
  CHECK(r.outcome == bs::Outcome::kSwitched);
  CHECK(h.writtenIds() == std::vector<std::uint8_t>{4, 9});
  CHECK(h.bus.addressed == std::set<std::uint8_t>{4, 9});

  SECTION("a subset already at the target: nothing written, reminder kept") {
    h.bus.writes.clear();
    h.clearReport();
    const int asked = h.confirmations;
    CHECK(h.run().outcome == bs::Outcome::kAlreadyAtTarget);
    CHECK(h.bus.writes.empty());
    CHECK(h.confirmations == asked);
    CHECK_THAT(h.report(), ContainsSubstring("every selected servo already"));
    CHECK_THAT(h.report(), ContainsSubstring("reminder: the bus now runs"));
  }
}

TEST_CASE("baud switch: ids outside the config or repeated refuse unopened",
          "[baud_switch]") {
  std::vector<std::uint8_t> targets;
  CHECK(bs::selectServos(kIds, {}, &targets).empty());
  CHECK(targets == kIds);
  CHECK(bs::selectServos(kIds, {8, 3}, &targets).empty());
  CHECK(targets == std::vector<std::uint8_t>{3, 8});
  CHECK_THAT(bs::selectServos(kIds, {12}, &targets),
             ContainsSubstring("id 12 is not a joint of the config"));
  CHECK_THAT(bs::selectServos(kIds, {5, 5}, &targets),
             ContainsSubstring("id 5 is given twice"));
  CHECK_THAT(bs::selectServos(kIds, {1}, &targets),
             ContainsSubstring("id 1 is not a joint"));

  for (const std::vector<std::uint8_t>& bad :
       {std::vector<std::uint8_t>{12}, std::vector<std::uint8_t>{5, 5},
        std::vector<std::uint8_t>{3, 12}}) {
    Harness h(k3M, k4M);
    h.bus.addAll(k3M);
    h.request.selected = bad;
    const bs::Result r = h.run();
    CHECK(r.outcome == bs::Outcome::kRefused);
    CHECK(h.bus.opens.empty());
    CHECK(h.bus.writes.empty());
    CHECK(h.bus.addressed.empty());
    CHECK(h.confirmations == 0);
  }
}

TEST_CASE("baud switch: an unreachable selected servo refuses, writing nothing",
          "[baud_switch]") {
  Harness h(k3M, k4M);
  h.bus.addAll(k3M);  // the unselected servos would all answer
  h.bus.add(5, k1M, 3);
  h.request.selected = {5};
  const bs::Result r = h.run();
  CHECK(r.outcome == bs::Outcome::kRefused);
  CHECK(h.bus.writes.empty());
  CHECK(h.confirmations == 0);
  CHECK(h.bus.addressed == std::set<std::uint8_t>{5});
  CHECK_THAT(h.report(), ContainsSubstring("id(s) 5 answer at neither"));
  CHECK_THAT(h.report(), ContainsSubstring("nothing was written"));
}
