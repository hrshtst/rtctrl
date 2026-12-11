// arm::CycleLog (rtctrl/arm/cycle_log.hpp): the header and one row per
// cycle, with the program's own columns, through util::AsyncWriter.
#include <catch2/catch_test_macros.hpp>

#include <stdlib.h>
#include <unistd.h>

#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "rtctrl/arm/cycle_log.hpp"
#include "rtctrl/util/async_writer.hpp"

namespace arm = rtctrl::arm;
namespace util = rtctrl::util;

namespace {

std::vector<std::string> split(const std::string& line) {
  std::vector<std::string> out;
  std::stringstream in(line);
  std::string field;
  while (std::getline(in, field, ',')) out.push_back(field);
  return out;
}

// AsyncWriter creates its file itself, and never over an existing one: a
// directory of the test's own, and a file name inside it.
struct TempFile {
  TempFile() {
    char name[] = "/tmp/rtctrl-cycle-log-XXXXXX";
    REQUIRE(::mkdtemp(name) != nullptr);
    dir = name;
    path = dir + "/log.csv";
  }
  ~TempFile() {
    ::unlink(path.c_str());
    ::rmdir(dir.c_str());
  }
  std::string dir;
  std::string path;
};

}  // namespace

TEST_CASE("CycleLog writes its header and one row per cycle",
          "[cycle_log]") {
  const TempFile file;
  struct Veto : arm::CycleObserver {
    bool observe(double t, const arm::JointState&, const arm::CommandSnapshot&,
                 const arm::JointCommand&,
                 const arm::CommandReceipt&) override {
      return t < 0.0015;
    }
  } next;
  {
    util::AsyncWriter writer(file.path);
    arm::CycleLog log(
        writer, ",phase,q3_ref",
        [](util::AsyncWriter& w, double t, const arm::JointState&,
           const arm::JointCommand&) { w.appendf(",%d,%.3f", 7, 2.0 * t); },
        &next);
    arm::JointState state;
    arm::CommandSnapshot cmds;
    arm::JointCommand cmd;
    arm::CommandReceipt receipt;
    cmd.mode = arm::ControlMode::Current;
    for (int i = 0; i < rtctrl::model::kCanonicalDof; ++i) {
      state.q[i] = 0.1 * i;
      state.dq[i] = -0.01 * i;
      state.tau[i] = 0.5 + i;
      cmd.tau[i] = 1.0 + i;
    }
    state.t = 100.5;
    state.seq = 42;
    receipt.accepted = true;
    receipt.submitted_seq = 9;
    receipt.submission_time = 100.5004;
    // no command applied yet: the applied columns are zero
    CHECK(log.observe(0.001, state, cmds, cmd, receipt));
    cmds.applied.valid = true;
    cmds.applied.target_seq = 8;
    cmds.applied.latest_time = 100.4995;
    cmds.applied.applied[3] = -0.75;
    cmds.applied.flags[3] = rtctrl::arm::kCmdClamped;
    state.seq = 43;
    // the next observer's veto is the log's result
    CHECK_FALSE(log.observe(0.002, state, cmds, cmd, receipt));
    CHECK(log.rows() == 2);
    CHECK(log.dropped() == 0);
    CHECK(log.ok());
    REQUIRE(writer.close());
  }
  std::ifstream in(file.path);
  std::string header, row1, row2, rest;
  REQUIRE(std::getline(in, header));
  REQUIRE(std::getline(in, row1));
  REQUIRE(std::getline(in, row2));
  CHECK_FALSE(std::getline(in, rest));
  const auto names = split(header);
  const auto a = split(row1);
  const auto b = split(row2);
  // 9 timing columns, six groups of 8, the program's two
  REQUIRE(names.size() == 9 + 6 * 8 + 2);
  REQUIRE(a.size() == names.size());
  REQUIRE(b.size() == names.size());
  CHECK(names[0] == "t");
  CHECK(names[1] == "feedback_time");
  CHECK(names[2] == "feedback_seq");
  CHECK(names[9] == "q0");
  CHECK(names[17] == "dq0");
  CHECK(names[25] == "tau0");
  CHECK(names[33] == "cmd0");
  CHECK(names[41] == "applied0");
  CHECK(names[49] == "flags0");
  CHECK(names[56] == "flags7");
  CHECK(names[57] == "phase");
  CHECK(names[58] == "q3_ref");

  CHECK(a[0] == "0.001000");
  CHECK(a[1] == "100.500000");
  CHECK(a[2] == "42");
  CHECK(a[3] == "9");
  CHECK(a[5] == "1");
  CHECK(a[6] == "0");  // nothing applied yet
  CHECK(a[7] == "0");
  CHECK(a[9 + 3] == "0.300000");
  CHECK(a[17 + 3] == "-0.030000");
  CHECK(a[25 + 3] == "3.500000");
  CHECK(a[33 + 3] == "4.000000");
  CHECK(a[41 + 3] == "0.000000");
  CHECK(a[49 + 3] == "0");
  CHECK(a[57] == "7");
  CHECK(a[58] == "0.002");

  CHECK(b[2] == "43");
  CHECK(b[6] == "1");
  CHECK(b[7] == "8");
  CHECK(b[8] == "100.499500");
  CHECK(b[41 + 3] == "-0.750000");
  CHECK(b[49 + 3] == "1");
  CHECK(b[58] == "0.004");
}
