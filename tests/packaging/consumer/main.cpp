// A program outside the repository, built against the INSTALLED rtctrl
// package alone (tests/packaging/consumer_check.sh). It includes public
// headers, takes the 1 kHz loop's preset, loads the installed config and
// model, and computes one gravity torque vector. It opens no serial port.
#include <cmath>
#include <cstdio>
#include <cstring>
#include <exception>
#include <string>

#include "rtctrl/arm/current_session.hpp"
#include "rtctrl/arm/gravity_comp.hpp"
#include "rtctrl/arm/reply_paced_1khz.hpp"
#include "rtctrl/arm/types.hpp"
#include "rtctrl/hw/config.hpp"
#include "rtctrl/model/chain_model.hpp"
#include "rtctrl/model/joint_map.hpp"

#ifndef RTCTRL_DATA_DIR
#error "RTCTRL_DATA_DIR (the package's rtctrl_DATA_DIR) must be defined"
#endif

namespace {

int fail(const char* what) {
  std::fprintf(stderr, "consumer FAILED: %s\n", what);
  return 1;
}

}  // namespace

int main() {
  using namespace rtctrl;
  try {
    const std::string data = RTCTRL_DATA_DIR;

    const arm::ReplyPaced1kHz loop = arm::replyPaced1kHz();
    if (loop.session.control_cycle_s != 0.001) {
      return fail("replyPaced1kHz() is not the 1 kHz preset");
    }
    // Links the session code (and through it the DynamixelSDK library)
    // without constructing a session.
    if (std::strcmp(arm::describe(arm::CurrentSession::Refusal::kNone),
                    "none") != 0) {
      return fail("describe(Refusal::kNone)");
    }

    const hw::Config config =
        hw::Config::load(data + "/config/crane_x7_vendor_scale.toml");
    if (static_cast<int>(config.joints.size()) != model::kCanonicalDof) {
      return fail("the installed config has the wrong joint count");
    }

    model::ChainModel chain(data + "/models/crane_x7/crane_x7.ztk");
    const model::JointMap map(chain);
    arm::GravityComp gravity(chain, map);
    arm::JointState state;
    state.q[1] = 0.5;  // shoulder tilted forward [rad]
    arm::JointCommand cmd;
    gravity.update(state, cmd, 0.0);

    double largest = 0.0;
    for (int i = 0; i < model::kCanonicalDof; ++i) {
      if (!std::isfinite(cmd.tau[i])) return fail("a torque is not finite");
      largest = std::fmax(largest, std::fabs(cmd.tau[i]));
    }
    if (cmd.mode != arm::ControlMode::Current || largest < 0.1) {
      return fail("no gravity torque at a tilted shoulder");
    }
    std::printf("consumer OK\n");
    return 0;
  } catch (const std::exception& e) {
    return fail(e.what());
  }
}
