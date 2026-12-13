// arm::TorqueScale and the start checks (rtctrl/arm/current_start.hpp):
// the torque scale a program states against the one its config carries.
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <limits>
#include <vector>

#include "rtctrl/arm/current_start.hpp"

using Catch::Approx;
namespace arm = rtctrl::arm;
namespace hw = rtctrl::hw;

TEST_CASE("the vendor expectation accepts the vendor config and nothing "
          "else",
          "[current_start][safety]") {
  auto config = hw::Config::load("config/crane_x7_vendor_scale.toml");
  CHECK_FALSE(arm::torqueScaleMismatch(config, arm::TorqueScale::vendor()));

  // the repository's default config: 1.0 on every joint
  const auto plain = hw::Config::load("config/crane_x7.toml");
  const auto refused =
      arm::torqueScaleMismatch(plain, arm::TorqueScale::vendor());
  REQUIRE(refused);
  CHECK(refused->joint == 0);
  CHECK(refused->expected == Approx(arm::kVendorTorqueScaleXm430));
  CHECK(refused->actual == Approx(1.0));

  // one joint a little off
  config.joints[1].command_torque_scale = 0.669167 + 2e-6;
  const auto off = arm::torqueScaleMismatch(config, arm::TorqueScale::vendor());
  REQUIRE(off);
  CHECK(off->joint == 1);
  CHECK(off->expected == Approx(arm::kVendorTorqueScaleXm540));
}

TEST_CASE("a program can state a torque scale of its own, joint by joint",
          "[current_start][safety]") {
  auto config = hw::Config::load("config/crane_x7_vendor_scale.toml");
  std::vector<double> own;
  for (auto& joint : config.joints) {
    joint.command_torque_scale = 0.75;
    own.push_back(0.75);
  }
  own[5] = 0.9;
  config.joints[5].command_torque_scale = 0.9;
  // the vendor expectation refuses it; the program's own accepts it
  CHECK(arm::torqueScaleMismatch(config, arm::TorqueScale::vendor()));
  CHECK_FALSE(arm::torqueScaleMismatch(config, arm::TorqueScale::given(own)));

  // the config then has to carry exactly what was stated
  config.joints[5].command_torque_scale = 0.8;
  const auto mismatch =
      arm::torqueScaleMismatch(config, arm::TorqueScale::given(own));
  REQUIRE(mismatch);
  CHECK(mismatch->joint == 5);
  CHECK(mismatch->expected == Approx(0.9));
  CHECK(mismatch->actual == Approx(0.8));

  // a wider tolerance, when the program sets one
  CHECK_FALSE(arm::torqueScaleMismatch(
      config, arm::TorqueScale::given(own).setTolerance(0.11)));
}

TEST_CASE("a stated scale of the wrong length, or a bad tolerance, "
          "mismatches",
          "[current_start][safety]") {
  const auto config = hw::Config::load("config/crane_x7_vendor_scale.toml");
  const auto shorter = arm::torqueScaleMismatch(
      config, arm::TorqueScale::given({0.810455, 0.669167}));
  REQUIRE(shorter);
  CHECK(shorter->joint == config.joints.size());
  CHECK(std::isnan(shorter->expected));

  CHECK(arm::torqueScaleMismatch(
      config, arm::TorqueScale::vendor().setTolerance(-1.0)));
  CHECK(arm::torqueScaleMismatch(
      config, arm::TorqueScale::vendor().setTolerance(
                  std::numeric_limits<double>::quiet_NaN())));
}

TEST_CASE("a scale that is not a number never matches",
          "[current_start][safety]") {
  auto config = hw::Config::load("config/crane_x7_vendor_scale.toml");
  config.joints[2].command_torque_scale =
      std::numeric_limits<double>::quiet_NaN();
  const auto mismatch =
      arm::torqueScaleMismatch(config, arm::TorqueScale::vendor());
  REQUIRE(mismatch);
  CHECK(mismatch->joint == 2);
}

TEST_CASE("fromConfig accepts what the config carries",
          "[current_start][safety]") {
  const auto plain = hw::Config::load("config/crane_x7.toml");
  CHECK_FALSE(
      arm::torqueScaleMismatch(plain, arm::TorqueScale::fromConfig()));
  CHECK(arm::TorqueScale::fromConfig().kind() ==
        arm::TorqueScale::Kind::kFromConfig);
}

TEST_CASE("the start-limit buffer is the caller's", "[current_start][safety]") {
  std::vector<rtctrl::dxl::Feedback> feedback(rtctrl::model::kCanonicalDof);
  std::vector<double> lower(rtctrl::model::kCanonicalDof, -1.0);
  std::vector<double> upper(rtctrl::model::kCanonicalDof, 1.0);
  feedback[3].position = 0.97;
  // inside the default 0.05 rad buffer, outside a 0.02 rad one
  CHECK(arm::startLimitViolation(feedback, lower, upper));
  CHECK_FALSE(arm::startLimitViolation(feedback, lower, upper, 0.02));
  CHECK_FALSE(arm::startLimitViolation(feedback, lower, upper, 0.0));
  // a buffer that is negative or not a number refuses
  CHECK(arm::startLimitViolation(feedback, lower, upper, -0.01));
  CHECK(arm::startLimitViolation(
      feedback, lower, upper, std::numeric_limits<double>::quiet_NaN()));
}
