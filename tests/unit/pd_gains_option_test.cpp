#include <catch2/catch_test_macros.hpp>

#include <string>
#include <vector>

#include "gravity/pd_gains_option.hpp"
#include "rtctrl/arm/crane_x7_tuning.hpp"

namespace gravity = x7::gravity;
namespace arm_pd = rtctrl::arm::tuning::arm_pd;

namespace {

// parsePdGains on `joint` (named `name`); the reason in *why when refused.
bool parse(const std::string& list, int joint, const char* name, bool track,
           gravity::PdGains* out, std::string* why) {
  why->clear();
  return gravity::parsePdGains(list, joint, name, track, out, why);
}

// Accepted on the joint: the values in force.
gravity::PdGains accepted(const std::string& list, int joint, const char* name,
                          bool track) {
  gravity::PdGains g;
  std::string why;
  INFO(list << " on the " << name << (track ? " (track)" : ""));
  const bool ok = parse(list, joint, name, track, &g, &why);
  INFO(why);
  REQUIRE(ok);
  CHECK(why.empty());
  return g;
}

// Refused on the joint: the reason.
std::string refused(const std::string& list, int joint, const char* name,
                    bool track) {
  gravity::PdGains g;
  g.value[gravity::kGainKp] = -1.0;  // untouched when refused
  std::string why;
  INFO(list << " on the " << name << (track ? " (track)" : ""));
  REQUIRE_FALSE(parse(list, joint, name, track, &g, &why));
  CHECK(g.value[gravity::kGainKp] == -1.0);
  CHECK_FALSE(why.empty());
  return why;
}

}  // namespace

TEST_CASE("x7_pd --gains bounds hold every joint's candidate A figures",
          "[gravity][pd_gains]") {
  // The option's bounds are a gate around the table, never inside it: each
  // row of kJoints lies within its joint's bounds, effort at least the cap.
  for (int j = 0; j < arm_pd::kJointCount; ++j) {
    INFO("joint " << j);
    const arm_pd::Joint& row = arm_pd::kJoints[j];
    const arm_pd::GainLimits& lim = arm_pd::kGainLimits[j];
    CHECK(row.candidate_a.kp >= lim.kp_min);
    CHECK(row.candidate_a.kp <= lim.kp_max);
    CHECK(row.candidate_a.kd >= lim.kd_min);
    CHECK(row.candidate_a.kd <= lim.kd_max);
    CHECK(row.candidate_a_cap_nm >= lim.cap_min_nm);
    CHECK(row.candidate_a_cap_nm <= lim.cap_max_nm);
    CHECK(row.track_ff_friction_nm >= lim.ff_friction_min_nm);
    CHECK(row.track_ff_friction_nm <= lim.ff_friction_max_nm);
    CHECK(row.track_effort_limit_nm <= lim.effort_max_nm);
    CHECK(row.track_effort_limit_nm >= row.candidate_a_cap_nm);
    // the table has no load share: 0, within any joint's bounds
    const gravity::PdGains table = gravity::pdTableGains(j);
    CHECK(table.ffLoadLift() == 0.0);
    CHECK(table.ffLoadLower() == 0.0);
    CHECK(lim.ff_load_max >= 0.0);
  }
  // The four large joints share one set of bounds and the three small ones
  // another (the brief of 2026-12-08).
  for (int j = 0; j < 4; ++j) {
    const arm_pd::GainLimits& lim = arm_pd::kGainLimits[j];
    CHECK(lim.kp_min == 1.0);
    CHECK(lim.kp_max == 40.0);
    CHECK(lim.kd_min == 0.05);
    CHECK(lim.kd_max == 1.0);
    CHECK(lim.cap_min_nm == 0.1);
    CHECK(lim.cap_max_nm == 3.0);
    CHECK(lim.ff_friction_min_nm == 0.0);
    CHECK(lim.ff_friction_max_nm == 1.0);
    CHECK(lim.effort_max_nm == 4.0);
    CHECK(lim.ff_load_offered);
    CHECK(lim.ff_load_max == 0.6);
  }
  for (int j = 4; j < arm_pd::kJointCount; ++j) {
    const arm_pd::GainLimits& lim = arm_pd::kGainLimits[j];
    CHECK(lim.kp_min == 1.0);
    CHECK(lim.kp_max == 20.0);
    CHECK(lim.kd_min == 0.05);
    CHECK(lim.kd_max == 0.5);
    CHECK(lim.cap_min_nm == 0.1);
    CHECK(lim.cap_max_nm == 1.0);
    CHECK(lim.ff_friction_min_nm == 0.0);
    CHECK(lim.ff_friction_max_nm == 0.2);
    CHECK(lim.effort_max_nm == 1.5);
    CHECK_FALSE(lim.ff_load_offered);
  }
}

TEST_CASE("x7_pd --gains takes each key alone and keeps the table's others",
          "[gravity][pd_gains]") {
  // The pan's row: Kp 8, Kd 0.25, cap 1, friction 0.1, effort 1.5.
  gravity::PdGains g = accepted("kp=12", 0, "pan", false);
  CHECK(g.kp() == 12.0);
  CHECK(g.kd() == 0.25);
  CHECK(g.capNm() == 1.0);
  CHECK(g.ffFrictionNm() == 0.1);
  CHECK(g.effortNm() == 1.5);
  CHECK(g.given[gravity::kGainKp]);
  CHECK_FALSE(g.given[gravity::kGainKd]);
  CHECK_FALSE(g.given[gravity::kGainCap]);
  CHECK_FALSE(g.given[gravity::kGainFfFriction]);
  CHECK_FALSE(g.given[gravity::kGainEffort]);

  g = accepted("kd=0.125", 0, "pan", false);
  CHECK(g.kp() == 8.0);
  CHECK(g.kd() == 0.125);
  CHECK(g.capNm() == 1.0);
  CHECK(g.given[gravity::kGainKd]);
  CHECK_FALSE(g.given[gravity::kGainKp]);

  g = accepted("cap=0.75", 3, "elbow", false);
  CHECK(g.kp() == 8.0);
  CHECK(g.kd() == 0.25);
  CHECK(g.capNm() == 0.75);
  CHECK(g.given[gravity::kGainCap]);

  // The track's keys, in a --track run (alone each; the table's cap 1 is
  // within the table's effort limit and the given one)
  g = accepted("ff_friction=0.4", 1, "tilt", true);
  CHECK(g.ffFrictionNm() == 0.4);
  CHECK(g.effortNm() == 1.5);
  CHECK(g.kp() == 8.0);
  CHECK(g.given[gravity::kGainFfFriction]);
  CHECK_FALSE(g.given[gravity::kGainEffort]);

  g = accepted("effort=2.5", 1, "tilt", true);
  CHECK(g.effortNm() == 2.5);
  CHECK(g.ffFrictionNm() == 0.2);
  CHECK(g.given[gravity::kGainEffort]);

  // kp, kd and cap in a --track run too; the small joints' rows
  g = accepted("kp=6", 6, "wrist", true);
  CHECK(g.kp() == 6.0);
  CHECK(g.kd() == 0.25);
  CHECK(g.capNm() == 0.5);
  CHECK(g.ffFrictionNm() == 0.05);
  CHECK(g.effortNm() == 1.0);
}

TEST_CASE("x7_pd --gains takes several keys in any order",
          "[gravity][pd_gains]") {
  gravity::PdGains g = accepted("kp=12,kd=0.3,cap=1.5", 3, "elbow", false);
  CHECK(g.kp() == 12.0);
  CHECK(g.kd() == 0.3);
  CHECK(g.capNm() == 1.5);
  CHECK(g.ffFrictionNm() == 0.2);
  CHECK(g.effortNm() == 1.5);
  CHECK(g.given[gravity::kGainKp]);
  CHECK(g.given[gravity::kGainKd]);
  CHECK(g.given[gravity::kGainCap]);
  CHECK_FALSE(g.given[gravity::kGainFfFriction]);
  CHECK_FALSE(g.given[gravity::kGainEffort]);

  const gravity::PdGains h = accepted("cap=1.5,kd=0.3,kp=12", 3, "elbow",
                                      false);
  for (int k = 0; k < gravity::kGainKeyCount; ++k) {
    CHECK(h.value[k] == g.value[k]);
    CHECK(h.given[k] == g.given[k]);
  }

  g = accepted("kp=16,cap=2,ff_friction=0.4,effort=3", 0, "pan", true);
  CHECK(g.kp() == 16.0);
  CHECK(g.kd() == 0.25);
  CHECK(g.capNm() == 2.0);
  CHECK(g.ffFrictionNm() == 0.4);
  CHECK(g.effortNm() == 3.0);
  CHECK_FALSE(g.given[gravity::kGainKd]);

  // all five
  g = accepted("kp=10,kd=0.2,cap=0.8,ff_friction=0.1,effort=1.2", 5, "flex",
               true);
  CHECK(g.kp() == 10.0);
  CHECK(g.kd() == 0.2);
  CHECK(g.capNm() == 0.8);
  CHECK(g.ffFrictionNm() == 0.1);
  CHECK(g.effortNm() == 1.2);
}

TEST_CASE("x7_pd --gains refuses a list that is not KEY=VALUE items",
          "[gravity][pd_gains]") {
  const std::string keys =
      "the keys are kp, kd, cap, ff_friction, effort, ff_lift and ff_lower";
  CHECK(refused("", 0, "pan", false) ==
        "x7_pd --gains: the list is empty (give KEY=VALUE[,KEY=VALUE...]; " +
            keys + ")");
  CHECK(refused("kp", 0, "pan", false) ==
        "x7_pd --gains: the item \"kp\" is not KEY=VALUE (no '=')");
  CHECK(refused("kp=12,kd", 0, "pan", false) ==
        "x7_pd --gains: the item \"kd\" is not KEY=VALUE (no '=')");
  // an empty item: a trailing, leading or doubled comma
  for (const char* list : {"kp=12,", ",kp=12", "kp=12,,kd=0.3", ","}) {
    CHECK(refused(list, 0, "pan", false) ==
          "x7_pd --gains: the item \"\" is not KEY=VALUE (no '=')");
  }
  CHECK(refused("kq=12", 0, "pan", false) ==
        "x7_pd --gains: unknown key \"kq\" (" + keys + ")");
  CHECK(refused("KP=12", 0, "pan", false) ==
        "x7_pd --gains: unknown key \"KP\" (" + keys + ")");
  CHECK(refused("kp =12", 0, "pan", false) ==
        "x7_pd --gains: unknown key \"kp \" (" + keys + ")");
  CHECK(refused("=12", 0, "pan", false) ==
        "x7_pd --gains: unknown key \"\" (" + keys + ")");
  // the track's other figures are not offered
  CHECK(refused("ff_rotor=0.02", 0, "pan", true) ==
        "x7_pd --gains: unknown key \"ff_rotor\" (" + keys + ")");
  CHECK(refused("kp=12,kp=13", 0, "pan", false) ==
        "x7_pd --gains: the key kp is given more than once");
  CHECK(refused("kp=12,kd=0.3,kp=12", 0, "pan", false) ==
        "x7_pd --gains: the key kp is given more than once");
  CHECK(refused("effort=2,cap=1.5,effort=2", 0, "pan", true) ==
        "x7_pd --gains: the key effort is given more than once");
}

TEST_CASE("x7_pd --gains refuses a value that is not a finite number",
          "[gravity][pd_gains]") {
  for (const char* item : {"kp=abc", "kp=", "kp=12x", "kp=nan", "kp=inf",
                           "kp=-inf", "kp=1e999", "kp= 12x"}) {
    CHECK(refused(item, 0, "pan", false) ==
          std::string("x7_pd --gains: ") + item + " is not a finite number");
  }
  CHECK(refused("kd=0.3,cap=one", 3, "elbow", false) ==
        "x7_pd --gains: cap=one is not a finite number");
}

TEST_CASE("x7_pd --gains refuses the track's keys outside a track run",
          "[gravity][pd_gains]") {
  CHECK(refused("ff_friction=0.4", 0, "pan", false) ==
        "x7_pd --gains: ff_friction applies to --track only (the track "
        "feedforward's friction level)");
  CHECK(refused("kp=12,effort=3", 0, "pan", false) ==
        "x7_pd --gains: effort applies to --track only (the track's bound on "
        "feedback and feedforward together)");
  // whatever the value (a table value, or one out of bounds)
  CHECK(refused("ff_friction=0.1", 0, "pan", false) ==
        "x7_pd --gains: ff_friction applies to --track only (the track "
        "feedforward's friction level)");
  CHECK(refused("effort=9", 6, "wrist", false) ==
        "x7_pd --gains: effort applies to --track only (the track's bound on "
        "feedback and feedforward together)");
}

TEST_CASE("x7_pd --gains bounds are inclusive on a large joint",
          "[gravity][pd_gains]") {
  // The shoulder tilt (joint 1): kp 1..40, kd 0.05..1, cap 0.1..3,
  // ff_friction 0..1, effort at most 4 (and at least the cap).
  for (const char* list :
       {"kp=1", "kp=40", "kd=0.05", "kd=1", "cap=0.1", "cap=3", "kp=1,kd=0.05",
        "kp=40,kd=1,cap=3"}) {
    INFO(list);
    accepted(list, 1, "tilt", false);
  }
  for (const char* list : {"ff_friction=0", "ff_friction=1", "effort=4",
                           "cap=3,effort=4", "cap=0.1,effort=1",
                           "cap=3,effort=3", "kp=40,kd=1,cap=3,ff_friction=1,"
                           "effort=4"}) {
    INFO(list);
    accepted(list, 1, "tilt", true);
  }
  CHECK(refused("kp=0.999", 1, "tilt", false) ==
        "x7_pd --gains: kp=0.999 is outside the tilt's allowed range, 1 to 40 "
        "Nm/rad");
  CHECK(refused("kp=40.001", 1, "tilt", false) ==
        "x7_pd --gains: kp=40.001 is outside the tilt's allowed range, 1 to 40 "
        "Nm/rad");
  CHECK(refused("kp=-8", 1, "tilt", false) ==
        "x7_pd --gains: kp=-8 is outside the tilt's allowed range, 1 to 40 "
        "Nm/rad");
  CHECK(refused("kd=0.049", 1, "tilt", false) ==
        "x7_pd --gains: kd=0.049 is outside the tilt's allowed range, 0.05 to "
        "1 Nm s/rad");
  CHECK(refused("kd=1.001", 1, "tilt", false) ==
        "x7_pd --gains: kd=1.001 is outside the tilt's allowed range, 0.05 to "
        "1 Nm s/rad");
  CHECK(refused("cap=0.099", 1, "tilt", false) ==
        "x7_pd --gains: cap=0.099 is outside the tilt's allowed range, 0.1 to "
        "3 Nm");
  CHECK(refused("cap=3.001", 1, "tilt", false) ==
        "x7_pd --gains: cap=3.001 is outside the tilt's allowed range, 0.1 to "
        "3 Nm");
  CHECK(refused("ff_friction=-0.001", 1, "tilt", true) ==
        "x7_pd --gains: ff_friction=-0.001 is outside the tilt's allowed "
        "range, 0 to 1 Nm");
  CHECK(refused("ff_friction=1.001", 1, "tilt", true) ==
        "x7_pd --gains: ff_friction=1.001 is outside the tilt's allowed "
        "range, 0 to 1 Nm");
  CHECK(refused("effort=4.001", 1, "tilt", true) ==
        "x7_pd --gains: effort=4.001 is outside the tilt's allowed range, at "
        "most 4 Nm (and at least the cap)");
  // the value as given, also with another key in range before it
  CHECK(refused("kd=0.3,kp=40.5", 1, "tilt", false) ==
        "x7_pd --gains: kp=40.5 is outside the tilt's allowed range, 1 to 40 "
        "Nm/rad");
}

TEST_CASE("x7_pd --gains bounds are inclusive on a small joint",
          "[gravity][pd_gains]") {
  // The wrist rotation (joint 6): kp 1..20, kd 0.05..0.5, cap 0.1..1,
  // ff_friction 0..0.2, effort at most 1.5 (and at least the cap).
  for (const char* list : {"kp=1", "kp=20", "kd=0.05", "kd=0.5", "cap=0.1",
                           "cap=1", "kp=20,kd=0.5,cap=1"}) {
    INFO(list);
    accepted(list, 6, "wrist", false);
  }
  for (const char* list : {"ff_friction=0", "ff_friction=0.2", "effort=1.5",
                           "cap=1,effort=1", "cap=1,effort=1.5",
                           "kp=20,kd=0.5,cap=1,ff_friction=0.2,effort=1.5"}) {
    INFO(list);
    accepted(list, 6, "wrist", true);
  }
  CHECK(refused("kp=0.999", 6, "wrist", false) ==
        "x7_pd --gains: kp=0.999 is outside the wrist's allowed range, 1 to 20 "
        "Nm/rad");
  CHECK(refused("kp=20.001", 6, "wrist", false) ==
        "x7_pd --gains: kp=20.001 is outside the wrist's allowed range, 1 to "
        "20 Nm/rad");
  // a large joint's value is out of a small joint's bounds
  CHECK(refused("kp=40", 4, "forearm", false) ==
        "x7_pd --gains: kp=40 is outside the forearm's allowed range, 1 to 20 "
        "Nm/rad");
  CHECK(refused("kd=0.049", 6, "wrist", false) ==
        "x7_pd --gains: kd=0.049 is outside the wrist's allowed range, 0.05 "
        "to 0.5 Nm s/rad");
  CHECK(refused("kd=0.501", 6, "wrist", false) ==
        "x7_pd --gains: kd=0.501 is outside the wrist's allowed range, 0.05 "
        "to 0.5 Nm s/rad");
  CHECK(refused("cap=0.099", 6, "wrist", false) ==
        "x7_pd --gains: cap=0.099 is outside the wrist's allowed range, 0.1 "
        "to 1 Nm");
  CHECK(refused("cap=1.001", 6, "wrist", false) ==
        "x7_pd --gains: cap=1.001 is outside the wrist's allowed range, 0.1 "
        "to 1 Nm");
  CHECK(refused("ff_friction=-0.001", 6, "wrist", true) ==
        "x7_pd --gains: ff_friction=-0.001 is outside the wrist's allowed "
        "range, 0 to 0.2 Nm");
  CHECK(refused("ff_friction=0.201", 6, "wrist", true) ==
        "x7_pd --gains: ff_friction=0.201 is outside the wrist's allowed "
        "range, 0 to 0.2 Nm");
  CHECK(refused("effort=1.501", 6, "wrist", true) ==
        "x7_pd --gains: effort=1.501 is outside the wrist's allowed range, at "
        "most 1.5 Nm (and at least the cap)");
}

TEST_CASE("x7_pd --gains refuses a track's effort limit below its cap",
          "[gravity][pd_gains]") {
  // The pan's table: cap 1, effort 1.5. A cap above the table's effort
  // limit, effort not given: give effort too.
  CHECK(refused("cap=2", 0, "pan", true) ==
        "x7_pd --gains: the track's effort limit 1.5 Nm (candidate A's) is "
        "below the cap 2 Nm (given); give effort too, at least the cap and at "
        "most 4 Nm");
  // both given
  CHECK(refused("cap=2,effort=1.9", 0, "pan", true) ==
        "x7_pd --gains: the track's effort limit 1.9 Nm (given) is below the "
        "cap 2 Nm (given); give an effort, at least the cap and at most 4 Nm");
  // an effort below the table's cap; a negative one
  CHECK(refused("effort=0.9", 0, "pan", true) ==
        "x7_pd --gains: the track's effort limit 0.9 Nm (given) is below the "
        "cap 1 Nm (candidate A's); give an effort, at least the cap and at "
        "most 4 Nm");
  CHECK(refused("effort=-1", 6, "wrist", true) ==
        "x7_pd --gains: the track's effort limit -1 Nm (given) is below the "
        "cap 0.5 Nm (candidate A's); give an effort, at least the cap and at "
        "most 1.5 Nm");
  // equal is enough (inclusive), and outside a track run the cap stands
  // alone (no effort limit)
  const gravity::PdGains g = accepted("cap=2,effort=2", 0, "pan", true);
  CHECK(g.capNm() == 2.0);
  CHECK(g.effortNm() == 2.0);
  CHECK(accepted("cap=2", 0, "pan", false).effortNm() == 1.5);
  CHECK(accepted("effort=1", 0, "pan", true).effortNm() == 1.0);
}

TEST_CASE("x7_pd --gains refuses a list that changes nothing",
          "[gravity][pd_gains]") {
  CHECK(refused("kp=8", 0, "pan", false) ==
        "x7_pd --gains: every value given is candidate A's on the pan (kp=8): "
        "the option must change something");
  CHECK(refused("kd=0.25,kp=8.0", 0, "pan", false) ==
        "x7_pd --gains: every value given is candidate A's on the pan (kp=8, "
        "kd=0.25): the option must change something");
  CHECK(refused("kp=5,kd=0.25,cap=0.5", 6, "wrist", false) ==
        "x7_pd --gains: every value given is candidate A's on the wrist "
        "(kp=5, kd=0.25, cap=0.5): the option must change something");
  CHECK(refused("kp=8,kd=0.25,cap=1,ff_friction=0.2,effort=1.5", 3, "elbow",
                true) ==
        "x7_pd --gains: every value given is candidate A's on the elbow "
        "(kp=8, kd=0.25, cap=1, ff_friction=0.2, effort=1.5): the option must "
        "change something");
  // a value that prints as the table's in the log (%.9g) is the table's
  CHECK(refused("kp=8.0000000001", 0, "pan", false) ==
        "x7_pd --gains: every value given is candidate A's on the pan (kp=8): "
        "the option must change something");
  // one key changed is enough
  gravity::PdGains g = accepted("kp=8,kd=0.3", 0, "pan", false);
  CHECK(g.kp() == 8.0);
  CHECK(g.kd() == 0.3);
  CHECK(g.given[gravity::kGainKp]);
  g = accepted("kp=8.00000001", 0, "pan", false);
  CHECK(g.kp() == 8.00000001);
}

TEST_CASE("x7_pd --gains takes a value to the log's nine digits",
          "[gravity][pd_gains]") {
  CHECK(gravity::pdGainAsLogged(12.0) == 12.0);
  CHECK(gravity::pdGainAsLogged(0.3) == 0.3);
  CHECK(gravity::pdGainAsLogged(12.00000000049) == 12.0);
  CHECK(gravity::pdGainAsLogged(1.23456789012) == 1.23456789);
  const gravity::PdGains g = accepted("kp=12.00000000049", 0, "pan", false);
  CHECK(g.kp() == 12.0);
}

TEST_CASE("x7_pd --gains text names the given keys only",
          "[gravity][pd_gains]") {
  const gravity::PdGains g =
      accepted("cap=1.5,kd=0.3,kp=12", 3, "elbow", false);
  const gravity::PdGains table = gravity::pdTableGains(3);
  CHECK(gravity::pdGainsText(g, g) ==
        "Kp 12 Nm/rad, Kd 0.3 Nm s/rad, cap 1.5 Nm");
  CHECK(gravity::pdGainsText(g, table) ==
        "Kp 8 Nm/rad, Kd 0.25 Nm s/rad, cap 1 Nm");
  const gravity::PdGains t =
      accepted("kp=16,cap=2,ff_friction=0.4,effort=3", 0, "pan", true);
  CHECK(gravity::pdGainsText(t, t) ==
        "Kp 16 Nm/rad, cap 2 Nm, friction feedforward 0.4 Nm, effort limit "
        "3 Nm");
  CHECK(gravity::pdGainsText(t, gravity::pdTableGains(0)) ==
        "Kp 8 Nm/rad, cap 1 Nm, friction feedforward 0.1 Nm, effort limit "
        "1.5 Nm");
  CHECK(gravity::pdGainsText(table, table).empty());
  const gravity::PdGains d = accepted("kd=0.125", 0, "pan", false);
  CHECK(gravity::pdGainsText(d, d) == "Kd 0.125 Nm s/rad");
}

TEST_CASE("x7_pd --gains takes the load shares in a track run on a large "
          "joint",
          "[gravity][pd_gains]") {
  // alone each: the other figures stay the table's, the other share 0
  gravity::PdGains g = accepted("ff_lift=0.33", 1, "tilt", true);
  CHECK(g.ffLoadLift() == 0.33);
  CHECK(g.ffLoadLower() == 0.0);
  CHECK(g.ffFrictionNm() == 0.2);
  CHECK(g.effortNm() == 1.5);
  CHECK(g.kp() == 8.0);
  CHECK(g.given[gravity::kGainFfLift]);
  CHECK_FALSE(g.given[gravity::kGainFfLower]);
  CHECK_FALSE(g.given[gravity::kGainFfFriction]);

  g = accepted("ff_lower=0.27", 3, "elbow", true);
  CHECK(g.ffLoadLift() == 0.0);
  CHECK(g.ffLoadLower() == 0.27);
  CHECK(g.given[gravity::kGainFfLower]);
  CHECK_FALSE(g.given[gravity::kGainFfLift]);

  // the reviewer's tilt settings of 2026-12-09, in any order
  g = accepted("kp=12,kd=0.5,cap=2,ff_friction=0.05,effort=2.5,ff_lift=0.4,"
               "ff_lower=0.27",
               1, "tilt", true);
  CHECK(g.kp() == 12.0);
  CHECK(g.kd() == 0.5);
  CHECK(g.capNm() == 2.0);
  CHECK(g.ffFrictionNm() == 0.05);
  CHECK(g.effortNm() == 2.5);
  CHECK(g.ffLoadLift() == 0.4);
  CHECK(g.ffLoadLower() == 0.27);
  const gravity::PdGains h = accepted(
      "ff_lower=0.27,ff_lift=0.4,effort=2.5,ff_friction=0.05,cap=2,kd=0.5,"
      "kp=12",
      1, "tilt", true);
  for (int k = 0; k < gravity::kGainKeyCount; ++k) {
    CHECK(h.value[k] == g.value[k]);
    CHECK(h.given[k] == g.given[k]);
  }
  // on the pan and the twist too
  CHECK(accepted("ff_lift=0.33,ff_lower=0.33", 0, "pan", true).ffLoadLift() ==
        0.33);
  CHECK(accepted("ff_lower=0.1", 2, "twist", true).ffLoadLower() == 0.1);
  // a value to the log's nine digits
  CHECK(accepted("ff_lift=0.330000000001", 1, "tilt", true).ffLoadLift() ==
        0.33);
}

TEST_CASE("x7_pd --gains refuses the load shares outside a track run",
          "[gravity][pd_gains]") {
  CHECK(refused("ff_lift=0.33", 1, "tilt", false) ==
        "x7_pd --gains: ff_lift applies to --track only (the track "
        "feedforward friction level's share of the gravity term while the "
        "reference lifts)");
  CHECK(refused("kp=12,ff_lower=0.27", 1, "tilt", false) ==
        "x7_pd --gains: ff_lower applies to --track only (the track "
        "feedforward friction level's share of the gravity term while the "
        "reference lowers)");
  // whatever the value (the table's 0, one out of bounds), and on a small
  // joint the run's kind is named first
  CHECK(refused("ff_lift=0", 0, "pan", false) ==
        "x7_pd --gains: ff_lift applies to --track only (the track "
        "feedforward friction level's share of the gravity term while the "
        "reference lifts)");
  CHECK(refused("ff_lower=9", 6, "wrist", false) ==
        "x7_pd --gains: ff_lower applies to --track only (the track "
        "feedforward friction level's share of the gravity term while the "
        "reference lowers)");
  // ff_friction keeps its place before them
  CHECK(refused("ff_lift=0.33,ff_friction=0.1", 1, "tilt", false) ==
        "x7_pd --gains: ff_friction applies to --track only (the track "
        "feedforward's friction level)");
}

TEST_CASE("x7_pd --gains does not offer the load shares on the small joints",
          "[gravity][pd_gains]") {
  struct Small {
    int joint;
    const char* name;
  };
  const Small smalls[] = {{4, "forearm"}, {5, "flex"}, {6, "wrist"}};
  for (const Small& small : smalls) {
    const int joint = small.joint;
    const char* name = small.name;
    INFO(name);
    // whatever the value, 0 too, alone or with other keys
    for (const char* list : {"ff_lift=0.1", "ff_lift=0", "kp=6,ff_lift=0.6"}) {
      CHECK(refused(list, joint, name, true) ==
            std::string("x7_pd --gains: ff_lift is not offered on the ") +
                name +
                " (the friction level's share of the gravity term is offered "
                "on the shoulder pan, the shoulder tilt, the upper-arm twist "
                "and the elbow only)");
    }
    CHECK(refused("ff_lower=0.27", joint, name, true) ==
          std::string("x7_pd --gains: ff_lower is not offered on the ") +
              name +
              " (the friction level's share of the gravity term is offered "
              "on the shoulder pan, the shoulder tilt, the upper-arm twist "
              "and the elbow only)");
    // both given: ff_lift is named
    CHECK(refused("ff_lower=0.1,ff_lift=0.1", joint, name, true) ==
          std::string("x7_pd --gains: ff_lift is not offered on the ") +
              name +
              " (the friction level's share of the gravity term is offered "
              "on the shoulder pan, the shoulder tilt, the upper-arm twist "
              "and the elbow only)");
    // before the bounds: an out-of-range value elsewhere is not reached
    CHECK(refused("kp=99,ff_lower=0.1", joint, name, true).find(
              "ff_lower is not offered") != std::string::npos);
  }
}

TEST_CASE("x7_pd --gains bounds the load shares inclusively on a large "
          "joint",
          "[gravity][pd_gains]") {
  const char* names[] = {"pan", "tilt", "twist", "elbow"};
  for (int joint = 0; joint < 4; ++joint) {
    for (const char* list :
         {"ff_lift=0.6", "ff_lower=0.6", "ff_lift=0,ff_lower=0.6",
          "ff_lift=0.6,ff_lower=0", "ff_lift=0.000001"}) {
      accepted(list, joint, names[joint], true);
    }
  }
  // no unit after the range: the shares are dimensionless
  CHECK(refused("ff_lift=-0.001", 1, "tilt", true) ==
        "x7_pd --gains: ff_lift=-0.001 is outside the tilt's allowed range, 0 "
        "to 0.6");
  CHECK(refused("ff_lift=0.601", 1, "tilt", true) ==
        "x7_pd --gains: ff_lift=0.601 is outside the tilt's allowed range, 0 "
        "to 0.6");
  CHECK(refused("ff_lower=-0.001", 3, "elbow", true) ==
        "x7_pd --gains: ff_lower=-0.001 is outside the elbow's allowed range, "
        "0 to 0.6");
  CHECK(refused("ff_lift=0.4,ff_lower=1", 0, "pan", true) ==
        "x7_pd --gains: ff_lower=1 is outside the pan's allowed range, 0 to "
        "0.6");
  // the other keys keep their order before the shares
  CHECK(refused("ff_lift=0.7,kp=41", 1, "tilt", true) ==
        "x7_pd --gains: kp=41 is outside the tilt's allowed range, 1 to 40 "
        "Nm/rad");
  // the effort check comes after the bounds, as before
  CHECK(refused("cap=2,ff_lift=0.33", 1, "tilt", true) ==
        "x7_pd --gains: the track's effort limit 1.5 Nm (candidate A's) is "
        "below the cap 2 Nm (given); give effort too, at least the cap and at "
        "most 4 Nm");
}

TEST_CASE("x7_pd --gains with load shares of 0 alone changes nothing",
          "[gravity][pd_gains]") {
  CHECK(refused("ff_lift=0", 1, "tilt", true) ==
        "x7_pd --gains: every value given is candidate A's on the tilt "
        "(ff_lift=0): the option must change something");
  CHECK(refused("ff_lower=0,ff_lift=0,ff_friction=0.2", 1, "tilt", true) ==
        "x7_pd --gains: every value given is candidate A's on the tilt "
        "(ff_friction=0.2, ff_lift=0, ff_lower=0): the option must change "
        "something");
  // a share however small is a change (the log prints 1e-12 as such)
  CHECK(accepted("ff_lift=1e-12", 1, "tilt", true).ffLoadLift() == 1e-12);
}

TEST_CASE("x7_pd --gains text names the load shares without a unit",
          "[gravity][pd_gains]") {
  const gravity::PdGains g =
      accepted("kp=12,ff_friction=0.05,ff_lift=0.4,ff_lower=0.27,cap=2,"
               "effort=2.5",
               1, "tilt", true);
  CHECK(gravity::pdGainsText(g, g) ==
        "Kp 12 Nm/rad, cap 2 Nm, friction feedforward 0.05 Nm, effort limit "
        "2.5 Nm, friction load share lifting 0.4, friction load share "
        "lowering 0.27");
  CHECK(gravity::pdGainsText(g, gravity::pdTableGains(1)) ==
        "Kp 8 Nm/rad, cap 1 Nm, friction feedforward 0.2 Nm, effort limit "
        "1.5 Nm, friction load share lifting 0, friction load share lowering "
        "0");
  const gravity::PdGains l = accepted("ff_lower=0.33", 1, "tilt", true);
  CHECK(gravity::pdGainsText(l, l) == "friction load share lowering 0.33");
}

TEST_CASE("x7_pd --gains with one joint refuses a NAME: prefix",
          "[gravity][pd_gains][pd_gains_prefix]") {
  // The value's form with --joint all; before, the first key was unknown
  // ("pan:kd") or an item had no '=' ("pan:").
  CHECK(refused("pan:kd=0.375", 0, "pan", false) ==
        "x7_pd --gains: \"pan:kd=0.375\" starts with \"pan:\", a NAME: "
        "prefix, which belongs to --joint all; with --joint pan give "
        "KEY=VALUE[,KEY=VALUE...] for the pan alone");
  CHECK(refused("tilt:kp=12,kd=0.5,cap=2,effort=2.5", 1, "tilt", true) ==
        "x7_pd --gains: \"tilt:kp=12,kd=0.5,cap=2,effort=2.5\" starts with "
        "\"tilt:\", a NAME: prefix, which belongs to --joint all; with "
        "--joint tilt give KEY=VALUE[,KEY=VALUE...] for the tilt alone");
  // another joint's name, a name that is no joint's, no name at all, and
  // nothing after the ':'
  CHECK(refused("pan:kd=0.375", 6, "wrist", false) ==
        "x7_pd --gains: \"pan:kd=0.375\" starts with \"pan:\", a NAME: "
        "prefix, which belongs to --joint all; with --joint wrist give "
        "KEY=VALUE[,KEY=VALUE...] for the wrist alone");
  CHECK(refused("hand:kd=0.3", 3, "elbow", false) ==
        "x7_pd --gains: \"hand:kd=0.3\" starts with \"hand:\", a NAME: "
        "prefix, which belongs to --joint all; with --joint elbow give "
        "KEY=VALUE[,KEY=VALUE...] for the elbow alone");
  CHECK(refused(":kd=0.3", 0, "pan", false) ==
        "x7_pd --gains: \":kd=0.3\" starts with \":\", a NAME: prefix, which "
        "belongs to --joint all; with --joint pan give "
        "KEY=VALUE[,KEY=VALUE...] for the pan alone");
  CHECK(refused("pan:", 0, "pan", true) ==
        "x7_pd --gains: \"pan:\" starts with \"pan:\", a NAME: prefix, which "
        "belongs to --joint all; with --joint pan give "
        "KEY=VALUE[,KEY=VALUE...] for the pan alone");
  // a ':' after the first '=' or ',' is no prefix: refused with its item
  // as before
  CHECK(refused("kp=1:2", 0, "pan", false) ==
        "x7_pd --gains: kp=1:2 is not a finite number");
  CHECK(refused("kp=12,pan:kd=0.3", 0, "pan", false) ==
        "x7_pd --gains: unknown key \"pan:kd\" (the keys are kp, kd, cap, "
        "ff_friction, effort, ff_lift and ff_lower)");
  CHECK(gravity::pdGainsPrefixEnd("pan:kd=0.375") == 3);
  CHECK(gravity::pdGainsPrefixEnd("pan:") == 3);
  CHECK(gravity::pdGainsPrefixEnd(":kd=1") == 0);
  CHECK(gravity::pdGainsPrefixEnd("pan:tilt:kd=1") == 3);
  CHECK(gravity::pdGainsPrefixEnd("kd=0.375") == std::string::npos);
  CHECK(gravity::pdGainsPrefixEnd("kp=1:2") == std::string::npos);
  CHECK(gravity::pdGainsPrefixEnd("kp,pan:kd=1") == std::string::npos);
  CHECK(gravity::pdGainsPrefixEnd("") == std::string::npos);
}

namespace {

// --joint's values and their canonical joints, as x7_pd's kPdJointSpecs
// has them (apps/gravity/float_app.cpp).
const gravity::PdJointName kJointNames[] = {
    {"pan", 0},     {"tilt", 1}, {"twist", 2}, {"elbow", 3},
    {"forearm", 4}, {"flex", 5}, {"wrist", 6}};
constexpr int kJointNameCount =
    static_cast<int>(sizeof kJointNames / sizeof kJointNames[0]);

std::string valuesText(const std::vector<std::string>& values) {
  std::string out;
  for (const std::string& v : values) out += " --gains " + v;
  return out;
}

// parsePdGainsAll with the app's names: accepted, the figures in force.
gravity::PdGainsAll acceptedAll(const std::vector<std::string>& values,
                                bool track) {
  gravity::PdGainsAll all;
  std::string why;
  INFO("--joint all" << valuesText(values) << (track ? " (track)" : ""));
  const bool ok = gravity::parsePdGainsAll(values, kJointNames,
                                           kJointNameCount, track, &all, &why);
  INFO(why);
  REQUIRE(ok);
  CHECK(why.empty());
  return all;
}

// parsePdGainsAll with the app's names: refused, the reason; *out is left
// as it was.
std::string refusedAll(const std::vector<std::string>& values, bool track) {
  gravity::PdGainsAll all;
  for (int j = 0; j < arm_pd::kJointCount; ++j) {
    all.gains[j].value[gravity::kGainKp] = -1.0;
  }
  std::string why;
  INFO("--joint all" << valuesText(values) << (track ? " (track)" : ""));
  REQUIRE_FALSE(gravity::parsePdGainsAll(values, kJointNames, kJointNameCount,
                                         track, &all, &why));
  for (int j = 0; j < arm_pd::kJointCount; ++j) {
    CHECK(all.gains[j].value[gravity::kGainKp] == -1.0);
    CHECK_FALSE(all.own[j]);
  }
  CHECK_FALSE(why.empty());
  return why;
}

// Joint j of a --joint all run keeps its table row: every figure, no key
// given, not the run's own.
void requireTableRow(const gravity::PdGainsAll& all, int j) {
  INFO("joint " << j);
  const gravity::PdGains table = gravity::pdTableGains(j);
  for (int k = 0; k < gravity::kGainKeyCount; ++k) {
    INFO("key " << gravity::kPdGainKeyNames[k]);
    CHECK(all.gains[j].value[k] == table.value[k]);
    CHECK_FALSE(all.gains[j].given[k]);
  }
  CHECK_FALSE(all.own[j]);
}

// Joint j's figures are exactly what parsePdGains gives for `list` on it.
void requireSingleJoint(const gravity::PdGainsAll& all, int j,
                        const std::string& list, bool track) {
  const gravity::PdGains one =
      accepted(list, j, kJointNames[j].name, track);
  INFO("joint " << j << ": " << list);
  for (int k = 0; k < gravity::kGainKeyCount; ++k) {
    INFO("key " << gravity::kPdGainKeyNames[k]);
    CHECK(all.gains[j].value[k] == one.value[k]);
    CHECK(all.gains[j].given[k] == one.given[k]);
  }
  CHECK(all.own[j]);
}

const std::string kAllForm =
    "with --joint all each --gains is NAME:KEY=VALUE[,KEY=VALUE...]";
const std::string kAllNames =
    "NAME one of pan, tilt, twist, elbow, forearm, flex or wrist";
const std::string kNoShares =
    " is not offered with --joint all (the friction level's share of the "
    "gravity term, ff_lift and ff_lower, is offered with one joint under the "
    "PD, --joint NAME, only)";

}  // namespace

TEST_CASE("x7_pd --joint all --gains with no value keeps every table row",
          "[gravity][pd_gains][pd_gains_all]") {
  for (const bool track : {false, true}) {
    const gravity::PdGainsAll all = acceptedAll({}, track);
    for (int j = 0; j < arm_pd::kJointCount; ++j) requireTableRow(all, j);
  }
}

TEST_CASE("x7_pd --joint all --gains sets one joint and keeps the others",
          "[gravity][pd_gains][pd_gains_all]") {
  const gravity::PdGainsAll all = acceptedAll({"pan:kd=0.375"}, false);
  // the pan's row with its own damping
  CHECK(all.gains[0].kp() == 8.0);
  CHECK(all.gains[0].kd() == 0.375);
  CHECK(all.gains[0].capNm() == 1.0);
  CHECK(all.gains[0].ffFrictionNm() == 0.1);
  CHECK(all.gains[0].effortNm() == 1.5);
  CHECK(all.gains[0].ffLoadLift() == 0.0);
  CHECK(all.gains[0].ffLoadLower() == 0.0);
  CHECK(all.own[0]);
  for (int k = 0; k < gravity::kGainKeyCount; ++k) {
    CHECK(all.gains[0].given[k] == (k == gravity::kGainKd));
  }
  requireSingleJoint(all, 0, "kd=0.375", false);
  for (int j = 1; j < arm_pd::kJointCount; ++j) requireTableRow(all, j);
  // any one joint alone
  for (int j = 0; j < arm_pd::kJointCount; ++j) {
    const std::string value = std::string(kJointNames[j].name) + ":kp=10";
    const gravity::PdGainsAll one = acceptedAll({value}, true);
    requireSingleJoint(one, j, "kp=10", true);
    for (int i = 0; i < arm_pd::kJointCount; ++i) {
      if (i != j) requireTableRow(one, i);
    }
  }
}

TEST_CASE("x7_pd --joint all --gains takes the intended track set on five "
          "joints",
          "[gravity][pd_gains][pd_gains_all]") {
  const std::vector<std::string> values = {
      "pan:kd=0.375", "tilt:kp=12,kd=0.5,cap=2,effort=2.5", "twist:kd=0.3125",
      "forearm:ff_friction=0.02", "flex:ff_friction=0.08"};
  const gravity::PdGainsAll all = acceptedAll(values, true);
  // Every figure of every arm joint: the table (pan, tilt, twist and elbow
  // Kp 8, Kd 0.25, cap 1, effort 1.5, friction 0.1 or 0.2; the three small
  // joints Kp 5, Kd 0.25, cap 0.5, effort 1, friction 0.05; no load share)
  // with the five values' figures.
  struct Row {
    double value[gravity::kGainKeyCount];
    bool given[gravity::kGainKeyCount];
    bool own;
  };
  const Row expected[arm_pd::kJointCount] = {
      // pan
      {{8.0, 0.375, 1.0, 0.1, 1.5, 0.0, 0.0},
       {false, true, false, false, false, false, false},
       true},
      // tilt
      {{12.0, 0.5, 2.0, 0.2, 2.5, 0.0, 0.0},
       {true, true, true, false, true, false, false},
       true},
      // twist
      {{8.0, 0.3125, 1.0, 0.1, 1.5, 0.0, 0.0},
       {false, true, false, false, false, false, false},
       true},
      // elbow: not named
      {{8.0, 0.25, 1.0, 0.2, 1.5, 0.0, 0.0},
       {false, false, false, false, false, false, false},
       false},
      // forearm
      {{5.0, 0.25, 0.5, 0.02, 1.0, 0.0, 0.0},
       {false, false, false, true, false, false, false},
       true},
      // flex
      {{5.0, 0.25, 0.5, 0.08, 1.0, 0.0, 0.0},
       {false, false, false, true, false, false, false},
       true},
      // wrist: not named
      {{5.0, 0.25, 0.5, 0.05, 1.0, 0.0, 0.0},
       {false, false, false, false, false, false, false},
       false},
  };
  for (int j = 0; j < arm_pd::kJointCount; ++j) {
    INFO("joint " << j << " (" << kJointNames[j].name << ")");
    const gravity::PdGains table = gravity::pdTableGains(j);
    for (int k = 0; k < gravity::kGainKeyCount; ++k) {
      INFO("key " << gravity::kPdGainKeyNames[k]);
      CHECK(all.gains[j].value[k] == expected[j].value[k]);
      CHECK(all.gains[j].given[k] == expected[j].given[k]);
      // a key not given is the table's
      if (!expected[j].given[k]) {
        CHECK(all.gains[j].value[k] == table.value[k]);
      }
    }
    CHECK(all.own[j] == expected[j].own);
  }
  requireTableRow(all, 3);
  requireTableRow(all, 6);
  // each named joint exactly as parsePdGains gives it
  requireSingleJoint(all, 0, "kd=0.375", true);
  requireSingleJoint(all, 1, "kp=12,kd=0.5,cap=2,effort=2.5", true);
  requireSingleJoint(all, 2, "kd=0.3125", true);
  requireSingleJoint(all, 4, "ff_friction=0.02", true);
  requireSingleJoint(all, 5, "ff_friction=0.08", true);
  // the values' order does not matter
  const gravity::PdGainsAll reversed = acceptedAll(
      {values[4], values[3], values[2], values[1], values[0]}, true);
  for (int j = 0; j < arm_pd::kJointCount; ++j) {
    for (int k = 0; k < gravity::kGainKeyCount; ++k) {
      CHECK(reversed.gains[j].value[k] == all.gains[j].value[k]);
      CHECK(reversed.gains[j].given[k] == all.gains[j].given[k]);
    }
    CHECK(reversed.own[j] == all.own[j]);
  }
  // outside a track run the tilt's effort limit is refused, as with one
  // joint
  CHECK(refusedAll(values, false) ==
        "x7_pd --gains on the tilt: effort applies to --track only (the "
        "track's bound on feedback and feedforward together)");
}

TEST_CASE("x7_pd --joint all --gains refuses a value that is not "
          "NAME:KEY=VALUE items",
          "[gravity][pd_gains][pd_gains_all]") {
  // no NAME: prefix (a ':' after the first '=' is none)
  CHECK(refusedAll({"kd=0.375"}, false) ==
        "x7_pd --gains: \"kd=0.375\" names no joint: " + kAllForm + ", " +
            kAllNames);
  CHECK(refusedAll({""}, false) ==
        "x7_pd --gains: \"\" names no joint: " + kAllForm + ", " + kAllNames);
  CHECK(refusedAll({"kd=0.3:pan"}, true) ==
        "x7_pd --gains: \"kd=0.3:pan\" names no joint: " + kAllForm + ", " +
            kAllNames);
  // a name that is no arm joint's (the gripper is not offered; names are
  // case-sensitive; an empty name)
  CHECK(refusedAll({"hand:kd=0.3"}, false) ==
        "x7_pd --gains: \"hand:kd=0.3\" names no arm joint (\"hand\"): " +
            kAllForm + ", " + kAllNames);
  CHECK(refusedAll({"gripper:kd=0.3"}, false) ==
        "x7_pd --gains: \"gripper:kd=0.3\" names no arm joint (\"gripper\"): " +
            kAllForm + ", " + kAllNames);
  CHECK(refusedAll({"Pan:kd=0.3"}, false) ==
        "x7_pd --gains: \"Pan:kd=0.3\" names no arm joint (\"Pan\"): " +
            kAllForm + ", " + kAllNames);
  CHECK(refusedAll({":kd=0.3"}, false) ==
        "x7_pd --gains: \":kd=0.3\" names no arm joint (\"\"): " + kAllForm +
            ", " + kAllNames);
  // nothing after the ':'
  CHECK(refusedAll({"pan:"}, false) ==
        "x7_pd --gains: \"pan:\" gives no keys after the joint's name: " +
            kAllForm);
  // a second prefix
  CHECK(refusedAll({"pan:tilt:kd=0.3"}, false) ==
        "x7_pd --gains: \"pan:tilt:kd=0.3\" has more than one NAME: prefix: " +
            kAllForm + ", one joint and its keys");
  // after values that are accepted: the first refused one, *out untouched
  CHECK(refusedAll({"pan:kd=0.375", "tilt:kp=12", "kd=0.3"}, false) ==
        "x7_pd --gains: \"kd=0.3\" names no joint: " + kAllForm + ", " +
            kAllNames);
}

TEST_CASE("x7_pd --joint all --gains refuses a joint named twice",
          "[gravity][pd_gains][pd_gains_all]") {
  CHECK(refusedAll({"pan:kd=0.375", "tilt:kp=12", "pan:kp=10"}, false) ==
        "x7_pd --gains: the pan is named by more than one --gains "
        "(\"pan:kd=0.375\" and \"pan:kp=10\"); give its keys in one value");
  // the same value twice too
  CHECK(refusedAll({"flex:ff_friction=0.08", "flex:ff_friction=0.08"}, true) ==
        "x7_pd --gains: the flex is named by more than one --gains "
        "(\"flex:ff_friction=0.08\" and \"flex:ff_friction=0.08\"); give its "
        "keys in one value");
}

TEST_CASE("x7_pd --joint all --gains refuses each list as with one joint "
          "and names the joint",
          "[gravity][pd_gains][pd_gains_all]") {
  // a key outside its joint's bounds (a large joint's damping on a small
  // joint)
  CHECK(refusedAll({"forearm:kd=0.6"}, true) ==
        "x7_pd --gains on the forearm: kd=0.6 is outside the forearm's "
        "allowed range, 0.05 to 0.5 Nm s/rad");
  CHECK(refusedAll({"pan:kd=0.375", "tilt:kp=41"}, true) ==
        "x7_pd --gains on the tilt: kp=41 is outside the tilt's allowed "
        "range, 1 to 40 Nm/rad");
  // a track's key outside a track run
  CHECK(refusedAll({"pan:ff_friction=0.2"}, false) ==
        "x7_pd --gains on the pan: ff_friction applies to --track only (the "
        "track feedforward's friction level)");
  // a track's effort limit below its cap
  CHECK(refusedAll({"tilt:cap=2"}, true) ==
        "x7_pd --gains on the tilt: the track's effort limit 1.5 Nm "
        "(candidate A's) is below the cap 2 Nm (given); give effort too, at "
        "least the cap and at most 4 Nm");
  // a list that changes nothing
  CHECK(refusedAll({"elbow:kd=0.25"}, true) ==
        "x7_pd --gains on the elbow: every value given is candidate A's on "
        "the elbow (kd=0.25): the option must change something");
  // the list's own form, its keys and numbers
  CHECK(refusedAll({"wrist:kp"}, false) ==
        "x7_pd --gains on the wrist: the item \"kp\" is not KEY=VALUE (no "
        "'=')");
  CHECK(refusedAll({"pan:kq=1"}, false) ==
        "x7_pd --gains on the pan: unknown key \"kq\" (the keys are kp, kd, "
        "cap, ff_friction, effort, ff_lift and ff_lower)");
  CHECK(refusedAll({"twist:kd=0.3,kd=0.4"}, false) ==
        "x7_pd --gains on the twist: the key kd is given more than once");
  CHECK(refusedAll({"elbow:kp=abc"}, false) ==
        "x7_pd --gains on the elbow: kp=abc is not a finite number");
}

TEST_CASE("x7_pd --joint all --gains does not offer the load shares",
          "[gravity][pd_gains][pd_gains_all]") {
  CHECK(refusedAll({"tilt:ff_lift=0.33"}, true) ==
        "x7_pd --gains on the tilt: ff_lift" + kNoShares);
  CHECK(refusedAll({"elbow:ff_lower=0.27"}, true) ==
        "x7_pd --gains on the elbow: ff_lower" + kNoShares);
  // on every joint and in any run, whatever the value and with other keys,
  // before the one-joint refusals (outside a track run, on a small joint, a
  // value out of bounds, nothing changed)
  for (int j = 0; j < arm_pd::kJointCount; ++j) {
    const std::string name = kJointNames[j].name;
    for (const bool track : {false, true}) {
      INFO(name << (track ? " (track)" : ""));
      CHECK(refusedAll({name + ":kp=10,ff_lift=0.1"}, track) ==
            "x7_pd --gains on the " + name + ": ff_lift" + kNoShares);
      CHECK(refusedAll({name + ":ff_lower=0"}, track) ==
            "x7_pd --gains on the " + name + ": ff_lower" + kNoShares);
      CHECK(refusedAll({name + ":ff_lift=9"}, track) ==
            "x7_pd --gains on the " + name + ": ff_lift" + kNoShares);
      // both given: ff_lift is named, as with one joint
      CHECK(refusedAll({name + ":ff_lower=0.1,ff_lift=0.1"}, track) ==
            "x7_pd --gains on the " + name + ": ff_lift" + kNoShares);
    }
  }
  // the full tilt set the single-joint run takes
  CHECK(refusedAll({"tilt:kp=12,kd=0.5,cap=2,ff_friction=0.05,effort=2.5,"
                    "ff_lift=0.4,ff_lower=0.27"},
                   true) == "x7_pd --gains on the tilt: ff_lift" + kNoShares);
}

TEST_CASE("kAllJointTrack is kJoints with the recorded command's --gains",
          "[gravity][pd_gains]") {
  // The --gains of the last all-joint track runs on the arm (sitting 20's
  // B4, docs/hardware/near-1khz.md), one list per joint as the command gives
  // them. Parsed as x7_pd parses them in a --track run, each gives exactly
  // its row of the library's record of those runs.
  struct Given {
    int joint;
    const char* name;
    const char* list;
  };
  const Given given[] = {
      {0, "pan", "kd=0.375,ff_friction=0.03"},
      {1, "tilt", "kp=12,kd=0.5,cap=2,effort=2.5,ff_friction=0.45"},
      {2, "twist", "kd=0.3125,ff_friction=0.03"},
      {3, "elbow", "ff_friction=0.3"},
      {4, "forearm", "ff_friction=0.02"},
      {5, "flex", "ff_friction=0.08"},
      {6, "wrist", "ff_friction=0.02"},
  };
  int rows = 0;
  for (const Given& g : given) {
    INFO("the " << g.name);
    const gravity::PdGains run = accepted(g.list, g.joint, g.name, true);
    const arm_pd::Joint& row = arm_pd::kAllJointTrack[g.joint];
    const arm_pd::Joint& table = arm_pd::kJoints[g.joint];
    const arm_pd::GainLimits& lim = arm_pd::kGainLimits[g.joint];
    CHECK(row.joint == g.joint);
    CHECK(row.candidate_a.kp == run.kp());
    CHECK(row.candidate_a.kd == run.kd());
    CHECK(row.candidate_a_cap_nm == run.capNm());
    CHECK(row.track_ff_friction_nm == run.ffFrictionNm());
    CHECK(row.track_effort_limit_nm == run.effortNm());
    // what the option does not offer stays the table's
    CHECK(row.track_ff_rotor == table.track_ff_rotor);
    CHECK(row.track_ff_limit_nm == table.track_ff_limit_nm);
    CHECK(row.step_rad == table.step_rad);
    // inside the option's bounds, as every figure a run can take
    CHECK(row.candidate_a.kp >= lim.kp_min);
    CHECK(row.candidate_a.kp <= lim.kp_max);
    CHECK(row.candidate_a.kd >= lim.kd_min);
    CHECK(row.candidate_a.kd <= lim.kd_max);
    CHECK(row.candidate_a_cap_nm >= lim.cap_min_nm);
    CHECK(row.candidate_a_cap_nm <= lim.cap_max_nm);
    CHECK(row.track_ff_friction_nm >= lim.ff_friction_min_nm);
    CHECK(row.track_ff_friction_nm <= lim.ff_friction_max_nm);
    CHECK(row.track_effort_limit_nm <= lim.effort_max_nm);
    CHECK(row.track_effort_limit_nm >= row.candidate_a_cap_nm);
    ++rows;
  }
  CHECK(rows == arm_pd::kJointCount);
  CHECK(arm_pd::kAllJointTrackVelocityHysteresis);
  CHECK(arm_pd::kAllJointTrackSpeedStopRadS == 2.0);
  CHECK(arm_pd::kAllJointTrackSpeedStopRadS >=
        rtctrl::arm::tuning::elbow_pd::kTrackSpeedStopMinRadS);
  CHECK(arm_pd::kAllJointTrackSpeedStopRadS <=
        rtctrl::arm::tuning::elbow_pd::kTrackSpeedStopMaxRadS);
}
