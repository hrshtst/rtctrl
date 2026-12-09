#include <catch2/catch_test_macros.hpp>

#include <string>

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
