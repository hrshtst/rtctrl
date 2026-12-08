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
  const std::string keys = "the keys are kp, kd, cap, ff_friction and effort";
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
