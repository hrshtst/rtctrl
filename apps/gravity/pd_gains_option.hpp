// Pure logic of x7_pd --level A --gains KEY=VALUE[,KEY=VALUE...], kept out
// of the app so that it is unit tested: the list's parsing, the option's
// bounds (rtctrl::arm::tuning::arm_pd::kGainLimits) and the refusals that
// depend on the run's kind (a hold or a step, or a --track run). The keys
// set candidate A's figures for one run (the joint then runs with its own
// gains): kp [Nm/rad], kd [Nm s/rad], cap [Nm] (the bound on the feedback
// torque), ff_friction [Nm] (the track feedforward's friction level),
// effort [Nm] (the track's bound on feedback and feedforward together), and
// ff_lift and ff_lower (the friction level's share of the joint's gravity
// term while the reference lifts and while it lowers, dimensionless; on the
// four large joints only); a key not given keeps the joint's row of
// arm_pd::kJoints (which has no load share: 0). The refusals that depend
// on the command line alone (the option given twice or with no value, at a
// ladder level or with --breakaway) are the app's.
#pragma once

#include <cstddef>
#include <cstdio>
#include <string>

#include "common/x7_common.hpp"
#include "rtctrl/arm/crane_x7_tuning.hpp"

namespace x7::gravity {

// The option's keys, in the order the messages and the console list them.
enum PdGainKey : int {
  kGainKp = 0,
  kGainKd,
  kGainCap,
  kGainFfFriction,
  kGainEffort,
  kGainFfLift,
  kGainFfLower,
  kGainKeyCount
};
inline constexpr const char* kPdGainKeyNames[kGainKeyCount] = {
    "kp", "kd", "cap", "ff_friction", "effort", "ff_lift", "ff_lower"};
// The keys' units; the two load shares have none.
inline constexpr const char* kPdGainKeyUnits[kGainKeyCount] = {
    "Nm/rad", "Nm s/rad", "Nm", "Nm", "Nm", "", ""};

// One run's figures: the values in force (a given key's value, else the
// joint's row of arm_pd::kJoints) and which keys were given.
struct PdGains {
  double value[kGainKeyCount] = {};
  bool given[kGainKeyCount] = {};
  double kp() const { return value[kGainKp]; }
  double kd() const { return value[kGainKd]; }
  double capNm() const { return value[kGainCap]; }
  double ffFrictionNm() const { return value[kGainFfFriction]; }
  double effortNm() const { return value[kGainEffort]; }
  double ffLoadLift() const { return value[kGainFfLift]; }
  double ffLoadLower() const { return value[kGainFfLower]; }
};

// The joint's candidate A figures, as kJoints has them, in PdGainKey order
// (none given); the load shares, which kJoints does not have, are 0. Joint
// 0..arm_pd::kJointCount-1.
inline PdGains pdTableGains(int joint) {
  const rtctrl::arm::tuning::arm_pd::Joint& row =
      rtctrl::arm::tuning::arm_pd::kJoints[joint];
  PdGains g;
  g.value[kGainKp] = row.candidate_a.kp;
  g.value[kGainKd] = row.candidate_a.kd;
  g.value[kGainCap] = row.candidate_a_cap_nm;
  g.value[kGainFfFriction] = row.track_ff_friction_nm;
  g.value[kGainEffort] = row.track_effort_limit_nm;
  g.value[kGainFfLift] = 0.0;
  g.value[kGainFfLower] = 0.0;
  return g;
}

// x as the "# pd:" and "# track:" lines print it (%.9g), read back: a
// given value is taken to nine significant digits, so that the log carries
// exactly the value in force and a value that prints as the table's is the
// table's.
inline double pdGainAsLogged(double x) {
  char text[64];
  std::snprintf(text, sizeof text, "%.9g", x);
  double back = 0.0;
  return x7::parseStrictDouble(text, &back) ? back : x;
}

// " Nm" for a key with a unit, "" for one without.
inline std::string pdGainUnitSuffix(int key) {
  const char* unit = kPdGainKeyUnits[key];
  return *unit == '\0' ? std::string() : std::string(" ") + unit;
}

// x7_pd --level A --gains `list` on arm joint `joint` (0..6, named
// `joint_name` in the messages), in a --track run or not. On success the
// values in force are in *out and the result is true; otherwise *why holds
// the refusal's one line (no newline) and the result is false. Refused, in
// this order: a joint outside 0..6; an empty list; an item without '='
// (an empty item too); an unknown key; a key given twice; a value that is
// not a finite number; ff_friction, effort, ff_lift or ff_lower outside a
// --track run; ff_lift or ff_lower on a joint that does not offer them
// (kGainLimits' ff_load_offered: the three small joints); a value outside
// the joint's bounds (kGainLimits, inclusive; effort's lower bound is the
// cap in force, checked next); in a --track run an effort limit in force
// below the cap in force; a list whose every value is the table's.
inline bool parsePdGains(const std::string& list, int joint,
                         const char* joint_name, bool track, PdGains* out,
                         std::string* why) {
  namespace arm_pd = rtctrl::arm::tuning::arm_pd;
  const std::string keys =
      "the keys are kp, kd, cap, ff_friction, effort, ff_lift and ff_lower";
  if (joint < 0 || joint >= arm_pd::kJointCount) {
    *why = "x7_pd --gains: joint " + std::to_string(joint) +
           " is not an arm joint (0..6)";
    return false;
  }
  if (list.empty()) {
    *why = "x7_pd --gains: the list is empty (give KEY=VALUE[,KEY=VALUE...]; " +
           keys + ")";
    return false;
  }
  PdGains g = pdTableGains(joint);
  std::string text[kGainKeyCount];
  std::size_t begin = 0;
  while (true) {
    const std::size_t comma = list.find(',', begin);
    const std::string item = list.substr(
        begin, comma == std::string::npos ? std::string::npos : comma - begin);
    const std::size_t eq = item.find('=');
    if (eq == std::string::npos) {
      *why = "x7_pd --gains: the item \"" + item +
             "\" is not KEY=VALUE (no '=')";
      return false;
    }
    const std::string key = item.substr(0, eq);
    const std::string value = item.substr(eq + 1);
    int k = 0;
    while (k < kGainKeyCount && key != kPdGainKeyNames[k]) ++k;
    if (k == kGainKeyCount) {
      *why = "x7_pd --gains: unknown key \"" + key + "\" (" + keys + ")";
      return false;
    }
    if (g.given[k]) {
      *why = "x7_pd --gains: the key " + key + " is given more than once";
      return false;
    }
    double v = 0.0;
    if (!x7::parseStrictDouble(value.c_str(), &v)) {
      *why = "x7_pd --gains: " + item + " is not a finite number";
      return false;
    }
    g.given[k] = true;
    g.value[k] = v;
    text[k] = item;
    if (comma == std::string::npos) break;
    begin = comma + 1;
  }
  if (!track && g.given[kGainFfFriction]) {
    *why = "x7_pd --gains: ff_friction applies to --track only (the track "
           "feedforward's friction level)";
    return false;
  }
  if (!track && g.given[kGainEffort]) {
    *why = "x7_pd --gains: effort applies to --track only (the track's bound "
           "on feedback and feedforward together)";
    return false;
  }
  if (!track && g.given[kGainFfLift]) {
    *why = "x7_pd --gains: ff_lift applies to --track only (the track "
           "feedforward friction level's share of the gravity term while the "
           "reference lifts)";
    return false;
  }
  if (!track && g.given[kGainFfLower]) {
    *why = "x7_pd --gains: ff_lower applies to --track only (the track "
           "feedforward friction level's share of the gravity term while the "
           "reference lowers)";
    return false;
  }
  const arm_pd::GainLimits& lim = arm_pd::kGainLimits[joint];
  for (const int k : {kGainFfLift, kGainFfLower}) {
    if (!g.given[k] || lim.ff_load_offered) continue;
    *why = std::string("x7_pd --gains: ") + kPdGainKeyNames[k] +
           " is not offered on the " + joint_name +
           " (the friction level's share of the gravity term is offered on "
           "the shoulder pan, the shoulder tilt, the upper-arm twist and the "
           "elbow only)";
    return false;
  }
  const double lo[kGainKeyCount] = {lim.kp_min, lim.kd_min, lim.cap_min_nm,
                                    lim.ff_friction_min_nm, 0.0, 0.0, 0.0};
  const double hi[kGainKeyCount] = {
      lim.kp_max,        lim.kd_max,      lim.cap_max_nm, lim.ff_friction_max_nm,
      lim.effort_max_nm, lim.ff_load_max, lim.ff_load_max};
  for (int k = 0; k < kGainKeyCount; ++k) {
    if (!g.given[k]) continue;
    const double v = g.value[k];
    char range[128];
    if (k == kGainEffort) {
      if (v <= hi[k]) continue;
      std::snprintf(range, sizeof range, "at most %g%s (and at least the cap)",
                    hi[k], pdGainUnitSuffix(k).c_str());
    } else {
      if (v >= lo[k] && v <= hi[k]) continue;
      std::snprintf(range, sizeof range, "%g to %g%s", lo[k], hi[k],
                    pdGainUnitSuffix(k).c_str());
    }
    *why = "x7_pd --gains: " + text[k] + " is outside the " + joint_name +
           "'s allowed range, " + range;
    return false;
  }
  for (int k = 0; k < kGainKeyCount; ++k) {
    if (g.given[k]) g.value[k] = pdGainAsLogged(g.value[k]);
  }
  if (track && g.effortNm() < g.capNm()) {
    char line[320];
    const char* effort_from = g.given[kGainEffort] ? "given" : "candidate A's";
    const char* cap_from = g.given[kGainCap] ? "given" : "candidate A's";
    std::snprintf(line, sizeof line,
                  "x7_pd --gains: the track's effort limit %g Nm (%s) is below "
                  "the cap %g Nm (%s); give %s, at least the cap and at most "
                  "%g Nm",
                  g.effortNm(), effort_from, g.capNm(), cap_from,
                  g.given[kGainEffort] ? "an effort" : "effort too",
                  lim.effort_max_nm);
    *why = line;
    return false;
  }
  const PdGains table = pdTableGains(joint);
  bool changes = false;
  std::string same;
  for (int k = 0; k < kGainKeyCount; ++k) {
    if (!g.given[k]) continue;
    if (g.value[k] != table.value[k]) changes = true;
    char item[64];
    std::snprintf(item, sizeof item, "%s%s=%g", same.empty() ? "" : ", ",
                  kPdGainKeyNames[k], table.value[k]);
    same += item;
  }
  if (!changes) {
    *why = "x7_pd --gains: every value given is candidate A's on the " +
           std::string(joint_name) + " (" + same +
           "): the option must change something";
    return false;
  }
  *out = g;
  return true;
}

// The keys `run` gave, in PdGainKey order with the console's names and
// units, at the values of `shown`: the run's own (shown = run), "Kp 12
// Nm/rad, Kd 0.3 Nm s/rad, cap 1.5 Nm", or the table's they replace
// (shown = pdTableGains), "Kp 8 Nm/rad, Kd 0.25 Nm s/rad, cap 1 Nm". Each
// value as %g (the log's %.9g to six digits); a load share has no unit
// ("friction load share lifting 0.33"). Empty when no key is given.
inline std::string pdGainsText(const PdGains& run, const PdGains& shown) {
  static constexpr const char* kLabels[kGainKeyCount] = {
      "Kp", "Kd", "cap", "friction feedforward", "effort limit",
      "friction load share lifting", "friction load share lowering"};
  std::string out;
  for (int k = 0; k < kGainKeyCount; ++k) {
    if (!run.given[k]) continue;
    char item[96];
    std::snprintf(item, sizeof item, "%s%s %g%s", out.empty() ? "" : ", ",
                  kLabels[k], shown.value[k], pdGainUnitSuffix(k).c_str());
    out += item;
  }
  return out;
}

}  // namespace x7::gravity
