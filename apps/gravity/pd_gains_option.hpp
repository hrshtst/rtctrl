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
// With --joint all (every arm joint under the PD) each --gains value names
// its joint, NAME:KEY=VALUE[,KEY=VALUE...], and the list after the ':' is
// parsed as with one joint (parsePdGainsAll).
#pragma once

#include <cstddef>
#include <cstdio>
#include <string>
#include <vector>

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

// Where a NAME: prefix at the start of `value` ends (--joint all's form,
// NAME:KEY=VALUE[,KEY=VALUE...]): the position of its ':', or npos when
// the value has none. A ':' after the first '=' or ',' is not a prefix: it
// is part of an item, and refused with the item as before.
inline std::size_t pdGainsPrefixEnd(const std::string& value) {
  const std::size_t colon = value.find(':');
  if (colon == std::string::npos) return std::string::npos;
  const std::size_t item = value.find_first_of("=,");
  return item < colon ? std::string::npos : colon;
}

// x7_pd --level A --gains `list` on arm joint `joint` (0..6, named
// `joint_name` in the messages), in a --track run or not. On success the
// values in force are in *out and the result is true; otherwise *why holds
// the refusal's one line (no newline) and the result is false. Refused, in
// this order: a joint outside 0..6; an empty list; a list that starts with
// a NAME: prefix (pdGainsPrefixEnd: --joint all's form, not one joint's);
// an item without '=' (an empty item too); an unknown key; a key given
// twice; a value that is not a finite number; ff_friction, effort,
// ff_lift or ff_lower outside a --track run; ff_lift or ff_lower on a
// joint that does not offer them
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
  const std::size_t prefix = pdGainsPrefixEnd(list);
  if (prefix != std::string::npos) {
    *why = "x7_pd --gains: \"" + list + "\" starts with \"" +
           list.substr(0, prefix + 1) +
           "\", a NAME: prefix, which belongs to --joint all; with --joint " +
           joint_name + " give KEY=VALUE[,KEY=VALUE...] for the " +
           joint_name + " alone";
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

// One of --joint's values and its canonical arm joint (0..6). The names
// are the app's (kPdJointSpecs); parsePdGainsAll takes them as a table so
// that this header does not keep a second copy.
struct PdJointName {
  const char* name;
  int joint;
};

// A --joint all run's figures, per canonical arm joint: the values in force
// (the joint's own where a --gains value named it, else its row of
// arm_pd::kJoints, pdTableGains) and whether the run set its own figures.
struct PdGainsAll {
  PdGains gains[rtctrl::arm::tuning::arm_pd::kJointCount];
  bool own[rtctrl::arm::tuning::arm_pd::kJointCount] = {};
};

// x7_pd --joint all --level A: the --gains values as given (`values`, in
// command-line order; none when the option was not given), each
// NAME:KEY=VALUE[,KEY=VALUE...] with NAME one of `names` (`name_count`
// entries), in a --track run or not. On success *out holds every arm
// joint's figures and the result is true; otherwise *why holds the
// refusal's one line (no newline), *out is untouched and the result is
// false. Each value in turn is refused: without a NAME: prefix
// (pdGainsPrefixEnd); with a NAME not in `names`; with nothing after the
// ':'; with a second NAME: prefix after the first; naming a joint an
// earlier value named; with ff_lift or ff_lower among its keys, on any
// joint and in any run (the load shares are offered with one joint under
// the PD only); and then as parsePdGains refuses the list after the ':' on
// that joint (the same keys, bounds and order), its message naming the
// joint. A joint no value names keeps its table row.
inline bool parsePdGainsAll(const std::vector<std::string>& values,
                            const PdJointName* names, int name_count,
                            bool track, PdGainsAll* out, std::string* why) {
  namespace arm_pd = rtctrl::arm::tuning::arm_pd;
  std::string known;
  for (int n = 0; n < name_count; ++n) {
    if (n > 0) known += n == name_count - 1 ? " or " : ", ";
    known += names[n].name;
  }
  const std::string form =
      "with --joint all each --gains is NAME:KEY=VALUE[,KEY=VALUE...]";
  PdGainsAll all;
  for (int j = 0; j < arm_pd::kJointCount; ++j) all.gains[j] = pdTableGains(j);
  // the value that named each joint, for a second one's refusal
  const std::string* named_by[arm_pd::kJointCount] = {};
  for (const std::string& value : values) {
    const std::size_t colon = pdGainsPrefixEnd(value);
    if (colon == std::string::npos) {
      *why = "x7_pd --gains: \"" + value + "\" names no joint: " + form +
             ", NAME one of " + known;
      return false;
    }
    const std::string name = value.substr(0, colon);
    const std::string list = value.substr(colon + 1);
    int n = 0;
    while (n < name_count && name != names[n].name) ++n;
    if (n == name_count) {
      *why = "x7_pd --gains: \"" + value + "\" names no arm joint (\"" + name +
             "\"): " + form + ", NAME one of " + known;
      return false;
    }
    if (list.empty()) {
      *why = "x7_pd --gains: \"" + value +
             "\" gives no keys after the joint's name: " + form;
      return false;
    }
    if (pdGainsPrefixEnd(list) != std::string::npos) {
      *why = "x7_pd --gains: \"" + value +
             "\" has more than one NAME: prefix: " + form +
             ", one joint and its keys";
      return false;
    }
    const int joint = names[n].joint;
    if (joint < 0 || joint >= arm_pd::kJointCount) {
      *why = "x7_pd --gains: the name " + name + " stands for joint " +
             std::to_string(joint) + ", not an arm joint (0..6)";
      return false;
    }
    if (named_by[joint] != nullptr) {
      *why = "x7_pd --gains: the " + name +
             " is named by more than one --gains (\"" + *named_by[joint] +
             "\" and \"" + value + "\"); give its keys in one value";
      return false;
    }
    named_by[joint] = &value;
    const std::string on = "x7_pd --gains on the " + name + ": ";
    // The load shares, before parsePdGains's own refusals of them (outside
    // a --track run, on a small joint): not offered here on any joint. An
    // item without '=' is left to parsePdGains.
    bool share[kGainKeyCount] = {};
    std::size_t begin = 0;
    while (true) {
      const std::size_t comma = list.find(',', begin);
      const std::string item = list.substr(
          begin,
          comma == std::string::npos ? std::string::npos : comma - begin);
      const std::size_t eq = item.find('=');
      if (eq != std::string::npos) {
        const std::string key = item.substr(0, eq);
        for (const int k : {kGainFfLift, kGainFfLower}) {
          if (key == kPdGainKeyNames[k]) share[k] = true;
        }
      }
      if (comma == std::string::npos) break;
      begin = comma + 1;
    }
    for (const int k : {kGainFfLift, kGainFfLower}) {
      if (!share[k]) continue;
      *why = on + kPdGainKeyNames[k] +
             " is not offered with --joint all (the friction level's share "
             "of the gravity term, ff_lift and ff_lower, is offered with one "
             "joint under the PD, --joint NAME, only)";
      return false;
    }
    std::string reason;
    if (!parsePdGains(list, joint, names[n].name, track, &all.gains[joint],
                      &reason)) {
      // parsePdGains's line without its own head, after one naming the joint
      const std::string head = "x7_pd --gains: ";
      if (reason.compare(0, head.size(), head) == 0) {
        reason.erase(0, head.size());
      }
      *why = on + reason;
      return false;
    }
    all.own[joint] = true;
  }
  *out = all;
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
