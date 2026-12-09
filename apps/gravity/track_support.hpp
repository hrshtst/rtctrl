// Pure logic of x7_pd --track (candidate A following a recorded motion on
// one arm joint or on several, JointPd::startTrack), kept out of the app so
// that it is unit tested: the motion's column on a 1 ms grid and the
// refusals before any bus contact (soft limits with their clearance, the
// reference speed against the speed stop, the evaluation window), the home
// move's duration and the decision at the release marker (for one joint,
// and for several moving home together), and the SHA-256 the log's
// "# track:" line records of the motion's file (its path or name never).
#pragma once

#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <string>
#include <system_error>

#include "rtctrl/arm/crane_x7_tuning.hpp"
#include "rtctrl/model/trajectory.hpp"
#include "rtctrl/model/zvector.hpp"

namespace x7::gravity {

// ---------------------------------------------------------------- SHA-256

// SHA-256 (FIPS 180-4), fed in pieces of any size.
class Sha256 {
 public:
  void update(const void* data, std::size_t n) {
    const auto* p = static_cast<const unsigned char*>(data);
    length_ += static_cast<std::uint64_t>(n);
    while (n > 0) {
      const std::size_t take = std::min(n, block_.size() - used_);
      std::copy(p, p + take, block_.begin() + static_cast<long>(used_));
      used_ += take;
      p += take;
      n -= take;
      if (used_ == block_.size()) {
        compress();
        used_ = 0;
      }
    }
  }

  // The digest; the object is spent afterwards.
  std::array<std::uint8_t, 32> finish() {
    const std::uint64_t bits = length_ * 8;
    const unsigned char one = 0x80;
    update(&one, 1);
    const unsigned char zero = 0;
    while (used_ != 56) update(&zero, 1);
    unsigned char tail[8];
    for (int i = 0; i < 8; ++i) {
      tail[i] = static_cast<unsigned char>(bits >> (56 - 8 * i));
    }
    update(tail, 8);
    std::array<std::uint8_t, 32> out{};
    for (int i = 0; i < 8; ++i) {
      for (int b = 0; b < 4; ++b) {
        out[4 * i + b] = static_cast<std::uint8_t>(h_[i] >> (24 - 8 * b));
      }
    }
    return out;
  }

  static std::string hex(const std::array<std::uint8_t, 32>& digest) {
    static const char kDigits[] = "0123456789abcdef";
    std::string out;
    out.reserve(64);
    for (std::uint8_t byte : digest) {
      out.push_back(kDigits[byte >> 4]);
      out.push_back(kDigits[byte & 0x0f]);
    }
    return out;
  }

 private:
  static std::uint32_t rotr(std::uint32_t x, int n) {
    return (x >> n) | (x << (32 - n));
  }

  void compress() {
    static constexpr std::uint32_t kK[64] = {
        0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b,
        0x59f111f1, 0x923f82a4, 0xab1c5ed5, 0xd807aa98, 0x12835b01,
        0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe, 0x9bdc06a7,
        0xc19bf174, 0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc,
        0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da, 0x983e5152,
        0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147,
        0x06ca6351, 0x14292967, 0x27b70a85, 0x2e1b2138, 0x4d2c6dfc,
        0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85,
        0xa2bfe8a1, 0xa81a664b, 0xc24b8b70, 0xc76c51a3, 0xd192e819,
        0xd6990624, 0xf40e3585, 0x106aa070, 0x19a4c116, 0x1e376c08,
        0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f,
        0x682e6ff3, 0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208,
        0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2};
    std::uint32_t w[64];
    for (int i = 0; i < 16; ++i) {
      w[i] = (static_cast<std::uint32_t>(block_[4 * i]) << 24) |
             (static_cast<std::uint32_t>(block_[4 * i + 1]) << 16) |
             (static_cast<std::uint32_t>(block_[4 * i + 2]) << 8) |
             static_cast<std::uint32_t>(block_[4 * i + 3]);
    }
    for (int i = 16; i < 64; ++i) {
      const std::uint32_t s0 =
          rotr(w[i - 15], 7) ^ rotr(w[i - 15], 18) ^ (w[i - 15] >> 3);
      const std::uint32_t s1 =
          rotr(w[i - 2], 17) ^ rotr(w[i - 2], 19) ^ (w[i - 2] >> 10);
      w[i] = w[i - 16] + s0 + w[i - 7] + s1;
    }
    std::uint32_t a = h_[0], b = h_[1], c = h_[2], d = h_[3];
    std::uint32_t e = h_[4], f = h_[5], g = h_[6], h = h_[7];
    for (int i = 0; i < 64; ++i) {
      const std::uint32_t s1 = rotr(e, 6) ^ rotr(e, 11) ^ rotr(e, 25);
      const std::uint32_t ch = (e & f) ^ (~e & g);
      const std::uint32_t t1 = h + s1 + ch + kK[i] + w[i];
      const std::uint32_t s0 = rotr(a, 2) ^ rotr(a, 13) ^ rotr(a, 22);
      const std::uint32_t maj = (a & b) ^ (a & c) ^ (b & c);
      const std::uint32_t t2 = s0 + maj;
      h = g;
      g = f;
      f = e;
      e = d + t1;
      d = c;
      c = b;
      b = a;
      a = t1 + t2;
    }
    h_[0] += a;
    h_[1] += b;
    h_[2] += c;
    h_[3] += d;
    h_[4] += e;
    h_[5] += f;
    h_[6] += g;
    h_[7] += h;
  }

  std::array<std::uint32_t, 8> h_ = {0x6a09e667, 0xbb67ae85, 0x3c6ef372,
                                     0xa54ff53a, 0x510e527f, 0x9b05688c,
                                     0x1f83d9ab, 0x5be0cd19};
  std::array<unsigned char, 64> block_{};
  std::size_t used_ = 0;
  std::uint64_t length_ = 0;
};

// The SHA-256 of n bytes, as 64 lowercase hex digits.
inline std::string sha256Hex(const void* data, std::size_t n) {
  Sha256 sha;
  sha.update(data, n);
  return Sha256::hex(sha.finish());
}

// The SHA-256 of the file's bytes into *hex; false (and *hex untouched)
// when it cannot be opened or read to its end.
inline bool sha256OfFile(const std::string& path, std::string* hex) {
  std::ifstream in(path, std::ios::binary);
  if (!in) return false;
  Sha256 sha;
  char buf[65536];
  while (in) {
    in.read(buf, sizeof buf);
    const std::streamsize got = in.gcount();
    if (got > 0) sha.update(buf, static_cast<std::size_t>(got));
  }
  if (!in.eof()) return false;  // a read error, not the end of the file
  *hex = Sha256::hex(sha.finish());
  return true;
}

// ------------------------------------------------------- numbers as text

// The shortest decimal text that reads back as exactly v (so that a
// refusal's figure, typed back as an option's value, is the figure the
// check compared).
inline std::string shortestText(double v) {
  char buf[64];
  const std::to_chars_result r = std::to_chars(buf, buf + sizeof buf, v);
  if (r.ec != std::errc()) return "nan";
  return std::string(buf, r.ptr);
}

// ----------------------------------------------------- the track's times

// The home move's shortest duration [s]: JointPd's floor on a move's leg
// (JointPd::kMinMoveLegS, private there), repeated here.
inline constexpr double kTrackHomeMinS = 0.2;

// The home move's duration [s] for a distance of `distance` [rad] from the
// anchor to the motion's first frame (the defaults are every joint's: the
// track's procedure settings are shared, crane_x7_tuning.hpp's arm_pd):
// JointPd::startTrack's formula for
// one enabled joint, term by term in its order (so the result is the same
// number JointPd::trackHomeDuration() reports),
//
//   T = max(0.2 s, max(15/8 d / peak_speed, sqrt(10/sqrt(3) d / peak_accel)))
inline double trackHomeDurationS(
    double distance,
    double peak_speed = rtctrl::arm::tuning::elbow_pd::kTrackHomePeakSpeed,
    double peak_accel = rtctrl::arm::tuning::elbow_pd::kTrackHomePeakAccel) {
  const double d = std::fabs(distance);
  double T = kTrackHomeMinS;
  const double by_speed = (15.0 / 8.0) * d / peak_speed;
  const double by_accel = std::sqrt((10.0 / std::sqrt(3.0)) * d / peak_accel);
  T = std::max(T, std::max(by_speed, by_accel));
  return T;
}

// The common home move's duration [s] when `count` joints move home
// together, each `distances[i]` [rad] from its anchor to the motion's first
// frame: JointPd::startTrack's for several enabled joints, the longest of
// the joints' own durations (trackHomeDurationS each, with the same peak
// speed and acceleration) and never under the floor. A maximum rounds
// nothing, so the result is the same number JointPd::trackHomeDuration()
// reports. With no joint, the floor.
inline double trackCommonHomeDurationS(
    const double* distances, int count,
    double peak_speed = rtctrl::arm::tuning::elbow_pd::kTrackHomePeakSpeed,
    double peak_accel = rtctrl::arm::tuning::elbow_pd::kTrackHomePeakAccel) {
  double T = kTrackHomeMinS;
  for (int i = 0; i < count; ++i) {
    T = std::max(T, trackHomeDurationS(distances[i], peak_speed, peak_accel));
  }
  return T;
}

// The evaluation window a track needs [s], from the release marker: the
// wait before the home move, the home move (home_s), the rest on the first
// frame, the motion (motion_s) and the tail after it, added in that order.
// The CLI's check uses the shortest home move (kTrackHomeMinS), the marker's
// the one the release posture needs.
inline double trackNeededWindowS(double home_s, double motion_s) {
  namespace e = rtctrl::arm::tuning::elbow_pd;
  return e::kTrackStartDelayS + home_s + e::kTrackHomeRestS + motion_s +
         e::kTrackTailS;
}

// The decision at the release marker (x7_pd's engaging cycle), given the
// anchor the PD just took, the joint's soft limits [lo, hi], the motion's
// first frame, its duration and the run's evaluation window: refused 1 with
// the anchor outside [lo, hi] (or not a number), refused 2 when the track
// does not fit in the window (trackNeededWindowS with this home move),
// refused 0 otherwise. The home move's distance, duration and the window it
// needs are filled whenever the anchor is inside.
struct TrackStartDecision {
  int refused = 0;
  double distance = 0.0;  // [rad] first - anchor, signed
  double home_s = 0.0;    // [s] trackHomeDurationS
  double needed_s = 0.0;  // [s] trackNeededWindowS
  // decideCommonTrackStart's only (-1 from decideTrackStart): with refused
  // 1 the joint whose anchor is outside its limits; otherwise the joint
  // whose home move is the longest, which `distance` is of. Each an index
  // into the joints decided on.
  int joint = -1;
  int home_joint = -1;
};

inline TrackStartDecision decideTrackStart(double anchor, double lo,
                                           double hi, double first,
                                           double motion_s, double window_s) {
  TrackStartDecision out;
  if (!(anchor >= lo && anchor <= hi)) {
    out.refused = 1;
    return out;
  }
  out.distance = first - anchor;
  out.home_s = trackHomeDurationS(out.distance);
  out.needed_s = trackNeededWindowS(out.home_s, motion_s);
  if (!(out.needed_s <= window_s)) out.refused = 2;
  return out;
}

// One joint of a track on several joints, at the release marker: the
// anchor the PD just took, the joint's soft limits [lo, hi] and the
// motion's first frame for it [rad].
struct TrackJointStart {
  double anchor = 0.0;
  double lo = 0.0;
  double hi = 0.0;
  double first = 0.0;
};

// The decision at the release marker for a track on `count` joints together
// (x7_pd --joint all): refused 1 at the first joint whose anchor is outside
// its limits by decideTrackStart's rule (joint is its index, nothing else
// is filled), or with no joint at all (joint -1); otherwise the common home
// move (the longest of the joints' own, trackCommonHomeDurationS over every
// joint's distance) and the window it needs (trackNeededWindowS), refused 2
// when the track does not fit in the window, 0 otherwise. home_joint and
// distance are then the longest move's joint (the first of the farthest)
// and its signed distance.
inline TrackStartDecision decideCommonTrackStart(const TrackJointStart* joints,
                                                 int count, double motion_s,
                                                 double window_s) {
  TrackStartDecision out;
  if (count < 1) {
    out.refused = 1;
    return out;
  }
  out.home_s = kTrackHomeMinS;
  out.home_joint = 0;
  for (int i = 0; i < count; ++i) {
    const TrackJointStart& j = joints[i];
    // the single joint's decision: its rule on the anchor, its distance and
    // its own home move (its window is decided below, on the common move)
    const TrackStartDecision one =
        decideTrackStart(j.anchor, j.lo, j.hi, j.first, motion_s, window_s);
    if (one.refused == 1) {
      TrackStartDecision refused;
      refused.refused = 1;
      refused.joint = i;
      return refused;
    }
    out.home_s = std::max(out.home_s, one.home_s);
    if (std::fabs(one.distance) > std::fabs(out.distance)) {
      out.distance = one.distance;
      out.home_joint = i;
    }
  }
  out.needed_s = trackNeededWindowS(out.home_s, motion_s);
  if (!(out.needed_s <= window_s)) out.refused = 2;
  return out;
}

// ------------------------------------------------- the motion's column

// The grid the motion's column is checked on [s].
inline constexpr double kTrackCheckGridS = 1e-3;

// One joint's column of a motion, sampled at k x grid_s for k = 0, 1, ...
// up to its duration, and at the duration itself: its first and last value,
// its range, and its peak speed and acceleration in magnitude.
struct TrackColumn {
  double duration_s = 0.0;
  double first_rad = 0.0;
  double last_rad = 0.0;
  double min_rad = 0.0;
  double max_rad = 0.0;
  double peak_speed_rad_s = 0.0;
  double peak_accel_rad_s2 = 0.0;
  long samples = 0;
  // a sample that was not a number (position, rate or acceleration)
  bool finite = true;
};

inline TrackColumn trackColumn(const rtctrl::model::Trajectory& motion,
                               int joint,
                               double grid_s = kTrackCheckGridS) {
  TrackColumn c;
  c.duration_s = motion.duration();
  const int n = motion.size();
  rtctrl::model::ZVector q(n), dq(n), ddq(n);
  const long steps =
      std::max(1L, static_cast<long>(std::ceil(c.duration_s / grid_s)));
  for (long k = 0; k <= steps; ++k) {
    const double t = std::min(static_cast<double>(k) * grid_s, c.duration_s);
    motion.sample(t, q.get(), dq.get(), ddq.get());
    const double p = q[joint], v = dq[joint], a = ddq[joint];
    if (!std::isfinite(p) || !std::isfinite(v) || !std::isfinite(a)) {
      c.finite = false;
    }
    if (k == 0) {
      c.first_rad = p;
      c.min_rad = p;
      c.max_rad = p;
    }
    c.last_rad = p;
    c.min_rad = std::min(c.min_rad, p);
    c.max_rad = std::max(c.max_rad, p);
    c.peak_speed_rad_s = std::max(c.peak_speed_rad_s, std::fabs(v));
    c.peak_accel_rad_s2 = std::max(c.peak_accel_rad_s2, std::fabs(a));
    ++c.samples;
  }
  return c;
}

// -------------------------------------------------- refusals before a run

inline double trackDegrees(double rad) { return rad * 180.0 / M_PI; }

// Every position of the column within [lo + clearance, hi - clearance]
// (exactly on a bound is inside): "" when it is, otherwise why not, naming
// the joint (x7_pd's --joint name: "elbow", "pan", ...), the figure and the
// bound. `limits` names where lo and hi come from (the model's joint limits
// before any bus contact, the servo's after its activation).
inline std::string trackClearanceRefusal(const TrackColumn& c, double lo,
                                         double hi, double clearance,
                                         const char* limits,
                                         const char* joint) {
  char buf[400];
  if (!c.finite) {
    std::snprintf(buf, sizeof buf,
                  "the motion gives the %s a value that is not a number",
                  joint);
    return buf;
  }
  const double low = lo + clearance;
  const double high = hi - clearance;
  if (!(c.min_rad >= low)) {
    std::snprintf(buf, sizeof buf,
                  "the motion takes the %s to %.2f degrees (%.4f rad), "
                  "below %.2f degrees (%.4f rad): its lower limit of %.2f "
                  "degrees (%s) plus the %.0f degrees of clearance a track "
                  "keeps",
                  joint, trackDegrees(c.min_rad), c.min_rad, trackDegrees(low),
                  low, trackDegrees(lo), limits, trackDegrees(clearance));
    return buf;
  }
  if (!(c.max_rad <= high)) {
    std::snprintf(buf, sizeof buf,
                  "the motion takes the %s to %.2f degrees (%.4f rad), "
                  "above %.2f degrees (%.4f rad): its upper limit of %.2f "
                  "degrees (%s) less the %.0f degrees of clearance a track "
                  "keeps",
                  joint, trackDegrees(c.max_rad), c.max_rad,
                  trackDegrees(high), high, trackDegrees(hi), limits,
                  trackDegrees(clearance));
    return buf;
  }
  return "";
}

// The column's peak reference speed at most half the speed stop: "" when it
// is, otherwise why not, naming the joint (as above), the figure and the
// bound.
inline std::string trackSpeedRefusal(const TrackColumn& c,
                                     double speed_stop_rad_s,
                                     const char* joint) {
  const double bound = 0.5 * speed_stop_rad_s;
  if (c.peak_speed_rad_s <= bound) return "";
  char buf[256];
  std::snprintf(buf, sizeof buf,
                "the motion's peak %s speed is %.4f rad/s, above %.4f "
                "rad/s: half the speed stop of %g rad/s",
                joint, c.peak_speed_rad_s, bound, speed_stop_rad_s);
  return buf;
}

}  // namespace x7::gravity
