// x7_pd --track's support (candidate A following a recorded motion on one
// arm joint or on several, JointPd::startTrack): the SHA-256 the log's
// "# track:" line records of the motion's file (its path or name never),
// kept out of the app so that it is unit tested. The track's pure logic
// (the motion's column on a 1 ms grid, the refusals before any bus contact,
// the home move's duration and the decision at the release marker) is
// library code, rtctrl/arm/track_start.hpp, re-exported below into
// x7::gravity.
#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <fstream>
#include <string>

#include "rtctrl/arm/track_start.hpp"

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

// ----------------------------------------- the track's pre-checks (library)

// The track's pre-checks and start decision are library code
// (rtctrl/arm/track_start.hpp, namespace rtctrl::arm, where each is
// described); the using-declarations keep their x7::gravity names working.
using rtctrl::arm::decideCommonTrackStart;
using rtctrl::arm::decideTrackStart;
using rtctrl::arm::kTrackCheckGridS;
using rtctrl::arm::kTrackHomeMinS;
using rtctrl::arm::shortestText;
using rtctrl::arm::trackClearanceRefusal;
using rtctrl::arm::TrackColumn;
using rtctrl::arm::trackColumn;
using rtctrl::arm::trackCommonHomeDurationS;
using rtctrl::arm::trackDegrees;
using rtctrl::arm::trackHomeDurationS;
using rtctrl::arm::TrackJointStart;
using rtctrl::arm::trackNeededWindowS;
using rtctrl::arm::trackSpeedRefusal;
using rtctrl::arm::TrackStartDecision;

}  // namespace x7::gravity
