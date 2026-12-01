#pragma once

#include <cstdint>
#include <string>

namespace rtctrl::dxl {

// Status-packet error codes (Protocol 2.0).
inline constexpr std::uint8_t kErrNone = 0x00;
inline constexpr std::uint8_t kErrResultFail = 0x01;
inline constexpr std::uint8_t kErrInstruction = 0x02;
inline constexpr std::uint8_t kErrCrc = 0x03;
inline constexpr std::uint8_t kErrDataRange = 0x04;
inline constexpr std::uint8_t kErrDataLength = 0x05;
inline constexpr std::uint8_t kErrDataLimit = 0x06;
inline constexpr std::uint8_t kErrAccess = 0x07;

// rtctrl's own `comm` code, outside the SDK's COMM_* range: the
// transaction was refused before anything was sent, because its owner
// inhibited transmissions (CraneX7::requestQuiesce).
inline constexpr int kCommTransmitInhibited = -9001;
// The transport cannot perform this transaction (the SDK's
// COMM_NOT_AVAILABLE): nothing was sent.
inline constexpr int kCommNotAvailable = -9000;

// Outcome of one bus transaction: `comm` is the SDK COMM_* code (0 =
// COMM_SUCCESS) and `error` the status-packet error field.
struct IoResult {
  int comm = 0;
  std::uint8_t error = kErrNone;
  bool ok() const { return comm == 0 && error == kErrNone; }
};

// What a failed transaction was, for an error message an operator reads:
// whether the servo stayed silent, answered garbled, or answered with an
// error, and the raw codes. A servo that does not answer in time and one
// that refuses a write are different faults, and "write failed" alone
// does not tell them apart (2026-12-01: seven launches failed in the
// setup writes with no way to say which it was). "ok" for a success.
inline std::string describeFailure(const IoResult& r) {
  if (r.comm != 0) {
    const char* what = "communication failed";
    switch (r.comm) {
      case -1000: what = "port busy"; break;
      case -1001: what = "the instruction could not be sent"; break;
      case -1002: what = "the reply could not be received"; break;
      case -2000: what = "the instruction packet was invalid"; break;
      case -3000: what = "the reply was incomplete"; break;
      case -3001: what = "no reply (timeout)"; break;
      case -3002: what = "corrupt reply"; break;
      case kCommNotAvailable: what = "not available on this transport"; break;
      case kCommTransmitInhibited: what = "transmissions inhibited"; break;
      default: break;
    }
    return std::string(what) + ", comm " + std::to_string(r.comm);
  }
  if (r.error == kErrNone) return "ok";
  // The status packet's error field: a code in the low seven bits, and the
  // alert bit (0x80) while the servo's Hardware Error Status is not zero.
  const std::uint8_t code = r.error & 0x7F;
  const char* name = "unknown error";
  switch (code) {
    case kErrNone: name = "no error code"; break;
    case kErrResultFail: name = "result fail"; break;
    case kErrInstruction: name = "instruction error"; break;
    case kErrCrc: name = "CRC error"; break;
    case kErrDataRange: name = "data range error"; break;
    case kErrDataLength: name = "data length error"; break;
    case kErrDataLimit: name = "data limit error"; break;
    case kErrAccess: name = "access error"; break;
    default: break;
  }
  char hex[8];
  static const char* digits = "0123456789ABCDEF";
  hex[0] = '0'; hex[1] = 'x';
  hex[2] = digits[(r.error >> 4) & 0xF]; hex[3] = digits[r.error & 0xF];
  hex[4] = '\0';
  std::string out = "the servo answered with status error ";
  out += hex;
  out += " (";
  out += name;
  if (r.error & 0x80) out += ", hardware alert set";
  out += ")";
  return out;
}

}  // namespace rtctrl::dxl
