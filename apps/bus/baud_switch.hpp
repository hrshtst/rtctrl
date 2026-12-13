// Line-speed switch for every servo of the arm: the sequencing behind
// dxl_set_baud, kept apart from the serial port so that unit tests can run
// it over a fake bus that models line speed.
//
// A servo changes its line speed as soon as its Baud Rate register (EEPROM
// address 8) is written, so the status reply to that write may be lost and
// the servo answers only at the new speed afterwards. The switch is
// therefore checked before any write and verified after, and it is safe to
// re-run after a partial failure: a servo already at the target speed is
// left alone. A servo "answers" at a speed when a read of its Model Number
// succeeds there.
//
// Sequence (every check comes before the first write):
//  1. the two speeds differ, have a Baud Rate register value and are
//     accepted by dxl::Port;
//  2. at the target speed: a servo that answers must report the target
//     code and torque off (it is already at the target); otherwise refuse;
//  3. at the source speed: every other servo must answer, with torque off
//     and the source code; otherwise refuse;
//  4. print the plan and ask the operator (nothing to switch: done, no
//     question asked);
//  5. write the target code to each remaining servo's Baud Rate register,
//     once, in id order; the status reply is not checked, since the servo
//     may already have changed speed;
//  6. close the bus, wait, open it at the target speed: every servo must
//     answer, with the target code and torque off;
//  7. probe each servo that did not verify at the source speed again and
//     report where it answers.
// No register other than Baud Rate is ever written; Torque Enable is only
// read.
//
// A subset of the servos may be selected (to trial one before the rest):
// steps 2 to 7 then cover the selected servos only. The others are not
// probed, checked or written, and may be at any speed; after the switch
// the bus runs at mixed speeds until they follow.
#pragma once

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <exception>
#include <functional>
#include <memory>
#include <optional>
#include <ostream>
#include <set>
#include <string>
#include <thread>
#include <vector>

#include "rtctrl/dxl/control_table.hpp"
#include "rtctrl/dxl/error.hpp"
#include "rtctrl/dxl/packet_io.hpp"

namespace rtctrl::apps::baud_switch {

// Opens the bus at a line speed; the transport is closed when destroyed.
// A failed open throws (dxl::Port does) or returns nullptr.
using OpenBus =
    std::function<std::unique_ptr<dxl::PacketIO>(int baudrate)>;
// Asks the operator whether to write; true only for an explicit yes.
using Confirm = std::function<bool()>;

struct Request {
  int from = 0;                    // the servos' present speed [baud]
  int to = 0;                      // the speed to switch to [baud]
  std::vector<std::uint8_t> ids;   // every servo, in config order
  // The servos to switch, a subset of `ids` without repeats; empty: all.
  std::vector<std::uint8_t> selected;
  // Between closing the bus after the writes and opening it to verify.
  std::chrono::milliseconds settle{200};
};

enum class Outcome {
  kSwitched,         // written and verified: every servo at the target
  kAlreadyAtTarget,  // nothing to switch; nothing written
  kRefused,          // a check failed before any write; nothing written
  kDeclined,         // the operator did not confirm; nothing written
  kUnverified,       // written, and at least one servo did not verify
};

struct Result {
  Outcome outcome = Outcome::kRefused;
  std::vector<std::uint8_t> written;     // ids whose Baud Rate write was tried
  std::vector<std::uint8_t> unverified;  // ids that failed verification
  bool ok() const {
    return outcome == Outcome::kSwitched ||
           outcome == Outcome::kAlreadyAtTarget;
  }
};

// The line speeds dxl::Port opens: its termios table (speedConstant in
// src/dxl/port.cpp), which it does not export. Keep the two in step.
inline bool portAcceptsBaud(int baudrate) {
  switch (baudrate) {
    case 57600:
    case 115200:
    case 1000000:
    case 2000000:
    case 3000000:
    case 4000000:
      return true;
    default:
      return false;
  }
}

// The line speed a Baud Rate register value selects, if it is one.
inline std::optional<int> baudForRegister(std::uint8_t code) {
  for (const int baud : {9600, 57600, 115200, 1000000, 2000000, 3000000,
                         4000000, 4500000}) {
    if (dxl::baudRegisterFor(baud) == code) return baud;
  }
  return std::nullopt;
}

// Empty when a switch from `from` to `to` may be attempted; else why not.
inline std::string checkSpeeds(int from, int to) {
  for (const int baud : {from, to}) {
    if (!dxl::baudRegisterFor(baud)) {
      return std::to_string(baud) +
             " baud has no Baud Rate register value on the X series";
    }
    if (!portAcceptsBaud(baud)) {
      return std::to_string(baud) + " baud is not a speed dxl::Port opens";
    }
  }
  if (from == to) return "--from and --to are the same speed";
  return {};
}

// The servos a run covers: `selected` in the order of `ids`, or all of
// `ids` when none is selected. Empty when the selection is valid; else why
// not (an id outside `ids`, or one given twice).
inline std::string selectServos(const std::vector<std::uint8_t>& ids,
                                const std::vector<std::uint8_t>& selected,
                                std::vector<std::uint8_t>* targets) {
  targets->clear();
  if (selected.empty()) {
    *targets = ids;
    return {};
  }
  const std::set<std::uint8_t> known(ids.begin(), ids.end());
  std::set<std::uint8_t> chosen;
  for (const std::uint8_t id : selected) {
    if (known.count(id) == 0) {
      return "id " + std::to_string(id) + " is not a joint of the config";
    }
    if (!chosen.insert(id).second) {
      return "id " + std::to_string(id) + " is given twice";
    }
  }
  for (const std::uint8_t id : ids) {
    if (chosen.count(id) != 0) targets->push_back(id);
  }
  return {};
}

namespace detail {

// What one servo reported at one line speed. The two register reads are
// made only when the servo answers; until then they hold "not read".
struct Reading {
  dxl::IoResult model_read{dxl::kCommNotAvailable, dxl::kErrNone};
  std::uint16_t model = 0;
  dxl::IoResult baud_read{dxl::kCommNotAvailable, dxl::kErrNone};
  std::uint8_t baud_code = 0;
  dxl::IoResult torque_read{dxl::kCommNotAvailable, dxl::kErrNone};
  std::uint8_t torque = 0;

  // A status packet came back, possibly carrying an error.
  bool replied() const { return model_read.comm == 0; }
  // The Model Number read succeeded.
  bool answers() const { return model_read.ok(); }
};

inline Reading readServo(dxl::PacketIO& io, std::uint8_t id) {
  Reading r;
  std::uint8_t model[2] = {};
  r.model_read = io.read(id, dxl::reg::kModelNumber.addr, model,
                         dxl::reg::kModelNumber.len);
  if (!r.answers()) return r;
  r.model = static_cast<std::uint16_t>(model[0] | (model[1] << 8));
  r.baud_read = io.read(id, dxl::reg::kBaudRate.addr, &r.baud_code, 1);
  r.torque_read = io.read(id, dxl::reg::kTorqueEnable.addr, &r.torque, 1);
  return r;
}

inline std::string describe(const dxl::IoResult& r) {
  char text[48];
  if (r.comm == 0) {
    std::snprintf(text, sizeof text, "status error 0x%02X", r.error);
  } else if (r.comm == -3001) {  // the SDK's COMM_RX_TIMEOUT
    std::snprintf(text, sizeof text, "no reply");
  } else {
    std::snprintf(text, sizeof text, "comm error %d", r.comm);
  }
  return text;
}

inline std::string codeText(std::uint8_t code) {
  const auto baud = baudForRegister(code);
  return std::to_string(code) + " (" +
         (baud ? std::to_string(*baud) + " baud" : std::string("unknown")) +
         ")";
}

inline std::string idText(std::uint8_t id) {
  char text[16];
  std::snprintf(text, sizeof text, "id %3u", static_cast<unsigned>(id));
  return text;
}

// Why a servo that answered cannot be accepted at `baud` with register
// value `code`: empty when it reports `code` and torque off.
inline std::string rejectAnswered(const Reading& r, int baud,
                                  std::uint8_t code) {
  const std::string at = " at " + std::to_string(baud) + " baud";
  if (!r.baud_read.ok()) {
    return "answers" + at + ", but its Baud Rate read failed (" +
           describe(r.baud_read) + ")";
  }
  if (!r.torque_read.ok()) {
    return "answers" + at + ", but its Torque Enable read failed (" +
           describe(r.torque_read) + ")";
  }
  if (r.baud_code != code) {
    return "answers" + at + ", but its Baud Rate register reads " +
           codeText(r.baud_code) + ", not " + std::to_string(code) +
           ": inconsistent (the PTY emulator ignores line speed)";
  }
  if (r.torque != 0) {
    return "answers" + at + " with torque ON (Torque Enable " +
           std::to_string(r.torque) +
           "); support the arm, switch torque off, and re-run";
  }
  return {};
}

inline std::unique_ptr<dxl::PacketIO> openAt(const OpenBus& open_bus,
                                             int baud, std::string* error) {
  try {
    std::unique_ptr<dxl::PacketIO> io = open_bus(baud);
    if (io == nullptr) *error = "the bus did not open";
    return io;
  } catch (const std::exception& e) {
    *error = e.what();
    return nullptr;
  }
}

inline Result refuse(std::ostream& out,
                     const std::vector<std::string>& problems) {
  for (const std::string& p : problems) out << "  " << p << "\n";
  out << "refused: nothing was written\n";
  return Result{Outcome::kRefused, {}, {}};
}

inline std::string idList(const std::vector<std::uint8_t>& ids) {
  std::string text;
  for (const std::uint8_t id : ids) {
    text += (text.empty() ? "" : ", ") + std::to_string(id);
  }
  return text;
}

}  // namespace detail

// Runs the switch (sequence above) over the selected servos, reporting to
// `out`. `confirm` is asked once, only when there is something to write.
inline Result run(const Request& request, const OpenBus& open_bus,
                  std::ostream& out, const Confirm& confirm) {
  using detail::idText;
  using detail::Reading;
  const std::string from_text = std::to_string(request.from) + " baud";
  const std::string to_text = std::to_string(request.to) + " baud";

  // 1. The speeds.
  if (const std::string why = checkSpeeds(request.from, request.to);
      !why.empty()) {
    return detail::refuse(out, {why});
  }
  if (request.ids.empty()) return detail::refuse(out, {"no servo ids"});
  std::vector<std::uint8_t> ids;  // the servos this run covers
  if (const std::string why =
          selectServos(request.ids, request.selected, &ids);
      !why.empty()) {
    return detail::refuse(out, {why});
  }
  std::vector<std::uint8_t> others;  // left as they are
  for (const std::uint8_t id : request.ids) {
    if (std::find(ids.begin(), ids.end(), id) == ids.end()) {
      others.push_back(id);
    }
  }
  const auto remind = [&] {
    if (others.empty()) return;
    out << "reminder: the bus now runs at mixed speeds (ids "
        << detail::idList(others)
        << " were left as they were); other tools see only the servos at "
           "their own speed until the remaining ids are switched\n";
  };
  const std::uint8_t from_code = *dxl::baudRegisterFor(request.from);
  const std::uint8_t to_code = *dxl::baudRegisterFor(request.to);
  out << "switching " << ids.size() << " of " << request.ids.size()
      << " servo(s) from " << from_text << " (register "
      << unsigned{from_code} << ") to " << to_text << " (register "
      << unsigned{to_code} << ")\n";

  // 2. At the target speed: who is there already.
  std::vector<bool> at_target(ids.size(), false);
  std::vector<std::uint8_t> pending;  // to be found at the source speed
  {
    std::string error;
    std::unique_ptr<dxl::PacketIO> io =
        detail::openAt(open_bus, request.to, &error);
    if (io == nullptr) {
      return detail::refuse(
          out, {"cannot open the bus at " + to_text + ": " + error});
    }
    std::vector<std::string> problems;
    for (std::size_t i = 0; i < ids.size(); ++i) {
      const std::uint8_t id = ids[i];
      const Reading r = detail::readServo(*io, id);
      if (!r.replied()) {
        pending.push_back(id);
      } else if (!r.answers()) {
        problems.push_back(idText(id) + ": replies at " + to_text +
                           " with " + detail::describe(r.model_read) +
                           " to the Model Number read");
      } else if (const std::string why =
                     detail::rejectAnswered(r, request.to, to_code);
                 !why.empty()) {
        problems.push_back(idText(id) + ": " + why);
      } else {
        at_target[i] = true;
      }
    }
    if (!problems.empty()) return detail::refuse(out, problems);
  }  // closes the bus

  // 3. At the source speed: every other servo, ready to switch.
  std::unique_ptr<dxl::PacketIO> io;
  if (!pending.empty()) {
    std::string error;
    io = detail::openAt(open_bus, request.from, &error);
    if (io == nullptr) {
      return detail::refuse(
          out, {"cannot open the bus at " + from_text + ": " + error});
    }
    std::vector<std::string> problems;
    std::vector<std::uint8_t> neither;
    for (const std::uint8_t id : pending) {
      const Reading r = detail::readServo(*io, id);
      if (!r.replied()) {
        neither.push_back(id);
      } else if (!r.answers()) {
        problems.push_back(idText(id) + ": replies at " + from_text +
                           " with " + detail::describe(r.model_read) +
                           " to the Model Number read");
      } else if (const std::string why =
                     detail::rejectAnswered(r, request.from, from_code);
                 !why.empty()) {
        problems.push_back(idText(id) + ": " + why);
      }
    }
    if (!neither.empty()) {
      problems.push_back("id(s) " + detail::idList(neither) +
                         " answer at neither " +
                         from_text + " nor " + to_text);
    }
    if (!problems.empty()) return detail::refuse(out, problems);
  }

  // 4. The plan.
  out << "plan:\n";
  for (std::size_t i = 0; i < ids.size(); ++i) {
    out << "  " << idText(ids[i]) << "  "
        << (at_target[i] ? "already at " + to_text
                         : "will switch from " + from_text)
        << "\n";
  }
  if (!others.empty()) {
    out << "selected: ids " << detail::idList(ids) << "; ids "
        << detail::idList(others)
        << " are left as they are (not probed, checked or written)\n";
  }
  if (pending.empty()) {
    out << "nothing to switch: every "
        << (others.empty() ? "servo" : "selected servo")
        << " already answers at " << to_text << " with torque off\n";
    remind();
    return Result{Outcome::kAlreadyAtTarget, {}, {}};
  }
  out << pending.size() << " servo(s) will switch; "
      << ids.size() - pending.size() << " already at " << to_text
      << "\n";
  if (!confirm()) {
    out << "not confirmed: nothing was written\n";
    return Result{Outcome::kDeclined, {}, {}};
  }

  // 5. The writes. The reply may be lost: the servo can change speed
  // before it answers. Verification decides, so there is no retry here.
  Result result;
  for (const std::uint8_t id : pending) {
    const dxl::IoResult w = io->write8(id, dxl::reg::kBaudRate.addr, to_code);
    result.written.push_back(id);
    out << "  " << idText(id) << "  Baud Rate write sent (status reply: "
        << (w.ok() ? std::string("ok") : detail::describe(w)) << ")\n";
  }
  io.reset();  // closes the bus

  // 6. Verification at the target speed.
  std::this_thread::sleep_for(request.settle);
  std::vector<bool> answered_to;  // per unverified id
  std::string error;
  io = detail::openAt(open_bus, request.to, &error);
  if (io == nullptr) {
    out << "cannot open the bus at " << to_text << " to verify: " << error
        << "\n";
    result.unverified = ids;
    answered_to.assign(ids.size(), false);
  } else {
    out << "verification at " << to_text << ":\n";
    for (const std::uint8_t id : ids) {
      const Reading r = detail::readServo(*io, id);
      out << "  " << idText(id) << "  ";
      if (!r.answers()) {
        out << "no answer (" << detail::describe(r.model_read) << ")";
      } else {
        out << "model " << r.model << ", baud register "
            << (r.baud_read.ok() ? detail::codeText(r.baud_code)
                                 : detail::describe(r.baud_read))
            << ", torque "
            << (r.torque_read.ok() ? std::to_string(r.torque)
                                   : detail::describe(r.torque_read));
      }
      const bool verified =
          r.answers() &&
          detail::rejectAnswered(r, request.to, to_code).empty();
      out << (verified ? "  verified\n" : "  NOT VERIFIED\n");
      if (!verified) {
        result.unverified.push_back(id);
        answered_to.push_back(r.answers());
      }
    }
  }
  io.reset();  // closes the bus

  // 7. The outcome; each servo not verified is probed again at the source
  // speed.
  if (result.unverified.empty()) {
    out << "all " << ids.size() << " servo(s) verified at "
        << to_text << "\n";
    remind();
    result.outcome = Outcome::kSwitched;
    return result;
  }
  result.outcome = Outcome::kUnverified;
  std::vector<Reading> again;
  io = detail::openAt(open_bus, request.from, &error);
  if (io == nullptr) {
    out << "cannot open the bus at " << from_text << " to probe again: "
        << error << "\n";
  } else {
    for (const std::uint8_t id : result.unverified) {
      again.push_back(detail::readServo(*io, id));
    }
  }
  io.reset();
  out << result.unverified.size() << " servo(s) NOT verified at " << to_text
      << ":\n";
  for (std::size_t i = 0; i < result.unverified.size(); ++i) {
    out << "  " << idText(result.unverified[i]) << "  ";
    const bool at_to = answered_to[i];
    if (i >= again.size()) {
      out << (at_to ? "answers at " + to_text + " (see above)"
                 : "no answer at " + to_text)
          << "; not probed at " << from_text << "\n";
    } else if (again[i].answers()) {
      out << (at_to ? "answers at " + to_text + " and at " + from_text
                 : "still answers at " + from_text + " only")
          << " (Baud Rate register at " << from_text << ": "
          << (again[i].baud_read.ok() ? detail::codeText(again[i].baud_code)
                                      : detail::describe(again[i].baud_read))
          << ")\n";
    } else {
      out << (at_to ? "answers at " + to_text + " only (see above)"
                 : "answers at neither " + to_text + " nor " + from_text)
          << "\n";
    }
  }
  out << "the switch is incomplete. Re-running the same command is safe: "
         "it leaves servos already at "
      << to_text
      << " alone and writes nothing unless every servo passes its checks\n";
  return result;
}

}  // namespace rtctrl::apps::baud_switch
