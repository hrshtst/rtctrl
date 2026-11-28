#pragma once

#include "rtctrl/dxl/packet_io.hpp"
#include "rtctrl/emu/motor_emulator.hpp"

namespace rtctrl::emu {

// In-process PacketIO over a MotorBus — the fast transport for unit
// tests. Every call touches the addressed motors (feeding their Bus
// Watchdogs), mirroring how real instruction packets behave; simulated
// time advances only through MotorBus::tick, which the test drives.
class FakePacketIO : public dxl::PacketIO {
 public:
  explicit FakePacketIO(MotorBus& bus) : bus_(bus) {}

  dxl::IoResult ping(std::uint8_t id,
                     std::uint16_t* model_number = nullptr) override;
  dxl::IoResult read(std::uint8_t id, std::uint16_t addr, std::uint8_t* data,
                     std::uint16_t len) override;
  dxl::IoResult write(std::uint8_t id, std::uint16_t addr,
                      const std::uint8_t* data, std::uint16_t len) override;
  dxl::IoResult syncRead(std::uint16_t addr, std::uint16_t len,
                         const std::vector<std::uint8_t>& ids,
                         std::vector<std::uint8_t>& out) override;
  // Fast Sync Read as one reply: a listed servo that is absent or has
  // firmware below v45 times the whole read out.
  dxl::IoResult fastSyncRead(std::uint16_t addr, std::uint16_t len,
                             const std::vector<std::uint8_t>& ids,
                             std::vector<std::uint8_t>& out) override;
  dxl::IoResult syncWrite(std::uint16_t addr, std::uint16_t len,
                          const std::vector<std::uint8_t>& ids,
                          const std::vector<std::uint8_t>& data) override;
  // Stamped like dxl::Port, so timing records are testable in-process.
  dxl::SyncReadTiming lastSyncReadTiming() const override {
    return last_sync_read_timing_;
  }
  // A transmit hold as dxl::Port's quiet guard reports one, for tests on an
  // injected clock: transmitHold() returns what was set, unchanged, until
  // the test sets another. This transport never waits for it (it has no
  // clock); a test that models the wait advances its own clock.
  void setTransmitHold(std::chrono::nanoseconds hold) { hold_ = hold; }
  std::chrono::nanoseconds transmitHold() const override { return hold_; }

  // Fault injection: all transactions fail with this comm code.
  void setCommFailure(int comm_code) { forced_comm_ = comm_code; }
  // Fault injection: only write/syncWrite fail — reads stay healthy.
  // This is the trap case for the two-layer watchdog: chatty reads keep
  // the servo-side Bus Watchdog fed while commands go nowhere.
  void setWriteFailure(int comm_code) { forced_write_comm_ = comm_code; }
  // Fault injection: only read/syncRead fail — the frozen-feedback
  // trap: the controller would keep acting on stale state forever.
  void setReadFailure(int comm_code) { forced_read_comm_ = comm_code; }
  // Fault injection: fail single-register writes matching id+addr+value
  // (e.g. torque-ON for one servo, to exercise activation rollback).
  void setWriteFailureOn(std::uint8_t id, std::uint16_t addr,
                         std::uint8_t value, int comm_code) {
    fail_id_ = id;
    fail_addr_ = addr;
    fail_value_ = value;
    fail_on_comm_ = comm_code;
  }

 private:
  MotorBus& bus_;
  dxl::SyncReadTiming last_sync_read_timing_;
  std::chrono::nanoseconds hold_{0};
  int forced_comm_ = 0;
  int forced_write_comm_ = 0;
  int forced_read_comm_ = 0;
  std::uint8_t fail_id_ = 0;
  std::uint16_t fail_addr_ = 0;
  std::uint8_t fail_value_ = 0;
  int fail_on_comm_ = 0;
};

}  // namespace rtctrl::emu
