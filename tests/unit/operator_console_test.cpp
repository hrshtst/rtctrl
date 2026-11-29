// The non-blocking operator console and the release cue's confirmation
// (apps/common/operator_cue.hpp, x7_float --loop reply): what each kind of
// standard output lets the control thread observe, measured here on real
// pipes, pseudo-terminals, sockets and files, and the cue's states on a
// scripted console.
#include <catch2/catch_test_macros.hpp>

#include <fcntl.h>
#include <signal.h>
#include <sys/socket.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <thread>
#include <vector>

#include "common/operator_cue.hpp"

namespace {

using Clock = std::chrono::steady_clock;

bool blocking(int fd) { return (::fcntl(fd, F_GETFL) & O_NONBLOCK) == 0; }

// Writes 4 kB lines until the console refuses one; the bytes accepted. A
// refusal must come at once (a blocking write would hang the test).
std::size_t fill(x7::CueConsole& console) {
  const std::string chunk(4096, 'x');
  std::size_t total = 0;
  for (int i = 0; i < 1000; ++i) {
    std::size_t written = 0;
    const bool whole = console.writeLine(chunk.data(), chunk.size(), &written);
    total += written;
    if (!whole) return total;
  }
  FAIL("the console never refused a write");
  return total;
}

std::size_t drain(int fd) {
  char buf[65536];
  std::size_t total = 0;
  for (;;) {
    const ssize_t r = ::read(fd, buf, sizeof buf);
    if (r <= 0) return total;
    total += static_cast<std::size_t>(r);
  }
}

struct Pty {
  Pty() {
    master = ::posix_openpt(O_RDWR | O_NOCTTY);
    REQUIRE(master >= 0);
    REQUIRE(::fcntl(master, F_SETFL, O_NONBLOCK) == 0);
    REQUIRE(::grantpt(master) == 0);
    REQUIRE(::unlockpt(master) == 0);
    slave = ::open(::ptsname(master), O_RDWR | O_NOCTTY);
    REQUIRE(slave >= 0);
  }
  ~Pty() {
    ::close(slave);
    ::close(master);
  }
  int master = -1;
  int slave = -1;
};

}  // namespace

TEST_CASE("a pipe console: pending until the reader reads, a full pipe "
          "refuses without blocking",
          "[x7][cue]") {
  int p[2];
  REQUIRE(::pipe(p) == 0);
  x7::CueConsole console;
  std::string why;
  REQUIRE(console.open(p[1], &why));
  CHECK(console.kind() == x7::CueConsole::Kind::kPipe);
  // Its own description: the original write end stays blocking.
  CHECK(blocking(p[1]));
  CHECK(console.pending() == 0);
  REQUIRE(console.writeLine("cue\n", 4));
  CHECK(console.pending() == 4);
  // Bytes written through the original descriptor (stdio's) count too.
  REQUIRE(::write(p[1], "more\n", 5) == 5);
  CHECK(console.pending() == 9);
  char buf[16];
  REQUIRE(::read(p[0], buf, sizeof buf) == 9);
  CHECK(console.pending() == 0);

  const auto start = Clock::now();
  CHECK(fill(console) == 65536);
  CHECK(Clock::now() - start < std::chrono::seconds(1));
  CHECK(console.pending() == 65536);
  CHECK_FALSE(console.writeLine("cue\n", 4));
  CHECK(console.pending() == 65536);  // nothing can be discarded
  CHECK_FALSE(console.discard());
  ::fcntl(p[0], F_SETFL, O_NONBLOCK);
  CHECK(drain(p[0]) == 65536);
  CHECK(console.pending() == 0);

  // No reader any more: EPIPE, and the process survives the SIGPIPE.
  ::close(p[0]);
  CHECK_FALSE(console.writeLine("cue\n", 4));
  sigset_t pending;
  REQUIRE(sigpending(&pending) == 0);
  CHECK_FALSE(sigismember(&pending, SIGPIPE));
  ::close(p[1]);
}

TEST_CASE("a pseudo-terminal console: accepted in full is all it shows",
          "[x7][cue]") {
  Pty pty;
  x7::CueConsole console;
  std::string why;
  REQUIRE(console.open(pty.slave, &why));
  CHECK(console.kind() == x7::CueConsole::Kind::kTerminal);
  CHECK(blocking(pty.slave));
  REQUIRE(console.writeLine("cue\n", 4));
  // TIOCOUTQ on a pty slave reads 0 even with output the master never
  // read (Linux 7.0, measured 2026-11-28; documented in operator_cue.hpp).
  // Should a kernel start reporting it, update that comment: the cue
  // logic only gets stricter.
  std::this_thread::sleep_for(std::chrono::milliseconds(20));
  CHECK(console.pending() == 0);
  char buf[64];
  CHECK(::read(pty.master, buf, sizeof buf) == 5);  // "cue\r\n" (ONLCR)

  // A flow-stopped terminal (Ctrl-S with IXON) refuses every write.
  termios attrs{};
  REQUIRE(::tcgetattr(pty.slave, &attrs) == 0);
  attrs.c_iflag |= IXON;
  REQUIRE(::tcsetattr(pty.slave, TCSANOW, &attrs) == 0);
  REQUIRE(::write(pty.master, "\x13", 1) == 1);
  bool refused = false;
  for (int i = 0; i < 100 && !refused; ++i) {
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
    refused = !console.writeLine("cue\n", 4);
    if (!refused) (void)drain(pty.master);
  }
  CHECK(refused);
  CHECK(console.pending() == 0);  // still blind to it
  REQUIRE(::write(pty.master, "\x11", 1) == 1);
  bool accepted = false;
  for (int i = 0; i < 100 && !accepted; ++i) {
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
    accepted = console.writeLine("cue\n", 4);
  }
  CHECK(accepted);
  (void)drain(pty.master);

  // A master that never reads: after some kB the terminal refuses, without
  // blocking; the discard frees it again.
  const auto start = Clock::now();
  const std::size_t filled = fill(console);
  CHECK(Clock::now() - start < std::chrono::seconds(2));
  CHECK(filled > 4096);
  CHECK(console.pending() == 0);
  CHECK(console.discard());
  CHECK(console.writeLine("cue\n", 4));
}

TEST_CASE("a regular file console appends in order and has nothing pending",
          "[x7][cue]") {
  std::FILE* file = std::tmpfile();
  REQUIRE(file != nullptr);
  const int fd = ::fileno(file);
  REQUIRE(::write(fd, "before\n", 7) == 7);
  x7::CueConsole console;
  std::string why;
  REQUIRE(console.open(fd, &why));
  CHECK(console.kind() == x7::CueConsole::Kind::kFile);
  REQUIRE(console.writeLine("cue\n", 4));
  CHECK(console.pending() == 0);
  // The shared offset: later output through the original descriptor
  // follows the cue instead of overwriting it.
  REQUIRE(::write(fd, "after\n", 6) == 6);
  REQUIRE(::lseek(fd, 0, SEEK_SET) == 0);
  char buf[64] = {};
  REQUIRE(::read(fd, buf, sizeof buf) == 17);
  CHECK(std::string(buf) == "before\ncue\nafter\n");
  std::fclose(file);

  const int null = ::open("/dev/null", O_WRONLY);
  REQUIRE(null >= 0);
  x7::CueConsole sink;
  REQUIRE(sink.open(null, &why));
  CHECK(sink.kind() == x7::CueConsole::Kind::kNull);
  CHECK(sink.writeLine("cue\n", 4));
  CHECK(sink.pending() == 0);
  ::close(null);
}

TEST_CASE("a socket console: pending until the peer takes it", "[x7][cue]") {
  int s[2];
  REQUIRE(::socketpair(AF_UNIX, SOCK_STREAM, 0, s) == 0);
  x7::CueConsole console;
  std::string why;
  REQUIRE(console.open(s[0], &why));
  CHECK(console.kind() == x7::CueConsole::Kind::kSocket);
  CHECK(blocking(s[0]));  // send(MSG_DONTWAIT): no flag change
  REQUIRE(console.writeLine("cue\n", 4));
  CHECK(console.pending() > 0);
  char buf[16];
  REQUIRE(::read(s[1], buf, sizeof buf) == 4);
  CHECK(console.pending() == 0);
  const auto start = Clock::now();
  CHECK(fill(console) > 0);
  CHECK(Clock::now() - start < std::chrono::seconds(1));
  CHECK(console.pending() > 0);
  ::close(s[1]);
  CHECK_FALSE(console.writeLine("cue\n", 4));  // EPIPE, no SIGPIPE
  ::close(s[0]);
}

TEST_CASE("a console that cannot be observed is refused", "[x7][cue]") {
  std::string why;
  {
    x7::CueConsole console;
    int p[2];
    REQUIRE(::pipe(p) == 0);
    ::close(p[1]);
    CHECK_FALSE(console.open(p[1], &why));
    CHECK(why == "standard output is not open");
    ::close(p[0]);
  }
  for (const char* path : {".", "/dev/zero"}) {
    const int fd = ::open(path, O_RDONLY);
    REQUIRE(fd >= 0);
    x7::CueConsole console;
    CHECK_FALSE(console.open(fd, &why));
    CHECK(why.find("cannot be observed") != std::string::npos);
    ::close(fd);
  }
}

namespace {

// A scripted console: what it holds unread, and whether it takes a line
// (all of it, the first `partial` bytes, or none).
struct FakeConsole {
  long pending() const { return unread; }
  bool writeLine(const char* data, std::size_t n,
                 std::size_t* written = nullptr) {
    const std::size_t took = refuse ? std::min(partial, n) : n;
    if (written != nullptr) *written = took;
    text.append(data, took);
    if (took > 0) unread += static_cast<long>(took);
    return took == n;
  }
  bool discard() {
    ++discards;
    return false;
  }
  long unread = 0;
  bool refuse = false;
  std::size_t partial = 0;
  int discards = 0;
  std::string text;
};

using Cue = x7::ReleaseCueT<FakeConsole>;
constexpr const char* kLine = "RELEASED (t=1.00 s): release the arm NOW\n";
const std::size_t kLen = std::strlen(kLine);

}  // namespace

TEST_CASE("the release cue counts only once the console took it",
          "[x7][cue]") {
  FakeConsole console;
  Cue cue(console, 0.05);
  CHECK(std::isnan(cue.pressTime()));
  CHECK(cue.poll(0.5) == Cue::State::kIdle);
  CHECK(cue.press(1.0, kLine, kLen) == Cue::State::kPending);
  CHECK(console.text == kLine);
  CHECK(cue.pressTime() == 1.0);
  CHECK(cue.poll(1.001) == Cue::State::kPending);  // not yet read
  console.unread = 0;                               // the reader took it
  CHECK(cue.poll(1.002) == Cue::State::kConfirmed);
  CHECK(cue.confirmTime() == 1.002);
  // Confirmed for good: later polls, presses and the end change nothing.
  CHECK(cue.poll(2.0) == Cue::State::kConfirmed);
  CHECK(cue.press(2.0, kLine, kLen) == Cue::State::kConfirmed);
  cue.retract();
  CHECK_FALSE(cue.retracted());
  CHECK(console.text == kLine);
}

TEST_CASE("an unconfirmed release cue fails at the bound and is retracted",
          "[x7][cue]") {
  FakeConsole console;
  Cue cue(console, 0.05);
  REQUIRE(cue.press(1.0, kLine, kLen) == Cue::State::kPending);
  CHECK(cue.poll(1.04) == Cue::State::kPending);
  CHECK(cue.poll(1.0501) == Cue::State::kFailed);
  CHECK(cue.failure() == Cue::Failure::kUnconfirmed);
  console.unread = 0;  // taken too late: it stays failed
  CHECK(cue.poll(1.06) == Cue::State::kFailed);
  cue.retract();
  CHECK(cue.retracted());
  CHECK(cue.retractionWritten());
  CHECK(console.discards == 1);
  // The retraction directly follows the cue in the stream.
  CHECK(console.text == std::string(kLine) + Cue::kRetraction);
  cue.retract();  // once
  CHECK(console.text == std::string(kLine) + Cue::kRetraction);
  CHECK(std::isnan(cue.confirmTime()));
  // A poll exactly at the bound still waits (binary-exact times).
  FakeConsole edge;
  Cue exact(edge, 0.25);
  REQUIRE(exact.press(0.5, kLine, kLen) == Cue::State::kPending);
  CHECK(exact.poll(0.75) == Cue::State::kPending);
  CHECK(exact.poll(0.7500001) == Cue::State::kFailed);
}

TEST_CASE("a release cue behind unread output is never written",
          "[x7][cue]") {
  FakeConsole console;
  console.unread = 120;  // the instructions, still unread
  Cue cue(console, 0.05);
  CHECK(cue.press(1.0, kLine, kLen) == Cue::State::kFailed);
  CHECK(cue.failure() == Cue::Failure::kBacklog);
  cue.retract();
  CHECK_FALSE(cue.retracted());  // nothing obsolete to retract
  CHECK(console.text.empty());
  CHECK(console.discards == 0);
  // A failed query reads as unread output.
  FakeConsole unknown;
  unknown.unread = -1;
  Cue blind(unknown, 0.05);
  CHECK(blind.press(1.0, kLine, kLen) == Cue::State::kFailed);
  CHECK(unknown.text.empty());
}

TEST_CASE("a refused or partial release cue fails at once", "[x7][cue]") {
  {
    FakeConsole console;
    console.refuse = true;
    Cue cue(console, 0.05);
    CHECK(cue.press(1.0, kLine, kLen) == Cue::State::kFailed);
    CHECK(cue.failure() == Cue::Failure::kRefused);
    cue.retract();
    CHECK_FALSE(cue.retracted());
    CHECK(console.text.empty());
  }
  {
    FakeConsole console;
    console.refuse = true;
    console.partial = 9;  // "RELEASED " reached the console
    Cue cue(console, 0.05);
    CHECK(cue.press(1.0, kLine, kLen) == Cue::State::kFailed);
    console.refuse = false;
    cue.retract();
    CHECK(cue.retracted());
    CHECK(cue.retractionWritten());
    // The retraction starts on a line of its own.
    CHECK(console.text ==
          std::string(kLine, 9) + "\n" + Cue::kRetraction);
  }
  {
    FakeConsole console;
    Cue cue(console, 0.05);
    REQUIRE(cue.press(1.0, kLine, kLen) == Cue::State::kPending);
    console.refuse = true;  // the retraction itself is refused
    CHECK(cue.poll(1.2) == Cue::State::kFailed);
    cue.retract();
    CHECK(cue.retracted());
    CHECK_FALSE(cue.retractionWritten());
  }
}

TEST_CASE("a release cue still pending when the run ends is retracted",
          "[x7][cue]") {
  FakeConsole console;
  Cue cue(console, 0.05);
  REQUIRE(cue.press(1.0, kLine, kLen) == Cue::State::kPending);
  cue.retract();
  CHECK(cue.state() == Cue::State::kFailed);
  CHECK(cue.failure() == Cue::Failure::kRunEnded);
  CHECK(cue.retracted());
  CHECK(console.text == std::string(kLine) + Cue::kRetraction);
  // An idle cue at the end: nothing.
  FakeConsole quiet;
  Cue idle(quiet, 0.05);
  idle.retract();
  CHECK(idle.state() == Cue::State::kIdle);
  CHECK(quiet.text.empty());
}
