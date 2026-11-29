// The non-blocking operator console (apps/common/operator_console.hpp,
// x7_float --loop reply): what each kind of standard output does with a
// line written from a control thread that must never wait, measured here
// on real pipes, pseudo-terminals, sockets, files and /dev/null.
#include <catch2/catch_test_macros.hpp>

#include <fcntl.h>
#include <pthread.h>
#include <signal.h>
#include <sys/socket.h>
#include <termios.h>
#include <unistd.h>

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <thread>

#include "common/operator_console.hpp"

namespace {

using Clock = std::chrono::steady_clock;

bool blocking(int fd) { return (::fcntl(fd, F_GETFL) & O_NONBLOCK) == 0; }

// Writes 4 kB lines until the console refuses one; the bytes accepted. A
// refusal must come at once (a blocking write would hang the test).
std::size_t fill(x7::OperatorConsole& console) {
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

// SIGPIPE is neither pending nor left blocked in this thread.
void checkNoSigpipe() {
  sigset_t pending;
  REQUIRE(sigpending(&pending) == 0);
  CHECK_FALSE(sigismember(&pending, SIGPIPE));
  sigset_t mask;
  REQUIRE(pthread_sigmask(SIG_BLOCK, nullptr, &mask) == 0);
  CHECK_FALSE(sigismember(&mask, SIGPIPE));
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

TEST_CASE("a pipe console: whole lines, and a full pipe refuses without "
          "blocking",
          "[x7][console]") {
  int p[2];
  REQUIRE(::pipe(p) == 0);
  x7::OperatorConsole console;
  std::string why;
  REQUIRE(console.open(p[1], &why));
  CHECK(console.kind() == x7::OperatorConsole::Kind::kPipe);
  // Its own description: the original write end stays blocking.
  CHECK(blocking(p[1]));
  std::size_t written = 0;
  REQUIRE(console.writeLine("line\n", 5, &written));
  CHECK(written == 5);
  char buf[16];
  REQUIRE(::read(p[0], buf, sizeof buf) == 5);
  // Set up once only.
  CHECK_FALSE(console.open(p[1], &why));
  CHECK(why == "the console is already set up");

  const auto start = Clock::now();
  CHECK(fill(console) == 65536);
  CHECK(Clock::now() - start < std::chrono::seconds(1));
  // A full pipe refuses a short line whole: nothing of it is written.
  CHECK_FALSE(console.writeLine("line\n", 5, &written));
  CHECK(written == 0);
  ::fcntl(p[0], F_SETFL, O_NONBLOCK);
  CHECK(drain(p[0]) == 65536);
  CHECK(console.writeLine("line\n", 5));
  CHECK(drain(p[0]) == 5);
  ::close(p[0]);
  ::close(p[1]);
}

TEST_CASE("a pipe with no reader fails the write without a SIGPIPE death",
          "[x7][console]") {
  // SIGPIPE at its default disposition: a delivered one would end the test
  // process.
  struct sigaction old_action {};
  struct sigaction default_action {};
  default_action.sa_handler = SIG_DFL;
  sigemptyset(&default_action.sa_mask);
  REQUIRE(::sigaction(SIGPIPE, &default_action, &old_action) == 0);
  int p[2];
  REQUIRE(::pipe(p) == 0);
  x7::OperatorConsole console;
  std::string why;
  REQUIRE(console.open(p[1], &why));
  ::close(p[0]);
  std::size_t written = 1;
  CHECK_FALSE(console.writeLine("line\n", 5, &written));  // EPIPE
  CHECK(written == 0);
  CHECK_FALSE(console.writeLine("line\n", 5));  // and again
  checkNoSigpipe();
  ::close(p[1]);
  REQUIRE(::sigaction(SIGPIPE, &old_action, nullptr) == 0);
}

TEST_CASE("a pseudo-terminal console: written without blocking, refused "
          "when stopped or full",
          "[x7][console]") {
  Pty pty;
  x7::OperatorConsole console;
  std::string why;
  REQUIRE(console.open(pty.slave, &why));
  CHECK(console.kind() == x7::OperatorConsole::Kind::kTerminal);
  CHECK(blocking(pty.slave));
  REQUIRE(console.writeLine("line\n", 5));
  // Accepted is all the writer learns: the line is there for the master
  // to read whenever it reads (here at once; a stopped emulator may read
  // it after the program has exited).
  std::this_thread::sleep_for(std::chrono::milliseconds(20));
  char buf[64];
  CHECK(::read(pty.master, buf, sizeof buf) == 6);  // "line\r\n" (ONLCR)

  // A flow-stopped terminal (Ctrl-S with IXON) refuses every write.
  termios attrs{};
  REQUIRE(::tcgetattr(pty.slave, &attrs) == 0);
  attrs.c_iflag |= IXON;
  REQUIRE(::tcsetattr(pty.slave, TCSANOW, &attrs) == 0);
  REQUIRE(::write(pty.master, "\x13", 1) == 1);
  bool refused = false;
  for (int i = 0; i < 100 && !refused; ++i) {
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
    refused = !console.writeLine("line\n", 5);
    if (!refused) (void)drain(pty.master);
  }
  CHECK(refused);
  REQUIRE(::write(pty.master, "\x11", 1) == 1);
  bool accepted = false;
  for (int i = 0; i < 100 && !accepted; ++i) {
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
    accepted = console.writeLine("line\n", 5);
  }
  CHECK(accepted);
  (void)drain(pty.master);

  // A master that never reads: after some kB the terminal refuses, at
  // once; once the master has read, it accepts again.
  const auto start = Clock::now();
  const std::size_t filled = fill(console);
  CHECK(Clock::now() - start < std::chrono::seconds(2));
  CHECK(filled > 4096);
  bool again = false;
  for (int i = 0; i < 100 && !again; ++i) {
    (void)drain(pty.master);
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
    again = console.writeLine("line\n", 5);
  }
  CHECK(again);
}

TEST_CASE("a socket console: a full buffer refuses without blocking",
          "[x7][console]") {
  int s[2];
  REQUIRE(::socketpair(AF_UNIX, SOCK_STREAM, 0, s) == 0);
  x7::OperatorConsole console;
  std::string why;
  REQUIRE(console.open(s[0], &why));
  CHECK(console.kind() == x7::OperatorConsole::Kind::kSocket);
  CHECK(blocking(s[0]));  // send(MSG_DONTWAIT): no flag change
  REQUIRE(console.writeLine("line\n", 5));
  char buf[16];
  REQUIRE(::read(s[1], buf, sizeof buf) == 5);
  const auto start = Clock::now();
  CHECK(fill(console) > 0);
  CHECK(Clock::now() - start < std::chrono::seconds(1));
  ::close(s[1]);
  CHECK_FALSE(console.writeLine("line\n", 5));  // EPIPE, no SIGPIPE
  checkNoSigpipe();
  ::close(s[0]);
}

TEST_CASE("a regular file is refused, /dev/null is accepted",
          "[x7][console]") {
  std::string why;
  {
    std::FILE* file = std::tmpfile();
    REQUIRE(file != nullptr);
    x7::OperatorConsole console;
    CHECK_FALSE(console.open(::fileno(file), &why));
    CHECK(console.kind() == x7::OperatorConsole::Kind::kNone);
    CHECK(why.find("regular file") != std::string::npos);
    CHECK(why.find("tee") != std::string::npos);
    CHECK_FALSE(console.writeLine("line\n", 5));
    // Nothing reached the file.
    CHECK(::lseek(::fileno(file), 0, SEEK_END) == 0);
    std::fclose(file);
  }
  const int null = ::open("/dev/null", O_WRONLY);
  REQUIRE(null >= 0);
  x7::OperatorConsole sink;
  REQUIRE(sink.open(null, &why));
  CHECK(sink.kind() == x7::OperatorConsole::Kind::kNull);
  const std::string big(1 << 20, 'x');
  const auto start = Clock::now();
  for (int i = 0; i < 64; ++i) CHECK(sink.writeLine(big.data(), big.size()));
  CHECK(Clock::now() - start < std::chrono::seconds(1));
  ::close(null);
}

TEST_CASE("an unsupported standard output is refused", "[x7][console]") {
  std::string why;
  {
    x7::OperatorConsole console;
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
    x7::OperatorConsole console;
    CHECK_FALSE(console.open(fd, &why));
    CHECK(why.find("cannot be written without blocking") !=
          std::string::npos);
    CHECK(console.kind() == x7::OperatorConsole::Kind::kNone);
    ::close(fd);
  }
}
