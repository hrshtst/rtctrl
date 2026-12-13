// The non-blocking key reader (rtctrl/util/key_reader.hpp, x7_float's and
// x7_pd's release key), on a pipe put in standard input's place for this
// one test case: the process's real standard input is set aside with dup()
// (its open file description, and so its flags, never touched) and put
// back afterwards. The reader sets O_NONBLOCK once per process, on the
// descriptor 0 of its first read, so everything is checked in a single
// test case, and the first read finds a line waiting: a reader already set
// up on another input fails the O_NONBLOCK check instead of blocking. The
// terminal rule (a zero-byte read counts as input) is not covered: the
// reader decides "terminal" once, at its first read, here a pipe.
#include <catch2/catch_test_macros.hpp>

#include <fcntl.h>
#include <unistd.h>

#include <string>

#include "rtctrl/util/key_reader.hpp"

using rtctrl::util::KeyRead;

namespace {

// A pipe as descriptor 0 for one scope; the original descriptor 0 (or its
// absence) comes back at the end.
struct PipeAsStdin {
  PipeAsStdin() {
    saved = ::fcntl(STDIN_FILENO, F_DUPFD_CLOEXEC, 3);  // -1: none open
    ok = ::pipe(p) == 0 && ::dup2(p[0], STDIN_FILENO) == STDIN_FILENO;
  }
  PipeAsStdin(const PipeAsStdin&) = delete;
  PipeAsStdin& operator=(const PipeAsStdin&) = delete;
  ~PipeAsStdin() {
    if (saved >= 0) {
      ::dup2(saved, STDIN_FILENO);
      ::close(saved);
    } else {
      ::close(STDIN_FILENO);
    }
    if (p[0] >= 0 && p[0] != STDIN_FILENO) ::close(p[0]);
    if (p[1] >= 0) ::close(p[1]);
  }

  bool send(const std::string& text) {
    return ::write(p[1], text.data(), text.size()) ==
           static_cast<ssize_t>(text.size());
  }
  void closeWriteEnd() {
    ::close(p[1]);
    p[1] = -1;
  }

  int p[2] = {-1, -1};
  int saved = -1;
  bool ok = false;
};

}  // namespace

TEST_CASE("the key reader takes ENTER from standard input without blocking",
          "[util][keys]") {
  const int real_flags = ::fcntl(STDIN_FILENO, F_GETFL);  // -1: closed
  {
    PipeAsStdin in;
    REQUIRE(in.ok);
    REQUIRE(in.send("x\n"));
    CHECK(rtctrl::util::readKeys() == KeyRead::kEnter);
    // the first read made standard input (here the pipe) non-blocking
    REQUIRE((::fcntl(STDIN_FILENO, F_GETFL) & O_NONBLOCK) != 0);
    CHECK(rtctrl::util::readKeys() == KeyRead::kEmpty);

    // bytes without a newline are no press, and are gone after the read
    REQUIRE(in.send("abc"));
    CHECK(rtctrl::util::readKeys() == KeyRead::kOther);
    CHECK_FALSE(rtctrl::util::pollEnterKey());

    // presses that arrive in one read are one press
    REQUIRE(in.send("a\nb\n"));
    CHECK(rtctrl::util::pollEnterKey());
    CHECK_FALSE(rtctrl::util::pollEnterKey());

    // the startup drain: true at the first empty read; false when its
    // reads are used up with input still waiting (a pipe gives up to 256
    // bytes per read), and true on the next cycle's
    CHECK(rtctrl::util::drainStaleKeys());
    REQUIRE(in.send(std::string(rtctrl::util::kStaleKeyReads * 256 + 1, 'k')));
    CHECK_FALSE(rtctrl::util::drainStaleKeys());
    CHECK(rtctrl::util::drainStaleKeys());
    CHECK(rtctrl::util::readKeys() == KeyRead::kEmpty);

    // the end of a piped input is empty, never a press
    in.closeWriteEnd();
    CHECK(rtctrl::util::readKeys() == KeyRead::kEmpty);
    CHECK_FALSE(rtctrl::util::pollEnterKey());
    CHECK(rtctrl::util::drainStaleKeys());
  }
  // the real standard input is back, its flags as they were
  CHECK(::fcntl(STDIN_FILENO, F_GETFL) == real_flags);
}
