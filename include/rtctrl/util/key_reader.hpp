#pragma once

#include <fcntl.h>
#include <unistd.h>

#include <cerrno>
#include <cstddef>
#include <cstring>

namespace rtctrl::util {

// Non-blocking reads of the operator's keys on standard input, for a loop
// that must never wait on them (x7_float and x7_pd take ENTER as the
// release marker this way).
//
// The first read sets O_NONBLOCK on standard input (STDIN_FILENO), once
// per process, and never clears it. The flag belongs to standard input's
// OPEN FILE DESCRIPTION, not to this process's descriptor: a shell, or any
// other process that shares the terminal or pipe, sees it too, during the
// run and after it (the apps have always done this). Every read here is
// one read(2) of standard input that returns at once.

namespace detail {

// Standard input made non-blocking for the key reads, once.
inline void configureKeyInput() {
  static bool configured = false;
  if (!configured) {
    const int flags = fcntl(STDIN_FILENO, F_GETFL, 0);
    if (flags >= 0) fcntl(STDIN_FILENO, F_SETFL, flags | O_NONBLOCK);
    configured = true;
  }
}

}  // namespace detail

// One non-blocking read of standard input.
enum class KeyRead {
  kEmpty,  // nothing waiting
  kEnter,  // bytes that include a newline: an ENTER press
  kOther,  // anything else: no press, and not an empty input either
};

// On a TERMINAL only "nothing waiting" (EAGAIN) is empty: a zero-byte read
// there is a typed Ctrl-D, and a line typed after it can still be queued
// behind it (review finding: with Ctrl-D and ENTER typed before the
// launch, taking the zero-byte read for "empty" issued READY one read too
// early, the queued ENTER became the release marker, and the operator's
// release press ended the run). Any other input (a pipe, /dev/null) keeps
// its end-of-input and error behavior: nothing more can arrive from it.
inline KeyRead readKeys() {
  detail::configureKeyInput();
  static const bool terminal = isatty(STDIN_FILENO) == 1;
  char buf[256];
  const ssize_t n = read(STDIN_FILENO, buf, sizeof buf);
  if (n > 0) {
    return std::memchr(buf, '\n', static_cast<std::size_t>(n)) != nullptr
               ? KeyRead::kEnter
               : KeyRead::kOther;
  }
  if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
    return KeyRead::kEmpty;
  }
  if (terminal || (n < 0 && errno == EINTR)) return KeyRead::kOther;
  return KeyRead::kEmpty;
}

// Nonblocking check for the ENTER key: ENTER is a newline. Bytes without
// one are discarded and never count (review finding), and EOF on a piped
// stdin must never read as a keypress. Presses that arrive in one read
// are one press.
inline bool pollEnterKey() { return readKeys() == KeyRead::kEnter; }

// Whatever is waiting on standard input before the run is live was typed
// before it, and is discarded. At most this many non-blocking reads per
// cycle (a terminal returns one line per read), so a cycle stays short.
inline constexpr int kStaleKeyReads = 16;

// One cycle's share of the startup drain. True once a read has found
// standard input EMPTY: only then may READY be issued and a key accepted.
// False when the reads were used up with input still arriving: the caller
// continues on the next cycle (review finding: stopping after one cycle's
// reads let the next stale line become the release marker).
inline bool drainStaleKeys() {
  for (int i = 0; i < kStaleKeyReads; ++i) {
    if (readKeys() == KeyRead::kEmpty) return true;
  }
  return false;
}

}  // namespace rtctrl::util
