#pragma once

#include <fcntl.h>
#include <pthread.h>
#include <signal.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/sysmacros.h>
#include <unistd.h>

#include <cerrno>
#include <cstddef>
#include <cstring>
#include <ctime>
#include <string>

namespace rtctrl::util {

// The operator's console as seen from a control thread that must never
// block on it (for example x7_float --loop reply: the thread that writes
// the console lines is the only one doing the bus IO).
//
// OperatorConsole writes whole lines to standard output without ever
// waiting. A line it reports as written was ACCEPTED by the OS, nothing
// more: whether and when the operator sees it cannot be known. On a
// pseudo-terminal (every terminal emulator, ssh, tmux) the slave's
// TIOCOUTQ is ALWAYS 0 (Linux 7.0, measured 2026-11-28: with 17 kB written
// and never read by the master it read 0; only the master's FIONREAD saw
// them), so an emulator that has stopped reading, or is slow to draw, can
// show a line long after it was written, even after the program has
// exited; a pipe's reader can do the same with whatever it has read. So
// nothing written here is ever confirmed, and nothing the operator does
// may depend on a line having been seen: a line is a report that can
// arrive late or never (x7_float's reply protocol never tells the operator
// to let go). What each kind of standard output does with a write:
//  * pipe or FIFO: a full pipe (64 KiB) refuses it; a line below PIPE_BUF
//    is written whole or not at all;
//  * socket: a full socket buffer refuses it;
//  * terminal: a flow-stopped terminal (Ctrl-S, IXON) refuses every write
//    (EAGAIN), and so does one whose master has about 15 to 17 kB unread;
//  * /dev/null: takes every line at once.
// A regular file is refused by open(): a write to it can wait on its
// storage (a journal commit, a network file system) inside the control
// loop. Pipe the output instead (`| tee file`). Any other kind of standard
// output (another character device, a closed descriptor) is refused too.
//
// It writes through its OWN open file description where the descriptor's
// flags matter, never by setting O_NONBLOCK on standard output itself:
// file status flags belong to the open file description, which the shell,
// a pager or tee may share. A pipe, FIFO or terminal is opened again
// through /proc/self/fd with O_NONBLOCK; a socket cannot be (ENXIO), so
// it is written with send(MSG_DONTWAIT), which is non-blocking for that
// call only; /dev/null is dup()ed (its write never waits). Stdio's buffer
// is not involved: text printed with stdio before the direct writes must
// be flushed first.
//
// Each write holds SIGPIPE and SIGTTOU blocked in the calling thread for
// its duration: a pipe without a reader then fails the write with EPIPE
// instead of killing the process (the SIGPIPE it raises is taken before
// the mask is restored), and a write (with TOSTOP) from a background
// process group goes ahead instead of stopping the process (the kernel
// does not send SIGTTOU while it is blocked). No call here sleeps or
// waits: each is a handful of system calls.
class OperatorConsole {
 public:
  enum class Kind { kNone, kPipe, kSocket, kTerminal, kNull };

  OperatorConsole() = default;
  OperatorConsole(const OperatorConsole&) = delete;
  OperatorConsole& operator=(const OperatorConsole&) = delete;
  ~OperatorConsole() {
    if (owned_ && fd_ >= 0) ::close(fd_);
  }

  // Sets up the path to `target` (STDOUT_FILENO in the apps), once. False,
  // with why, for a closed descriptor, a regular file, an unsupported
  // kind, or a descriptor that cannot be opened again without blocking.
  bool open(int target, std::string* why) {
    struct stat st {};
    if (fd_ >= 0) return fail(why, "the console is already set up");
    if (::fstat(target, &st) != 0) {
      return fail(why, "standard output is not open");
    }
    if (S_ISREG(st.st_mode)) {
      return fail(why, "standard output is a regular file, and a write to "
                       "it can wait on its storage inside the control "
                       "loop: pipe the output instead (e.g. | tee file)");
    }
    if (S_ISCHR(st.st_mode) && st.st_rdev == makedev(1, 3)) {
      fd_ = ::fcntl(target, F_DUPFD_CLOEXEC, 0);
      owned_ = fd_ >= 0;
      kind_ = Kind::kNull;
    } else if (S_ISSOCK(st.st_mode)) {
      fd_ = target;  // send(MSG_DONTWAIT): this call only, no flag change
      owned_ = false;
      kind_ = Kind::kSocket;
    } else if (S_ISFIFO(st.st_mode) ||
               (S_ISCHR(st.st_mode) && ::isatty(target) == 1)) {
      const std::string path = "/proc/self/fd/" + std::to_string(target);
      fd_ = ::open(path.c_str(),
                   O_WRONLY | O_NONBLOCK | O_NOCTTY | O_CLOEXEC);
      owned_ = fd_ >= 0;
      kind_ = S_ISFIFO(st.st_mode) ? Kind::kPipe : Kind::kTerminal;
    } else {
      return fail(why, "standard output is neither a terminal, a pipe, a "
                       "socket nor /dev/null, so it cannot be written "
                       "without blocking");
    }
    if (fd_ < 0) {
      const int e = errno;
      const Kind kind = kind_;
      kind_ = Kind::kNone;
      return fail(why, std::string("cannot open standard output (") +
                           name(kind) + ") without blocking: " +
                           std::strerror(e));
    }
    return true;
  }

  Kind kind() const { return kind_; }

  static const char* name(Kind kind) {
    switch (kind) {
      case Kind::kNone: return "none";
      case Kind::kPipe: return "pipe";
      case Kind::kSocket: return "socket";
      case Kind::kTerminal: return "terminal";
      case Kind::kNull: return "/dev/null";
    }
    return "unknown";
  }

  // One non-blocking write of the whole line. True only when every byte
  // was accepted (which says nothing about the operator having seen it);
  // *written (optional) is what was, 0 on a refusal. Never retried: a
  // refused or partial line stays so.
  bool writeLine(const char* data, std::size_t n,
                 std::size_t* written = nullptr) {
    if (written != nullptr) *written = 0;
    if (fd_ < 0) return false;
    ssize_t r = 0;
    {
      const SignalHold hold;
      r = kind_ == Kind::kSocket
              ? ::send(fd_, data, n, MSG_DONTWAIT | MSG_NOSIGNAL)
              : ::write(fd_, data, n);
    }
    if (r < 0) return false;
    if (written != nullptr) *written = static_cast<std::size_t>(r);
    return static_cast<std::size_t>(r) == n;
  }

 private:
  // SIGPIPE and SIGTTOU blocked in this thread for one call (see the
  // class comment); a SIGPIPE the call raised is taken before the old mask
  // returns, unless the thread already had SIGPIPE blocked.
  class SignalHold {
   public:
    SignalHold() {
      sigset_t held;
      sigemptyset(&held);
      sigaddset(&held, SIGPIPE);
      sigaddset(&held, SIGTTOU);
      pthread_sigmask(SIG_BLOCK, &held, &old_);
    }
    SignalHold(const SignalHold&) = delete;
    SignalHold& operator=(const SignalHold&) = delete;
    ~SignalHold() {
      const int saved = errno;
      sigset_t pending;
      if (!sigismember(&old_, SIGPIPE) && sigpending(&pending) == 0 &&
          sigismember(&pending, SIGPIPE)) {
        sigset_t pipe;
        sigemptyset(&pipe);
        sigaddset(&pipe, SIGPIPE);
        const timespec now{0, 0};
        (void)sigtimedwait(&pipe, nullptr, &now);
      }
      pthread_sigmask(SIG_SETMASK, &old_, nullptr);
      errno = saved;
    }

   private:
    sigset_t old_;
  };

  static bool fail(std::string* why, const std::string& text) {
    if (why != nullptr) *why = text;
    return false;
  }

  int fd_ = -1;
  bool owned_ = false;
  Kind kind_ = Kind::kNone;
};

}  // namespace rtctrl::util
