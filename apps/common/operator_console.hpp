// The operator's console as seen from a control thread that must never
// block on it (x7_float --loop reply: the thread that writes the release
// cue is the only one doing the bus IO), and the release cue's
// confirmation on top of it.
//
// CueConsole writes whole lines to standard output without ever waiting,
// asks the OS how much of what was written there the reader has not taken
// yet, and discards untaken output where the OS allows it. What each kind
// of standard output lets us observe (measured on Linux 7.0, 2026-11-28):
//  * pipe or FIFO: FIONREAD on the write end counts the bytes in the pipe,
//    so "nothing pending" means the process at the other end has read()
//    everything (what it then does with it, e.g. tee to a terminal, is not
//    visible). A full pipe (64 KiB) refuses a write; a line below PIPE_BUF
//    is written whole or not at all. Nothing can be discarded;
//  * socket: SIOCOUTQ counts what the peer has not taken (a Unix socket:
//    the buffer memory of the unread data; TCP: the unacknowledged bytes).
//    A full socket buffer refuses a write. Nothing can be discarded;
//  * terminal: TIOCOUTQ counts the bytes queued for the device. On a
//    pseudo-terminal (every terminal emulator, ssh, tmux) it is ALWAYS 0:
//    with 17 kB written and never read by the master, TIOCOUTQ on the slave
//    read 0, only the master's FIONREAD saw them. There, "delivered" can
//    only mean "accepted in full by the terminal without blocking". A
//    flow-stopped terminal (Ctrl-S, IXON) refuses every write (EAGAIN),
//    and so does one whose master has about 15 to 17 kB unread; an
//    emulator that has stopped reading, or is slow to draw, with room left
//    in that buffer, is not visible. tcflush(TCOFLUSH) discards what the
//    slave has queued but the master has not yet taken into its own input
//    (on the pty pair above it dropped 13 kB; the 4 kB already in the
//    master's line discipline stayed readable);
//  * regular file or /dev/null: there is no reader to wait for, so nothing
//    is ever pending (a regular file's writes can still wait on its
//    storage, e.g. a network file system, which this cannot see).
// Any other kind of standard output (another character device, a closed
// descriptor) is refused by open().
//
// It writes through its OWN open file description where the descriptor's
// flags matter, never by setting O_NONBLOCK on standard output itself:
// file status flags belong to the open file description, which the shell,
// a pager or tee may share. A pipe, FIFO or terminal is opened again
// through /proc/self/fd with O_NONBLOCK; a socket cannot be (ENXIO), so
// it is written with send(MSG_DONTWAIT), which is non-blocking for that
// call only; a regular file is dup()ed, sharing its offset, so the lines
// land in order with stdio's later output (an O_APPEND description of its
// own would leave standard output's offset behind them, and stdio's next
// write would overwrite them). Stdio's buffer is not involved: text
// printed with stdio before the direct writes must be flushed first.
//
// Each write and discard holds SIGPIPE and SIGTTOU blocked in the calling
// thread for its duration: a pipe without a reader then fails the write
// with EPIPE instead of killing the process (the SIGPIPE it raises is
// taken before the mask is restored), and a write (with TOSTOP) or
// tcflush from a background process group goes ahead instead of stopping
// the process (the kernel does not send SIGTTOU while it is blocked). No
// call here sleeps or waits: each is a handful of system calls.
#pragma once

#include <fcntl.h>
#include <linux/sockios.h>
#include <pthread.h>
#include <signal.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/sysmacros.h>
#include <termios.h>
#include <unistd.h>

#include <cerrno>
#include <cmath>
#include <cstddef>
#include <cstring>
#include <ctime>
#include <string>

namespace x7 {

class CueConsole {
 public:
  enum class Kind { kNone, kPipe, kSocket, kTerminal, kFile, kNull };

  CueConsole() = default;
  CueConsole(const CueConsole&) = delete;
  CueConsole& operator=(const CueConsole&) = delete;
  ~CueConsole() {
    if (owned_ && fd_ >= 0) ::close(fd_);
  }

  // Sets up the path to `target` (STDOUT_FILENO in the apps), once. False,
  // with why, for a closed descriptor, an unsupported kind, or an output
  // queue that cannot be queried.
  bool open(int target, std::string* why) {
    struct stat st {};
    if (fd_ >= 0) return fail(why, "the console is already set up");
    if (::fstat(target, &st) != 0) {
      return fail(why, "standard output is not open");
    }
    if (S_ISREG(st.st_mode) ||
        (S_ISCHR(st.st_mode) && st.st_rdev == makedev(1, 3))) {
      fd_ = ::fcntl(target, F_DUPFD_CLOEXEC, 0);
      owned_ = fd_ >= 0;
      kind_ = S_ISREG(st.st_mode) ? Kind::kFile : Kind::kNull;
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
                       "socket, a regular file nor /dev/null: what its "
                       "reader has taken cannot be observed");
    }
    if (fd_ < 0) {
      const int e = errno;
      kind_ = Kind::kNone;
      return fail(why, std::string("cannot open standard output (") +
                           name(kindOf(st)) + ") without blocking: " +
                           std::strerror(e));
    }
    if (pending() < 0) {
      const int e = errno;
      return fail(why, std::string("cannot query the output queue of "
                                   "standard output (") +
                           name(kind_) + "): " + std::strerror(e));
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
      case Kind::kFile: return "regular file";
      case Kind::kNull: return "/dev/null";
    }
    return "unknown";
  }

  // One non-blocking write of the whole line. True only when every byte
  // was accepted; *written (optional) is what was, 0 on a refusal. Never
  // retried: a refused or partial line stays so.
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

  // Bytes written to standard output that its reader has not taken yet,
  // as far as the OS tells (see the top of this file: always 0 on a
  // pseudo-terminal, a regular file or /dev/null); -1 when the query
  // fails. Covers everything written there, by stdio as well.
  long pending() const {
    int n = 0;
    switch (kind_) {
      case Kind::kPipe:
        if (::ioctl(fd_, FIONREAD, &n) != 0) return -1;
        return n;
      case Kind::kSocket:
        if (::ioctl(fd_, SIOCOUTQ, &n) != 0) return -1;
        return n;
      case Kind::kTerminal:
        if (::ioctl(fd_, TIOCOUTQ, &n) != 0) return -1;
        return n;
      case Kind::kFile:
      case Kind::kNull:
        return 0;
      case Kind::kNone:
        break;
    }
    errno = EBADF;
    return -1;
  }

  // Discards output the reader has not taken, where the OS allows it (a
  // terminal: tcflush TCOFLUSH, see above for how much that reaches on a
  // pseudo-terminal). False where it cannot (pipe, socket) or fails.
  bool discard() {
    if (kind_ != Kind::kTerminal) return false;
    const SignalHold hold;
    return ::tcflush(fd_, TCOFLUSH) == 0;
  }

 private:
  // SIGPIPE and SIGTTOU blocked in this thread for one call (see the top
  // of this file); a SIGPIPE the call raised is taken before the old mask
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

  static Kind kindOf(const struct stat& st) {
    if (S_ISFIFO(st.st_mode)) return Kind::kPipe;
    if (S_ISSOCK(st.st_mode)) return Kind::kSocket;
    if (S_ISREG(st.st_mode)) return Kind::kFile;
    if (S_ISCHR(st.st_mode)) {
      return st.st_rdev == makedev(1, 3) ? Kind::kNull : Kind::kTerminal;
    }
    return Kind::kNone;
  }

  static bool fail(std::string* why, const std::string& text) {
    if (why != nullptr) *why = text;
    return false;
  }

  int fd_ = -1;
  bool owned_ = false;
  Kind kind_ = Kind::kNone;
};

// The release cue of a supported arm, confirmed before the release counts
// (x7_float --loop reply; review finding: a cue written by a blocking
// printf on the bus thread could reach the operator after the run had
// stopped and torque was gone). The operator presses the marker key while
// still supporting the arm; then:
//  1. press(): when output written earlier is still pending (the reader is
//     stalled), the cue is NOT written and has failed (kBacklog). Else the
//     cue line is written once, without blocking; a line not accepted in
//     full has failed (kRefused). Otherwise the cue is pending;
//  2. poll(), on each later cycle: past the bound (run time since the
//     press) the cue has failed (kUnconfirmed); else, with nothing pending
//     on the console, it is confirmed, and only then does the release
//     count. One cheap query per cycle, while pending only;
//  3. retract(), on a failed cue or when the run ends with the cue still
//     pending (kRunEnded): when any of the cue reached the console,
//     untaken output is discarded where possible and one retraction line
//     is written without blocking, directly after the cue in the stream
//     (after a newline when only part of the cue was written), so that an
//     obsolete cue displayed late is followed by "keep supporting".
// What "nothing pending" means depends on the console (CueConsole above):
// read by the process at the other end of a pipe; taken by the peer of a
// socket; on a pseudo-terminal, a regular file or /dev/null, accepted in
// full by the write, so confirmation follows on the next cycle.
template <class Console>
class ReleaseCueT {
 public:
  enum class State { kIdle, kPending, kConfirmed, kFailed };
  enum class Failure { kNone, kBacklog, kRefused, kUnconfirmed, kRunEnded };

  static constexpr const char* kRetraction =
      "RELEASE CUE VOID: KEEP SUPPORTING THE ARM, the run is ending and the "
      "arm goes limp\n";

  ReleaseCueT(Console& console, double bound_s)
      : console_(console), bound_s_(bound_s) {}

  // The marker press at run time t, with the cue line to show (n bytes).
  // Only from kIdle; returns the new state.
  State press(double t, const char* line, std::size_t n) {
    if (state_ != State::kIdle) return state_;
    press_t_ = t;
    // Earlier output not yet taken (or a failed query): the reader is not
    // keeping up, and a cue queued behind it could appear arbitrarily late.
    if (console_.pending() != 0) return failed(Failure::kBacklog);
    cue_size_ = n;
    if (!console_.writeLine(line, n, &cue_written_)) {
      return failed(Failure::kRefused);
    }
    state_ = State::kPending;
    return state_;
  }

  // A later cycle at run time t: confirms or fails a pending cue.
  State poll(double t) {
    if (state_ != State::kPending) return state_;
    if (t - press_t_ > bound_s_) return failed(Failure::kUnconfirmed);
    if (console_.pending() == 0) {
      state_ = State::kConfirmed;
      confirm_t_ = t;
    }
    return state_;
  }

  // Voids a failed cue, or a pending one (the run ended before it was
  // confirmed): the discard and the retraction line, when any of the cue
  // reached the console. Once; nothing for an idle or confirmed cue.
  void retract() {
    if (state_ == State::kPending) (void)failed(Failure::kRunEnded);
    if (state_ != State::kFailed || retract_done_) return;
    retract_done_ = true;
    if (cue_written_ == 0) return;  // nothing obsolete in the stream
    retracted_ = true;
    (void)console_.discard();
    // After a partial cue, the retraction starts on a line of its own.
    char line[160];
    const std::size_t text = std::strlen(kRetraction);
    std::size_t n = 0;
    if (cue_written_ < cue_size_) line[n++] = '\n';
    std::memcpy(line + n, kRetraction, text);
    n += text;
    retraction_written_ = console_.writeLine(line, n);
  }

  State state() const { return state_; }
  Failure failure() const { return failure_; }
  bool pressed() const { return state_ != State::kIdle; }
  // Run time of the press and of the confirmation; NaN until they happen.
  double pressTime() const { return press_t_; }
  double confirmTime() const { return confirm_t_; }
  double bound() const { return bound_s_; }
  // A retraction line was attempted (some of the cue had been written),
  // and whether the console accepted it in full.
  bool retracted() const { return retracted_; }
  bool retractionWritten() const { return retraction_written_; }

  // A short phrase for the failure, for the console after the run.
  const char* describeFailure() const {
    switch (failure_) {
      case Failure::kNone: return "none";
      case Failure::kBacklog:
        return "earlier console output was still unread at the marker (or "
               "the console could not tell), so the cue was not written";
      case Failure::kRefused:
        return "the console did not accept the cue line without blocking";
      case Failure::kUnconfirmed:
        return "the console did not take the cue line within the bound";
      case Failure::kRunEnded:
        return "the run ended before the console took the cue line";
    }
    return "unknown";
  }

 private:
  State failed(Failure why) {
    state_ = State::kFailed;
    failure_ = why;
    return state_;
  }

  Console& console_;
  double bound_s_;
  State state_ = State::kIdle;
  Failure failure_ = Failure::kNone;
  double press_t_ = std::nan("");
  double confirm_t_ = std::nan("");
  std::size_t cue_size_ = 0;
  std::size_t cue_written_ = 0;
  bool retract_done_ = false;
  bool retracted_ = false;
  bool retraction_written_ = false;
};

using ReleaseCue = ReleaseCueT<CueConsole>;

}  // namespace x7
