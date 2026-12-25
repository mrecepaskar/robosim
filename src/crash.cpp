// When the program dies of a mistake it says where, on the terminal and in a file, so that a crash that nobody can repeat can still be found.
#include <csignal>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <iterator>

#include <execinfo.h>
#include <fcntl.h>
#include <pthread.h>
#include <unistd.h>

#include "robosim/core.h"

namespace {
constexpr int kSignals[] = {SIGSEGV, SIGBUS, SIGILL, SIGFPE, SIGABRT};
struct sigaction before[std::size(kSignals)];
char file[1024];
volatile sig_atomic_t told = 0;

// Only what may be called within a signal handler.
void Say(int to, const char *text) {
  if (write(to, text, std::strlen(text)) < 0) return;
}
void Say(int to, long number) {
  char digits[24], *p = digits + sizeof digits;
  *--p = 0;
  const bool below = number < 0;
  unsigned long n = below ? 0ul - static_cast<unsigned long>(number) : static_cast<unsigned long>(number);
  do *--p = static_cast<char>('0' + n % 10);
  while (n /= 10);
  if (below) *--p = '-';
  Say(to, p);
}

void Tell(int signal, siginfo_t *info, void *) {
  int which = 0;
  while (kSignals[which] != signal) ++which;
  if (!told) {
    told = 1;
    void *way[64];
    const int many = backtrace(way, 64);
    char thread[32] = "";
    pthread_getname_np(pthread_self(), thread, sizeof thread);
    const int out = file[0] ? open(file, O_WRONLY | O_CREAT | O_APPEND | O_CLOEXEC, 0600) : -1;
    for (const int to : {out, STDERR_FILENO}) {
      if (to < 0) continue;
      Say(to, "\n[robosim] crashed: signal "), Say(to, signal), Say(to, ", code "), Say(to, info->si_code), Say(to, ", time "), Say(to, static_cast<long>(time(nullptr)));
      Say(to, ", thread "), Say(to, thread), Say(to, "\n");
      backtrace_symbols_fd(way, many, to);
      if (to == STDERR_FILENO && out >= 0) Say(to, "[robosim] this is also in "), Say(to, file), Say(to, "; please send it with a report\n");
    }
    if (out >= 0) close(out);
  }
  // Whoever was there before, or the end, gets the same fault again.
  sigaction(signal, &before[which], nullptr);
  if (info->si_code <= 0) raise(signal);
}
}  // namespace

extern "C" void rs_tell_crashes(const char *to) {
  std::snprintf(file, sizeof file, "%s", to ? to : "");
  void *first[1];
  backtrace(first, 1);  // loads what it needs now, not in the handler
  struct sigaction ours{};
  ours.sa_sigaction = Tell;
  ours.sa_flags = SA_SIGINFO | SA_ONSTACK;
  sigemptyset(&ours.sa_mask);
  for (size_t i = 0; i < std::size(kSignals); ++i) {
    struct sigaction old{};
    sigaction(kSignals[i], &ours, &old);
    if (!(old.sa_flags & SA_SIGINFO) || old.sa_sigaction != Tell) before[i] = old;
  }
}
