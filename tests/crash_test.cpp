// A program that dies of a mistake says where, and dies as it would have without that.
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <string>

#include <sys/wait.h>
#include <unistd.h>

#include "robosim/core.h"

extern "C" __attribute__((noinline)) void read_from_nowhere(volatile int *at) { *at = 1; }

static int theirs = 0;
static void Theirs(int) { theirs = 1, _exit(77); }

static std::string Crash(const char *file, int kind, int &status) {
  std::remove(file);
  std::fflush(stdout);
  if (const pid_t child = fork()) {
    waitpid(child, &status, 0);
    std::stringstream text;
    text << std::ifstream(file).rdbuf();
    return text.str();
  }
  if (kind == 2) std::signal(SIGSEGV, Theirs);
  rs_tell_crashes(file);
  rs_tell_crashes(file);  // twice does no harm
  if (kind == 1) std::abort();
  read_from_nowhere(nullptr);
  _exit(0);
}

#define CHECK(ok) \
  do { if (!(ok)) { std::printf("FAIL line %d: %s\n%s\n", __LINE__, #ok, text.c_str()); return 1; } } while (0)

int main(int, char **argv) {
  int status = 0;
  std::string text = Crash(argv[1], 0, status);
  CHECK(WIFSIGNALED(status) && WTERMSIG(status) == SIGSEGV);
  CHECK(text.find("crashed: signal 11") != std::string::npos && text.find("read_from_nowhere") != std::string::npos && text.find("main") != std::string::npos);
  text = Crash(argv[1], 1, status);
  CHECK(WIFSIGNALED(status) && WTERMSIG(status) == SIGABRT && text.find("signal 6") != std::string::npos);
  text = Crash(argv[1], 2, status);  // the handler of the host still gets its turn
  CHECK(WIFEXITED(status) && WEXITSTATUS(status) == 77 && text.find("signal 11") != std::string::npos);
  std::puts("crash: ok");
}
