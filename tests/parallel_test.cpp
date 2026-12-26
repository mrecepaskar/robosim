// Work in parts: each part once, also from many threads and within a part, a fault comes back, and the threads stay.
#include "parallel.hpp"

#include <cstdio>
#include <set>
#include <stdexcept>

using namespace robosim;
namespace {
int failures = 0;
void True(const char *what, bool ok) {
  std::printf("%-4s %s\n", ok ? "ok" : "FAIL", what);
  failures += !ok;
}
}  // namespace

int main() {
  std::vector<int> times(100003);
  InParts(times.size(), [&](size_t from, size_t to) { for (size_t i = from; i < to; ++i) ++times[i]; });
  True("each once", std::all_of(times.begin(), times.end(), [](int n) { return n == 1; }));

  size_t little = 0;
  const auto here = std::this_thread::get_id();
  bool stayed = true;
  InParts(500, [&](size_t from, size_t to) { little += to - from, stayed = std::this_thread::get_id() == here; });
  True("little work stays in this thread", little == 500 && stayed);

  std::atomic<size_t> sum{0};
  std::vector<std::thread> callers;
  for (int t = 0; t < 12; ++t)
    callers.emplace_back([&] {
      for (int n = 0; n < 200; ++n) Crew::Get().Do(7, [&](size_t) { Crew::Get().Do(3, [&](size_t part) { sum += part + 1; }); });
    });
  for (auto &t : callers) t.join();
  True("from many threads, one within the other", sum == 12u * 200 * 7 * 6);

  bool caught = false;
  std::atomic<int> done{0};
  try {
    Crew::Get().Do(20, [&](size_t part) {
      ++done;
      if (part == 5) throw std::runtime_error("part 5");
    });
  } catch (const std::runtime_error &e) {
    caught = std::string(e.what()) == "part 5";
  }
  True("a fault comes back when all is done", caught && done == 20);

  std::mutex mutex;
  std::set<std::thread::id> seen;
  for (int n = 0; n < 2000; ++n)
    Crew::Get().Do(4, [&](size_t) {
      std::lock_guard lock(mutex);
      seen.insert(std::this_thread::get_id());
    });
  True("the threads stay", seen.size() <= Crew::Get().Size() + 1);
  std::printf("%zu threads\n", Crew::Get().Size());
  return failures != 0;
}
