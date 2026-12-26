// Work in parts, side by side.
//
// The threads stay for good, and not only because that is faster. Unreal loads the core into its own link namespace (dlmopen), where
// it has its own C library and heap. With glibc 2.39 a thread that begins and ends there takes 752 bytes from the heap of the host
// and gives them back to the other one (measured; it is the thread-local memory of libstdc++ and others). Hundreds of threads a
// second bring the program down that way after a few seconds. So: no std::async in the core, and no thread for a single picture.
#pragma once

#include <algorithm>
#include <atomic>
#include <condition_variable>
#include <cstddef>
#include <deque>
#include <exception>
#include <functional>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

namespace robosim {

class Crew {
 public:
  static Crew &Get() {
    static Crew crew;
    return crew;
  }

  // Calls `work` for 0 to `parts` - 1, here and in the threads that are free. Any thread may call it, one of these too.
  void Do(size_t parts, const std::function<void(size_t part)> &work) {
    if (parts <= 1) {
      if (parts) work(0);
      return;
    }
    const auto job = std::make_shared<Job>(work, parts);
    {
      std::lock_guard lock(mutex_);
      jobs_.push_back(job);
    }
    parts > 2 ? wake_.notify_all() : wake_.notify_one();
    job->Help();
    std::unique_lock lock(job->mutex);
    job->ended.wait(lock, [&] { return job->done == parts; });
    if (job->wrong) std::rethrow_exception(job->wrong);
  }

  size_t Size() const { return threads_.size(); }

  Crew(const Crew &) = delete;
  Crew &operator=(const Crew &) = delete;

 private:
  struct Job {
    Job(const std::function<void(size_t)> &what, size_t many) : work(what), parts(many) {}
    void Help() {
      for (size_t part; (part = next++) < parts;) {
        std::exception_ptr failed;
        try {
          work(part);
        } catch (...) {
          failed = std::current_exception();
        }
        std::lock_guard lock(mutex);
        if (failed && !wrong) wrong = failed;
        if (++done == parts) ended.notify_all();
      }
    }
    const std::function<void(size_t)> &work;  // there until all parts are done
    const size_t parts;
    std::atomic<size_t> next{0};
    std::mutex mutex;  // for all below
    std::condition_variable ended;
    size_t done = 0;
    std::exception_ptr wrong;
  };

  Crew() {
    const unsigned many = std::clamp(std::thread::hardware_concurrency() * 2 / 3, 2u, 16u) - 1;  // the rest is for the host
    for (unsigned n = 0; n < many; ++n) threads_.emplace_back([this] { Run(); });
  }
  ~Crew() {
    {
      std::lock_guard lock(mutex_);
      stop_ = true;
    }
    wake_.notify_all();
    for (auto &t : threads_) t.join();
  }
  void Run() {
    std::unique_lock lock(mutex_);
    for (;;) {
      wake_.wait(lock, [&] { return stop_ || !jobs_.empty(); });
      if (stop_) return;
      const auto job = jobs_.front();
      if (job->next >= job->parts) {
        jobs_.pop_front();
        continue;
      }
      lock.unlock();
      job->Help();
      lock.lock();
    }
  }

  std::mutex mutex_;
  std::condition_variable wake_;
  std::deque<std::shared_ptr<Job>> jobs_;
  bool stop_ = false;
  std::vector<std::thread> threads_;
};

/// Calls `work` for the parts of 0 to `count`, side by side. Little work stays in this thread.
inline void InParts(size_t count, const std::function<void(size_t from, size_t to)> &work, size_t threads = 4) {
  const size_t parts = count > 10000 ? threads : 1;
  Crew::Get().Do(parts, [&](size_t part) { work(count * part / parts, count * (part + 1) / parts); });
}

}  // namespace robosim
