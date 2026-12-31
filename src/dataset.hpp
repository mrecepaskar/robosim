// Pictures for training, straight to files: what the cameras see, and for each picture which thing
// every pixel shows, how far it is, and a box around each thing.
#pragma once

#include <condition_variable>
#include <cstdint>
#include <deque>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "backend.hpp"

namespace robosim {

class Collector {
 public:
  // The folder must be new or empty. `every`: seconds of simulation between two pictures of a camera.
  // `trees`: trees and bushes up to so many metres from the camera are things of their own; 0: they belong to the landscape.
  Collector(const std::string &folder, double every, const std::string &world, double trees = 0);
  ~Collector();  // writes all that is left
  // What the host draws next.
  void Saw(std::shared_ptr<const Snapshot> now);
  // Whether a picture of that moment is wanted.
  bool Wants(rs_id camera);
  // The finished picture. Waits when the disk or the rays cannot keep up, so no picture is lost.
  void Take(rs_id camera, int64_t time, std::vector<uint8_t> &&rgb, std::shared_ptr<const CameraLook> look);
  uint64_t Count() const;

 private:
  struct Job {
    rs_id camera;
    std::shared_ptr<const Snapshot> then;
    std::vector<uint8_t> rgb;
    std::shared_ptr<const CameraLook> look;
  };
  struct Writer;
  void Run();
  std::unique_ptr<Writer> writer_;  // used by the thread only
  int64_t every_;
  mutable std::mutex mutex_;
  std::condition_variable changed_;
  std::shared_ptr<const Snapshot> seen_;
  std::map<std::pair<int64_t, rs_id>, std::shared_ptr<const Snapshot>> wanted_;
  std::map<rs_id, int64_t> last_;
  std::deque<Job> jobs_;
  uint64_t count_ = 0;
  bool stop_ = false;
  std::thread thread_;
};

}  // namespace robosim
