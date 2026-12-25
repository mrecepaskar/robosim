// The pictures of cameras as video: streams that players and ground stations understand, and files.
#pragma once

#include <atomic>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace robosim {

struct VideoFormat {
  std::string codec;           // h264, h265, mjpeg, raw or ffv1; empty: as usual for the target
  std::string pixels;          // of raw video: yuv420p, nv12, yuyv422, uyvy422, rgb24, gray; empty: yuv420p
  double bitrate = 0;          // kbit/s; 0: by the size of the picture
  uint32_t width = 0, height = 0;  // 0: as the camera
  double rate = 0;             // pictures a second at most; 0: all
  double keys = 1;             // seconds between pictures that stand alone
  uint32_t sound = 0;          // samples a second of the sound in a file; 0: silent
};

class VideoOutput;
class VideoServer;

/// Where a camera hands in its finished pictures.
class VideoTap {
 public:
  VideoTap(std::string name_, uint32_t width_, uint32_t height_, double rate_, uint64_t id_ = 0) : name(std::move(name_)), width(width_), height(height_), rate(rate_ > 0 ? rate_ : 30), id(id_) {}
  ~VideoTap();
  /// Somebody waits for pictures. Without anybody a camera draws nothing.
  bool Wanted() const { return wanted_; }
  void Frame(int64_t time, const uint8_t *rgb);
  void Add(std::shared_ptr<VideoOutput> output);
  void Remove(const VideoOutput *output);
  const std::string name;  // MODEL/SENSOR, fit for an address
  const uint32_t width, height;
  const double rate;
  const uint64_t id;  // the sensor in the world

 private:
  std::atomic<bool> wanted_{false};
  std::mutex mutex_;
  std::vector<std::shared_ptr<VideoOutput>> outputs_;
};

/// Hands on what is heard: the time of the first sample and pressures in pascal. False: no more, please.
using SoundSink = std::function<bool(double time, const std::vector<float> &pascal)>;
/// A microphone that is there: its rate, and how to begin.
struct SoundLine {
  uint32_t rate = 0;
  std::function<void(SoundSink)> begin;
};

/// All cameras of a world, what they send, and the server where everybody can fetch it.
class VideoHub {
 public:
  VideoHub();
  ~VideoHub();
  /// A camera. The name gets a number when there is one already. It leaves with its last owner.
  std::shared_ptr<VideoTap> Tap(const std::string &name, uint32_t width, uint32_t height, double rate, uint64_t id = 0);
  /// Where the sound of films comes from: hearing.hpp.
  std::function<SoundLine(const std::string &microphone, uint64_t place)> listen;
  /// "camera=NAME to=rtp://127.0.0.1:5600 codec=h264", "stop=TARGET", "listen=127.0.0.1 port=8554"; docs/video.md.
  std::string Tell(const std::string &words);

 private:
  friend class VideoServer;
  struct Sent {
    std::weak_ptr<VideoTap> tap;
    std::shared_ptr<VideoOutput> output;
    std::string to;
  };
  std::shared_ptr<VideoTap> Find(const std::string &name);
  std::string Names();
  std::mutex mutex_;
  std::map<std::string, std::weak_ptr<VideoTap>> taps_;
  std::vector<Sent> sent_;
  std::unique_ptr<VideoServer> server_;
};

/// A name that can stand in an address.
std::string PlainName(const std::string &name);

}  // namespace robosim
