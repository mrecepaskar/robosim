// Encodes the pictures of one camera on a thread of its own and hands them on. Used by video.cpp and video_server.cpp.
#pragma once

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "video.hpp"

struct AVCodecContext;
struct AVFormatContext;
struct AVFrame;
struct AVStream;
struct AVPacket;
struct SwsContext;

namespace robosim {

struct Picture {
  int64_t time;
  std::vector<uint8_t> rgb;
};

struct Heard {
  double time;  // of the first sample, seconds
  std::vector<float> samples;  // pascal
};

class VideoOutput {
 public:
  enum class Way { kFile, kRtp, kTs, kPictures };  // pictures: each encoded one alone, for HTTP
  using Send = std::function<void(const uint8_t *data, size_t size)>;
  /// `file` for kFile, `send` for the others: one packet of the network, or one picture.
  VideoOutput(Way way, VideoFormat format, uint32_t width, uint32_t height, double rate, const std::string &file, Send send);
  ~VideoOutput();
  void Put(const std::shared_ptr<const Picture> &picture);
  /// Sound of a file whose format asks for it, format.sound samples a second. False: over, no more is wanted.
  bool Hear(double time, const std::vector<float> &pascal);
  /// Encodes what waits and closes the file. Nothing is sent after this.
  void Finish();
  void WantKey() { key_ = true; }
  std::string Sdp() const { return sdp_; }
  const VideoFormat &Format() const { return format_; }
  uint64_t Frames() const { return frames_; }
  uint64_t Bytes() const { return bytes_; }
  uint64_t Missed() const { return missed_; }
  std::string Error() const;

 private:
  void Open(const std::string &file);
  void Close();
  void Run();
  void Encode(const Picture *picture);
  void OpenSound(const std::string &ending);
  void EncodeSound(bool end);
  static int Write(void *self, const uint8_t *data, int size);

  const Way way_;
  VideoFormat format_;
  const uint32_t from_width_, from_height_;
  Send send_;
  std::string sdp_, error_;
  AVCodecContext *codec_ = nullptr;
  AVFormatContext *muxer_ = nullptr;
  bool headers_ = false;  // puts the parameters before every key picture
  AVFrame *frame_ = nullptr;
  AVPacket *packet_ = nullptr;
  SwsContext *scale_ = nullptr;
  AVCodecContext *voice_ = nullptr;
  AVStream *voice_stream_ = nullptr;
  AVFrame *voice_frame_ = nullptr;
  std::vector<float> samples_;  // not yet encoded
  int64_t voiced_ = 0;          // samples since the first picture that are in samples_ or encoded
  int64_t voice_pts_ = 0;
  std::deque<Heard> heard_;     // guarded by mutex_
  bool begun_ = false;  // the head of the file is written
  int64_t first_ = -1, last_time_ = 0, last_pts_ = -1, shift_ = 0;
  double due_ = -1e18;
  std::atomic<bool> key_{false};
  std::atomic<uint64_t> frames_{0}, bytes_{0}, missed_{0};
  mutable std::mutex mutex_;  // for the queue and error_
  std::condition_variable changed_;
  std::deque<std::shared_ptr<const Picture>> queue_;
  bool stop_ = false;
  std::once_flag over_;
  std::thread thread_;
};

}  // namespace robosim
