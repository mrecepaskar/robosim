#include "video.hpp"

#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <sstream>
#include <stdexcept>
#include <thread>

#include "video_output.hpp"
#include "video_server.hpp"
#include "words.hpp"

namespace robosim {

std::string PlainName(const std::string &name) {
  std::string out;
  for (const char c : name) out += std::isalnum(static_cast<unsigned char>(c)) || c == '_' || c == '-' || c == '/' ? c : '_';
  return out;
}

VideoTap::~VideoTap() = default;

void VideoTap::Frame(int64_t time, const uint8_t *rgb) {
  std::vector<std::shared_ptr<VideoOutput>> all;
  {
    std::lock_guard lock(mutex_);
    all = outputs_;
  }
  if (all.empty()) return;
  auto picture = std::make_shared<Picture>();
  picture->time = time, picture->rgb.assign(rgb, rgb + size_t{3} * width * height);
  for (const auto &o : all) o->Put(picture);
}

void VideoTap::Add(std::shared_ptr<VideoOutput> output) {
  std::lock_guard lock(mutex_);
  outputs_.push_back(std::move(output));
  wanted_ = true;
}

void VideoTap::Remove(const VideoOutput *output) {
  std::shared_ptr<VideoOutput> last;  // ends without the lock
  std::lock_guard lock(mutex_);
  const auto at = std::find_if(outputs_.begin(), outputs_.end(), [&](const auto &o) { return o.get() == output; });
  if (at != outputs_.end()) last = std::move(*at), outputs_.erase(at);
  wanted_ = !outputs_.empty();
}

VideoHub::VideoHub() {
  // The program asks for the server; a library does not open ports by itself.
  if (const char *port = std::getenv("ROBOSIM_VIDEO_PORT"); port && std::atoi(port) > 0) {
    const char *address = std::getenv("ROBOSIM_VIDEO_ADDRESS");
    try {
      server_ = std::make_unique<VideoServer>(*this, address && *address ? address : "127.0.0.1", std::atoi(port));
    } catch (const std::exception &e) {
      std::fprintf(stderr, "robosim: %s\n", e.what());
    }
  }
}

VideoHub::~VideoHub() {
  server_.reset();
  for (auto &s : sent_) {
    if (const auto tap = s.tap.lock()) tap->Remove(s.output.get());
    s.output->Finish();
  }
}

std::shared_ptr<VideoTap> VideoHub::Tap(const std::string &name, uint32_t width, uint32_t height, double rate, uint64_t id) {
  std::lock_guard lock(mutex_);
  const std::string plain = PlainName(name);
  std::string own = plain;
  for (int k = 2; taps_.count(own) && !taps_[own].expired(); ++k) own = plain + "_" + std::to_string(k);
  auto tap = std::make_shared<VideoTap>(own, width, height, rate, id);
  taps_[own] = tap;
  return tap;
}

std::string VideoHub::Names() {
  std::lock_guard lock(mutex_);
  std::string out;
  for (auto it = taps_.begin(); it != taps_.end();) {
    if (it->second.expired()) it = taps_.erase(it);
    else out += (out.empty() ? "" : " ") + it++->first;
  }
  return out;
}

std::shared_ptr<VideoTap> VideoHub::Find(const std::string &name) {
  {
    std::lock_guard lock(mutex_);
    if (const auto at = taps_.find(name); at != taps_.end())
      if (auto tap = at->second.lock()) return tap;
    std::vector<std::string> all;
    for (const auto &[own, weak] : taps_)
      if (!weak.expired()) all.push_back(own);
    if (const int one = Meant(all, name); one >= 0)
      if (auto tap = taps_.at(all[one]).lock()) return tap;
  }
  const std::string names = Names();
  throw std::runtime_error("video: there is no camera " + name + (names.empty() ? "; this world has none" : "; there are: " + names));
}

std::string VideoHub::Tell(const std::string &words) {
  std::string camera, to, stop, address, sound;
  int port = 8554;
  bool serve = false;
  VideoFormat format;
  for (const Word &w : Words(words)) {
    if (w.key == "camera") camera = w.text;
    else if (w.key == "to") to = w.text;
    else if (w.key == "stop") stop = w.text.empty() ? "all" : w.text;
    else if (w.key == "codec") format.codec = w.text;
    else if (w.key == "pixels") format.pixels = w.text;
    else if (w.key == "bitrate") format.bitrate = w.Number(10, 1e6);
    else if (w.key == "rate") format.rate = w.Number(0.01, 1000);
    else if (w.key == "keys") format.keys = w.Number(0.01, 1000);
    else if (w.key == "sound") sound = w.text;
    else if (w.key == "size") {
      char rest = 0;
      if (std::sscanf(w.text.c_str(), "%ux%u%c", &format.width, &format.height, &rest) != 2) throw std::runtime_error("video: size is WIDTHxHEIGHT, such as 1280x720");
    } else if (w.key == "listen") serve = true, address = w.text;
    else if (w.key == "port") serve = true, port = static_cast<int>(w.Number(1, 65500));
    else throw std::runtime_error("video: there is no " + w.key);
  }
  if (serve) {
    std::unique_ptr<VideoServer> old;
    {
      std::lock_guard lock(mutex_);
      old = std::move(server_);
    }
    old.reset();  // its port may be wanted again
    if (address != "no") {
      auto made = std::make_unique<VideoServer>(*this, address.empty() || address == "yes" ? "127.0.0.1" : address, port);
      std::lock_guard lock(mutex_);
      server_ = std::move(made);
    }
  }
  if (!stop.empty()) {
    std::vector<Sent> over;
    {
      std::lock_guard lock(mutex_);
      for (auto it = sent_.begin(); it != sent_.end();) {
        const auto tap = it->tap.lock();
        if (stop == "all" || it->to == stop || (tap && tap->name == stop)) over.push_back(std::move(*it)), it = sent_.erase(it);
        else ++it;
      }
    }
    if (over.empty() && stop != "all") throw std::runtime_error("video: nothing goes to " + stop);
    for (Sent &s : over) {
      if (const auto tap = s.tap.lock()) tap->Remove(s.output.get());
      s.output->Finish();  // the file is complete when this returns
    }
  }
  if (!to.empty()) {
    const auto tap = Find(camera);
    if (to.rfind("~/", 0) == 0)
      if (const char *home = std::getenv("HOME")) to = home + to.substr(1);
    if (const size_t at = to.find("{time}"); at != std::string::npos) {
      char now[32];
      const std::time_t t = std::time(nullptr);
      std::tm local{};
      std::strftime(now, sizeof now, "%Y-%m-%d_%H-%M-%S", localtime_r(&t, &local));
      to.replace(at, 6, now);
    }
    if (const size_t at = to.find("{camera}"); at != std::string::npos) {
      std::string plain = tap->name;
      std::replace(plain.begin(), plain.end(), '/', '_');
      to.replace(at, 8, plain);
    }
    {
      std::lock_guard lock(mutex_);
      for (const Sent &s : sent_)
        if (s.to == to) throw std::runtime_error("video: something goes to " + to + " already");
    }
    std::shared_ptr<VideoOutput> output;
    SoundLine line;
    if (!sound.empty() && sound != "no") {
      if (to.find("://") != std::string::npos) throw std::runtime_error("video: only files have sound");
      if (!listen) throw std::runtime_error("video: nothing can be heard here");
      line = listen(sound == "yes" ? "" : sound, tap->id);
      format.sound = line.rate;
    }
    const bool rtp = to.rfind("rtp://", 0) == 0, ts = to.rfind("udp://", 0) == 0;
    if (rtp || ts) {
      const std::string where = to.substr(6, to.find('/', 6) - 6);
      const size_t colon = where.rfind(':');
      if (colon == std::string::npos) throw std::runtime_error("video: an address is HOST:PORT, such as rtp://127.0.0.1:5600");
      struct Fd {
        int fd = -1, control = -1;
        Fd() = default;
        Fd(const Fd &) = delete;
        ~Fd() { if (fd >= 0) close(fd); if (control >= 0) close(control); }
      };
      const std::string host = where.substr(0, colon), number = where.substr(colon + 1);
      const auto out = std::make_shared<Fd>();
      out->fd = DatagramsTo(host, number);
      if (rtp) out->control = DatagramsTo(host, std::to_string(std::atoi(number.c_str()) + 1));
      if (rtp && (format.codec == "raw" || format.codec == "yuv") && format.pixels.empty()) format.pixels = "uyvy422";
      output = std::make_shared<VideoOutput>(rtp ? VideoOutput::Way::kRtp : VideoOutput::Way::kTs, format, tap->width, tap->height, tap->rate, "", [out, rtp, burst = size_t{0}](const uint8_t *data, size_t size) mutable {
        // Nobody listening is no error.
        if (send(rtp && size > 1 && data[1] >= 200 && data[1] <= 204 ? out->control : out->fd, data, size, MSG_NOSIGNAL) < 0) {}
        if ((burst += size) > 60000) burst = 0, std::this_thread::sleep_for(std::chrono::microseconds(500));
      });
    } else if (to.find("://") != std::string::npos) {
      throw std::runtime_error("video: pictures go to rtp://HOST:PORT, udp://HOST:PORT (MPEG-TS) or a file; players fetch rtsp:// and http:// from the server themselves");
    } else {
      output = std::make_shared<VideoOutput>(VideoOutput::Way::kFile, format, tap->width, tap->height, tap->rate, to, nullptr);
    }
    tap->Add(output);
    if (line.begin)
      line.begin([weak = std::weak_ptr<VideoOutput>(output)](double time, const std::vector<float> &pascal) {
        const auto o = weak.lock();
        return o && o->Hear(time, pascal);
      });
    std::lock_guard lock(mutex_);
    sent_.push_back({tap, output, to});
  } else if (!camera.empty()) {
    camera = Find(camera)->name;
  }

  std::ostringstream out;
  const std::string names = Names();
  std::lock_guard lock(mutex_);
  out << "server=" << (server_ ? "rtsp://" + server_->Where() + "/" : "no") << " cameras=\"" << names << "\" outputs=" << sent_.size();
  int k = 0;
  for (const Sent &s : sent_) {
    const auto tap = s.tap.lock();
    const VideoFormat &f = s.output->Format();
    const std::string n = std::to_string(++k), error = s.output->Error();
    out << " to" << n << '=' << Quoted(s.to) << " camera" << n << '=' << (tap ? tap->name : "gone") << " codec" << n << '=' << f.codec << " size" << n << '=' << f.width << 'x' << f.height
        << " frames" << n << '=' << s.output->Frames() << " missed" << n << '=' << s.output->Missed() << " bytes" << n << '=' << s.output->Bytes();
    if (f.sound) out << " sound" << n << "=yes";
    if (!error.empty()) out << " error" << n << "=\"" << error << '"';
  }
  return out.str();
}

}  // namespace robosim
