// Lets players fetch the pictures of cameras: RTSP (over UDP or TCP) and plain HTTP, all at one port.
#pragma once

#include <atomic>
#include <chrono>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "video_output.hpp"

namespace robosim {

/// rtsp://HOST:PORT/CAMERA, and /CAMERA/h265, /CAMERA/mjpeg, /CAMERA/raw; http://HOST:PORT/ shows all cameras in a
/// browser, /CAMERA.mjpeg moves and /CAMERA.jpg is one picture. Nothing is encoded while nobody looks.
class VideoServer {
 public:
  /// Takes the first free port from `port` on.
  VideoServer(VideoHub &hub, const std::string &address, int port);
  ~VideoServer();
  std::string Where() const;  // "127.0.0.1:8554"

 private:
  struct Channel {
    std::string path;
    bool pictures = false;  // for HTTP
    std::weak_ptr<VideoTap> tap;
    std::shared_ptr<VideoOutput> output;
    std::chrono::steady_clock::time_point used;
  };
  struct Client {
    int socket = -1;
    std::string in, out;
    std::string peer;   // its address, as the system tells it
    std::shared_ptr<Channel> channel;
    std::string session;
    bool playing = false, tcp = true, once = false, closing = false;
    int first = 0;               // interleaved channel of RTP; the next one is of RTCP
    int rtp = -1, rtcp = -1;     // our sockets, connected to the player's
    ~Client();
  };
  void Run();
  void Hear(Client &client);  // reads whole requests out of client.in
  void Rtsp(Client &client, const std::string &request);
  void Http(Client &client, const std::string &request);
  std::shared_ptr<Channel> Open(std::string path, bool pictures);  // throws
  void Deliver(Channel &channel, const uint8_t *data, size_t size);
  std::string Page();

  VideoHub &hub_;
  std::string address_;
  int port_ = 0, socket_ = -1, wake_ = -1;
  std::atomic<bool> stop_{false};
  std::mutex mutex_;  // for the clients' `out` and `playing` and for the list
  std::vector<std::unique_ptr<Client>> clients_;
  std::vector<std::shared_ptr<Channel>> channels_;  // only the server's thread changes them
  std::thread thread_;
};

/// A socket connected to HOST:PORT for datagrams.
int DatagramsTo(const std::string &host, const std::string &port);

}  // namespace robosim
