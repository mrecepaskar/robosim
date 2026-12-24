#include "video_server.hpp"

#include <arpa/inet.h>
#include <fcntl.h>
#include <netdb.h>
#include <poll.h>
#include <sys/eventfd.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <random>
#include <sstream>
#include <stdexcept>

namespace robosim {
namespace {

using Clock = std::chrono::steady_clock;
constexpr size_t kPatience = 8 << 20;  // bytes that may wait for a slow player before packets are left out

std::string Lower(std::string s) {
  std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) { return std::tolower(c); });
  return s;
}

// The value of a header line, or nothing.
std::string Header(const std::string &request, const std::string &name) {
  const std::string low = Lower(request), key = "\r\n" + Lower(name) + ":";
  size_t at = low.find(key);
  if (at == std::string::npos) return "";
  at = request.find_first_not_of(' ', at + key.size());
  return at == std::string::npos ? "" : request.substr(at, request.find("\r\n", at) - at);
}

void DontWait(int fd) { fcntl(fd, F_SETFL, fcntl(fd, F_GETFL) | O_NONBLOCK); }

}  // namespace

int DatagramsTo(const std::string &host, const std::string &port) {
  addrinfo hints{}, *found = nullptr;
  hints.ai_family = AF_UNSPEC, hints.ai_socktype = SOCK_DGRAM;
  if (const int bad = getaddrinfo(host.c_str(), port.c_str(), &hints, &found)) throw std::runtime_error("video: no address " + host + ":" + port + ": " + gai_strerror(bad));
  const int fd = socket(found->ai_family, SOCK_DGRAM | SOCK_CLOEXEC, 0);
  const int size = 4 << 20;
  bool good = fd >= 0;
  if (good) setsockopt(fd, SOL_SOCKET, SO_SNDBUF, &size, sizeof size), good = connect(fd, found->ai_addr, found->ai_addrlen) == 0;
  freeaddrinfo(found);
  if (good) return fd;
  if (fd >= 0) close(fd);
  throw std::runtime_error("video: cannot send to " + host + ":" + port);
}

VideoServer::Client::~Client() {
  for (const int fd : {socket, rtp, rtcp})
    if (fd >= 0) close(fd);
}

VideoServer::VideoServer(VideoHub &hub, const std::string &address, int port) : hub_(hub), address_(address) {
  sockaddr_in at{};
  at.sin_family = AF_INET;
  if (inet_pton(AF_INET, address.c_str(), &at.sin_addr) != 1) throw std::runtime_error("video: listen takes an address of this computer such as 127.0.0.1, or 0.0.0.0 for all of them, not " + address);
  if (port < 1 || port > 65500) throw std::runtime_error("video: there is no such port");
  for (int k = 0; k < 30 && socket_ < 0; ++k) {
    const int fd = socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC, 0), yes = 1;
    setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof yes);
    at.sin_port = htons(static_cast<uint16_t>(port + k));
    if (bind(fd, reinterpret_cast<sockaddr *>(&at), sizeof at) == 0 && listen(fd, 16) == 0) socket_ = fd, port_ = port + k;
    else close(fd);
  }
  if (socket_ < 0) throw std::runtime_error("video: no free port from " + std::to_string(port) + " on at " + address);
  DontWait(socket_);
  wake_ = eventfd(0, EFD_NONBLOCK | EFD_CLOEXEC);
  thread_ = std::thread([this] { Run(); });
}

VideoServer::~VideoServer() {
  stop_ = true;
  eventfd_write(wake_, 1);
  thread_.join();
  // First the threads that deliver, then those they deliver to.
  for (const auto &c : channels_)
    if (const auto tap = c->tap.lock()) tap->Remove(c->output.get());
  for (const auto &c : channels_) c->output->Finish();
  clients_.clear();
  close(socket_), close(wake_);
}

std::string VideoServer::Where() const { return address_ + ":" + std::to_string(port_); }

// Called on the thread of the encoder.
void VideoServer::Deliver(Channel &channel, const uint8_t *data, size_t size) {
  bool wake = false;
  size_t sent = 0;
  {
    std::lock_guard lock(mutex_);
    for (auto &c : clients_) {
      if (!c->playing || c->channel.get() != &channel || c->closing) continue;
      if (channel.pictures) {
        if (!c->out.empty() && !c->once) continue;  // still busy with the last one
        char head[160];
        std::snprintf(head, sizeof head, c->once ? "HTTP/1.1 200 OK\r\nContent-Type: image/jpeg\r\nContent-Length: %zu\r\nCache-Control: no-store\r\nConnection: close\r\n\r\n"
                                                 : "--picture\r\nContent-Type: image/jpeg\r\nContent-Length: %zu\r\n\r\n", size);
        c->out += head;
        c->out.append(reinterpret_cast<const char *>(data), size);
        if (c->once) c->playing = false, c->closing = true;
        else c->out += "\r\n";
        wake = true;
        continue;
      }
      const bool control = size > 1 && data[1] >= 200 && data[1] <= 204;
      if (!c->tcp) {
        if (send(control ? c->rtcp : c->rtp, data, size, MSG_NOSIGNAL) < 0) {}  // it may be gone; its connection tells
        sent += size;
        continue;
      }
      if (c->out.size() > kPatience) continue;
      const char head[4] = {'$', static_cast<char>(c->first + control), static_cast<char>(size >> 8), static_cast<char>(size & 255)};
      c->out.append(head, 4).append(reinterpret_cast<const char *>(data), size);
      wake = true;
    }
  }
  if (wake) eventfd_write(wake_, 1);
  // A big picture all at once would overflow what the player's side can keep.
  thread_local size_t burst = 0;
  if ((burst += sent) > 60000) burst = 0, std::this_thread::sleep_for(std::chrono::microseconds(500));
}

std::shared_ptr<VideoServer::Channel> VideoServer::Open(std::string path, bool pictures) {
  VideoFormat format;
  std::string name = path;
  if (pictures) {
    format.codec = "mjpeg";
  } else if (const size_t slash = path.rfind('/'); slash != std::string::npos) {
    const std::string last = Lower(path.substr(slash + 1));
    for (const char *codec : {"h264", "h265", "hevc", "mjpeg", "raw", "yuv"})
      if (last == codec) format.codec = codec, name = path.substr(0, slash);
  }
  if (format.codec == "raw" || format.codec == "yuv") format.pixels = "uyvy422";  // what every player of RFC 4175 knows
  const std::string key = name + (pictures ? ".jpg" : "/" + format.codec);
  for (const auto &c : channels_)
    if (c->path == key && c->tap.lock() && c->output->Error().empty()) return c->used = Clock::now(), c;
  const auto tap = hub_.Find(name);
  auto channel = std::make_shared<Channel>();
  channel->path = key, channel->pictures = pictures, channel->tap = tap, channel->used = Clock::now();
  channel->output = std::make_shared<VideoOutput>(pictures ? VideoOutput::Way::kPictures : VideoOutput::Way::kRtp, format, tap->width, tap->height, tap->rate, "",
                                                  [this, c = channel.get()](const uint8_t *data, size_t size) { Deliver(*c, data, size); });
  tap->Add(channel->output);
  channels_.push_back(channel);
  return channel;
}

void VideoServer::Run() {
  while (!stop_) {
    std::vector<pollfd> wait{{socket_, POLLIN, 0}, {wake_, POLLIN, 0}};
    {
      std::lock_guard lock(mutex_);
      for (const auto &c : clients_) wait.push_back({c->socket, static_cast<short>(POLLIN | (c->out.empty() ? 0 : POLLOUT)), 0});
    }
    poll(wait.data(), wait.size(), 1000);
    eventfd_t count;
    eventfd_read(wake_, &count);
    std::vector<Client *> gone;
    for (size_t i = 2; i < wait.size(); ++i) {
      Client &c = *clients_[i - 2];
      if (wait[i].revents & (POLLIN | POLLHUP | POLLERR)) {
        char data[16384];
        const ssize_t got = recv(c.socket, data, sizeof data, 0);
        if (got == 0 || (got < 0 && errno != EAGAIN && errno != EINTR)) {
          gone.push_back(&c);
          continue;
        }
        if (got > 0) c.in.append(data, static_cast<size_t>(got));
        if (c.in.size() > 1 << 20) { gone.push_back(&c); continue; }
        Hear(c);
      }
      std::lock_guard lock(mutex_);
      if (!c.out.empty()) {
        const ssize_t put = send(c.socket, c.out.data(), c.out.size(), MSG_NOSIGNAL | MSG_DONTWAIT);
        if (put > 0) c.out.erase(0, static_cast<size_t>(put));
        else if (put < 0 && errno != EAGAIN && errno != EINTR) gone.push_back(&c);
      }
      if (c.closing && c.out.empty()) gone.push_back(&c);
    }
    if (wait[0].revents & POLLIN) {
      sockaddr_in from{};
      socklen_t size = sizeof from;
      const int fd = accept4(socket_, reinterpret_cast<sockaddr *>(&from), &size, SOCK_NONBLOCK | SOCK_CLOEXEC);
      if (fd >= 0) {
        auto client = std::make_unique<Client>();
        char text[INET_ADDRSTRLEN] = "";
        client->socket = fd, client->peer = inet_ntop(AF_INET, &from.sin_addr, text, sizeof text);
        std::lock_guard lock(mutex_);
        if (clients_.size() < 64) clients_.push_back(std::move(client));
      }
    }
    std::vector<std::shared_ptr<Channel>> over;
    {
      std::lock_guard lock(mutex_);
      clients_.erase(std::remove_if(clients_.begin(), clients_.end(), [&](const auto &c) { return std::find(gone.begin(), gone.end(), c.get()) != gone.end(); }), clients_.end());
      for (const auto &c : clients_)
        if (c->channel) c->channel->used = Clock::now();
      for (auto it = channels_.begin(); it != channels_.end();) {
        if (Clock::now() - (*it)->used > std::chrono::seconds(5) || (*it)->tap.expired()) over.push_back(*it), it = channels_.erase(it);
        else ++it;
      }
      for (const auto &c : clients_)
        if (c->channel && std::find(over.begin(), over.end(), c->channel) != over.end()) c->closing = true, c->playing = false;
    }
    // Not under the lock: the encoder may be about to deliver.
    for (const auto &c : over) {
      if (const auto tap = c->tap.lock()) tap->Remove(c->output.get());
      c->output->Finish();
    }
  }
}

void VideoServer::Hear(Client &client) {
  while (!client.in.empty() && !client.closing) {
    if (client.in[0] == '$') {  // what a player tells about the packets it got
      if (client.in.size() < 4) return;
      const size_t size = 4 + (static_cast<uint8_t>(client.in[2]) << 8 | static_cast<uint8_t>(client.in[3]));
      if (client.in.size() < size) return;
      client.in.erase(0, size);
      continue;
    }
    const size_t end = client.in.find("\r\n\r\n");
    if (end == std::string::npos) return;
    const std::string request = client.in.substr(0, end + 4);
    const size_t body = static_cast<size_t>(std::max(0, std::atoi(Header(request, "Content-Length").c_str())));
    if (client.in.size() < end + 4 + body) return;
    client.in.erase(0, end + 4 + body);
    if (request.find(" RTSP/") != std::string::npos) Rtsp(client, request);
    else Http(client, request);
  }
}

void VideoServer::Rtsp(Client &client, const std::string &request) {
  std::istringstream first(request);
  std::string method, url;
  first >> method >> url;
  std::string path = url;
  if (const size_t at = path.find("://"); at != std::string::npos) path = path.substr(std::min(path.find('/', at + 3), path.size()));
  path = path.substr(0, path.find('?'));
  while (!path.empty() && path.front() == '/') path.erase(0, 1);
  while (!path.empty() && path.back() == '/') path.pop_back();
  if (const size_t at = path.rfind('/'); at != std::string::npos && (path.substr(at) == "/track0" || path.substr(at) == "/streamid=0")) path.erase(at);
  std::string status = "200 OK", more, body;
  try {
    if (method == "OPTIONS") {
      more = "Public: OPTIONS, DESCRIBE, SETUP, PLAY, PAUSE, TEARDOWN, GET_PARAMETER\r\n";
    } else if (method == "DESCRIBE") {
      const auto channel = Open(path, false);
      body = channel->output->Sdp();
      if (body.find("a=control:") == std::string::npos) body += "a=control:track0\r\n";
      more = "Content-Base: " + url + "/\r\nContent-Type: application/sdp\r\n";
      std::lock_guard lock(mutex_);
      client.channel = channel;
    } else if (method == "SETUP") {
      const auto channel = client.channel ? client.channel : Open(path, false);
      const std::string wanted = Header(request, "Transport");
      if (client.session.empty()) client.session = std::to_string(100000000 + std::random_device{}() % 900000000);
      if (wanted.find("RTP/AVP/TCP") != std::string::npos) {
        int one = 0;
        if (const size_t at = wanted.find("interleaved="); at != std::string::npos) one = std::clamp(std::atoi(wanted.c_str() + at + 12), 0, 254);
        std::lock_guard lock(mutex_);
        client.channel = channel, client.tcp = true, client.first = one;
        more = "Transport: RTP/AVP/TCP;unicast;interleaved=" + std::to_string(one) + "-" + std::to_string(one + 1) + "\r\n";
      } else if (const size_t at = wanted.find("client_port="); at != std::string::npos && wanted.find("multicast") == std::string::npos) {
        const int port = std::atoi(wanted.c_str() + at + 12);
        if (port < 1024 || port > 65534) throw std::invalid_argument("461 Unsupported Transport");
        // Only to where the request came from.
        const int rtp = DatagramsTo(client.peer, std::to_string(port)), rtcp = DatagramsTo(client.peer, std::to_string(port + 1));
        sockaddr_in a{}, b{};
        socklen_t size = sizeof a;
        getsockname(rtp, reinterpret_cast<sockaddr *>(&a), &size), getsockname(rtcp, reinterpret_cast<sockaddr *>(&b), &size);
        std::lock_guard lock(mutex_);
        for (const int fd : {client.rtp, client.rtcp})
          if (fd >= 0) close(fd);
        client.channel = channel, client.tcp = false, client.rtp = rtp, client.rtcp = rtcp;
        more = "Transport: RTP/AVP;unicast;client_port=" + std::to_string(port) + "-" + std::to_string(port + 1) + ";server_port=" + std::to_string(ntohs(a.sin_port)) + "-" +
               std::to_string(ntohs(b.sin_port)) + "\r\n";
      } else {
        throw std::invalid_argument("461 Unsupported Transport");
      }
    } else if (method == "PLAY") {
      if (!client.channel || client.session.empty()) throw std::invalid_argument("455 Method Not Valid in This State");
      more = "Range: npt=now-\r\n";
    } else if (method == "PAUSE" || method == "TEARDOWN") {
      std::lock_guard lock(mutex_);
      client.playing = false;
    } else if (method != "GET_PARAMETER" && method != "SET_PARAMETER") {
      throw std::invalid_argument("501 Not Implemented");
    }
  } catch (const std::invalid_argument &e) {
    status = e.what(), more.clear(), body.clear();
  } catch (const std::exception &) {
    status = "404 Not Found", more.clear(), body.clear();
  }
  std::ostringstream answer;
  answer << "RTSP/1.0 " << status << "\r\nCSeq: " << std::atoi(Header(request, "CSeq").c_str()) << "\r\nServer: robosim\r\n";
  if (!client.session.empty()) answer << "Session: " << client.session << ";timeout=60\r\n";
  answer << more;
  if (!body.empty()) answer << "Content-Length: " << body.size() << "\r\n";
  answer << "\r\n" << body;
  std::lock_guard lock(mutex_);
  client.out += answer.str();
  if (method == "PLAY" && status[0] == '2') client.playing = true, client.channel->output->WantKey();
  if (method == "TEARDOWN") client.closing = true;
}

void VideoServer::Http(Client &client, const std::string &request) {
  std::istringstream first(request);
  std::string method, path;
  first >> method >> path;
  path = path.substr(0, path.find('?'));
  while (!path.empty() && path.front() == '/') path.erase(0, 1);
  const auto answer = [&](const std::string &status, const std::string &type, const std::string &body) {
    std::lock_guard lock(mutex_);
    client.out += "HTTP/1.1 " + status + "\r\nContent-Type: " + type + "\r\nContent-Length: " + std::to_string(body.size()) + "\r\nConnection: close\r\n\r\n" + body;
    client.closing = true;
  };
  if (method != "GET") return answer("405 Method Not Allowed", "text/plain", "only GET\n");
  if (path.empty()) return answer("200 OK", "text/html; charset=utf-8", Page());
  const size_t dot = path.rfind('.');
  const std::string ending = dot == std::string::npos ? "" : Lower(path.substr(dot));
  const bool once = ending == ".jpg" || ending == ".jpeg";
  if (once || ending == ".mjpeg" || ending == ".mjpg") path.erase(dot);
  try {
    const auto channel = Open(path, true);
    std::lock_guard lock(mutex_);
    client.channel = channel, client.once = once, client.playing = true;
    if (!once) client.out += "HTTP/1.1 200 OK\r\nContent-Type: multipart/x-mixed-replace; boundary=picture\r\nCache-Control: no-store\r\nConnection: close\r\n\r\n";
  } catch (const std::exception &e) {
    answer("404 Not Found", "text/plain", std::string(e.what()) + "\n");
  }
}

std::string VideoServer::Page() {
  std::ostringstream out;
  out << "<!doctype html><title>robosim cameras</title><style>body{background:#0b0d11;color:#c8ccd4;font:15px system-ui;margin:24px}div{display:inline-block;margin:0 16px 24px 0}"
         "img{display:block;width:560px;max-width:90vw;background:#000;border-radius:6px;margin:6px 0}code{color:#ff9d5c}</style><h1>Cameras</h1>";
  std::istringstream names(hub_.Names());
  std::string name;
  bool any = false;
  while (names >> name) {
    any = true;
    out << "<div><b>" << name << "</b><img src=\"/" << name << ".mjpeg\"><code>rtsp://" << Where() << "/" << name << "</code></div>";
  }
  if (!any) out << "<p>This world has no camera.</p>";
  return out.str();
}

}  // namespace robosim
