// The pictures of cameras as files and streams: each is read back by a player's code and compared with what was handed in.
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <regex>
#include <string>
#include <thread>
#include <vector>

#include <arpa/inet.h>
#include <sys/socket.h>
#include <unistd.h>

extern "C" {
#include <libavcodec/avcodec.h>
#include <libavformat/avformat.h>
#include <libswscale/swscale.h>
}

#include "robosim/core.h"

#define CHECK(ok) \
  do { if (!(ok)) { std::fprintf(stderr, "FAIL line %d: %s\n", __LINE__, #ok); std::_Exit(1); } } while (0)

namespace {

constexpr int kWide = 320, kHigh = 240;

// Four fields of colour, a shade, and a white square whose place tells the number of the picture.
std::vector<uint8_t> Painted(int number, int wide = kWide, int high = kHigh) {
  static const uint8_t fields[4][3] = {{200, 40, 40}, {40, 180, 60}, {50, 60, 210}, {128, 128, 128}};
  std::vector<uint8_t> out(size_t{3} * wide * high);
  const int at = 16 + number * 8 % (wide - 64);
  for (int y = 0; y < high; ++y)
    for (int x = 0; x < wide; ++x) {
      uint8_t *p = &out[3 * (size_t(y) * wide + x)];
      const uint8_t *f = fields[(y > high / 2) * 2 + (x > wide / 2)];
      for (int k = 0; k < 3; ++k) p[k] = static_cast<uint8_t>(f[k] * (0.7 + 0.3 * x / wide));
      if (x >= at && x < at + 32 && y >= 100 && y < 132) p[0] = p[1] = p[2] = 240;
    }
  return out;
}

struct Seen {
  int frames = 0, waits = 0;  // pictures that a player holds back
  double worst = 1e9;  // decibels
  double seconds = 0;
  std::string codec, error;
};

// Reads up to `most` pictures. In a stream the first number is not known; the square tells it.
Seen Watch(const std::string &url, const char *way, int most) {
  Seen seen;
  AVFormatContext *in = nullptr;
  AVDictionary *options = nullptr;
  if (way) av_dict_set(&options, "rtsp_transport", way, 0);
  av_dict_set(&options, "protocol_whitelist", "file,rtp,udp,tcp,http", 0);
  av_dict_set(&options, "timeout", "6000000", 0);
  if (avformat_open_input(&in, url.c_str(), nullptr, &options) < 0) return seen.error = "cannot open", seen;
  if (avformat_find_stream_info(in, nullptr) < 0 || !in->nb_streams) return seen.error = "nothing in it", seen;
  const auto *about = in->streams[0]->codecpar;
  seen.codec = avcodec_get_name(about->codec_id);
  seen.waits = about->video_delay;
  AVCodecContext *codec = avcodec_alloc_context3(avcodec_find_decoder(about->codec_id));
  avcodec_parameters_to_context(codec, about);
  if (avcodec_open2(codec, nullptr, nullptr) < 0) return seen.error = "cannot decode", seen;
  AVPacket *packet = av_packet_alloc();
  AVFrame *frame = av_frame_alloc();
  SwsContext *scale = nullptr;
  double first = NAN;
  bool more = true;
  while (more && seen.frames < most) {
    more = av_read_frame(in, packet) >= 0;
    if (more && packet->stream_index) { av_packet_unref(packet); continue; }
    avcodec_send_packet(codec, more ? packet : nullptr);
    av_packet_unref(packet);
    while (seen.frames < most && avcodec_receive_frame(codec, frame) >= 0) {
      if (!scale) scale = sws_getContext(frame->width, frame->height, static_cast<AVPixelFormat>(frame->format), frame->width, frame->height, AV_PIX_FMT_RGB24, SWS_BILINEAR, nullptr, nullptr, nullptr);
      const bool jpeg = about->codec_id == AV_CODEC_ID_MJPEG || frame->format == AV_PIX_FMT_BGR0;
      const int *table = sws_getCoefficients(jpeg ? SWS_CS_ITU601 : SWS_CS_ITU709);
      sws_setColorspaceDetails(scale, table, jpeg, table, 1, 0, 1 << 16, 1 << 16);
      std::vector<uint8_t> rgb(size_t{3} * frame->width * frame->height);
      uint8_t *to[1] = {rgb.data()};
      const int stride[1] = {3 * frame->width};
      sws_scale(scale, frame->data, frame->linesize, 0, frame->height, to, stride);
      int left = -1;
      for (int x = 0; x < frame->width && left < 0; ++x)
        if (rgb[3 * (size_t{116} * frame->width + x) + 2] > 225 && rgb[3 * (size_t{116} * frame->width + x) + 1] > 225) left = x;
      if (frame->width == kWide) {
        const auto wanted = Painted(static_cast<int>(std::lround((left - 16) / 8.0)));
        double sum = 0;
        for (size_t i = 0; i < rgb.size(); ++i) sum += (rgb[i] - wanted[i]) * (rgb[i] - wanted[i]);
        seen.worst = std::min(seen.worst, 10 * std::log10(255.0 * 255.0 / std::max(sum / rgb.size(), 1e-3)));
      }
      ++seen.frames;
      if (frame->best_effort_timestamp == AV_NOPTS_VALUE) continue;  // the first ones of a stream
      const double at = frame->best_effort_timestamp * av_q2d(in->streams[0]->time_base);
      if (std::isnan(first)) first = at;
      seen.seconds = at - first;
    }
  }
  sws_freeContext(scale), av_frame_free(&frame), av_packet_free(&packet), avcodec_free_context(&codec), avformat_close_input(&in);
  return seen;
}

std::string Fetch(int port, const std::string &request, size_t least) {
  sockaddr_in at{};
  at.sin_family = AF_INET, at.sin_port = htons(static_cast<uint16_t>(port)), at.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  const int fd = socket(AF_INET, SOCK_STREAM, 0);
  const timeval wait{4, 0};
  setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &wait, sizeof wait);
  CHECK(connect(fd, reinterpret_cast<sockaddr *>(&at), sizeof at) == 0);
  CHECK(send(fd, request.data(), request.size(), 0) == static_cast<ssize_t>(request.size()));
  std::string got;
  char data[65536];
  for (ssize_t n; got.size() < least && (n = recv(fd, data, sizeof data, 0)) > 0;) got.append(data, static_cast<size_t>(n));
  close(fd);
  return got;
}

}  // namespace

int main(int argc, char **argv) {
  CHECK(argc == 4);
  std::setvbuf(stdout, nullptr, _IOLBF, 0);
  const std::string out = argv[3];
  std::filesystem::remove_all(out);
  char err[512] = "", told[8192] = "";
  rs_config config{RS_ABI_VERSION, argv[1], argv[2], nullptr};
  rs_world *w = rs_open(&config, err, sizeof err);
  if (!w) std::fprintf(stderr, "%s\n", err);
  CHECK(w);
  const auto tell = [&](const std::string &words) {
    const int bad = rs_tell(w, "video", words.c_str(), told, sizeof told);
    return std::string(bad ? "error: " : "") + told;
  };
  rs_camera cams[4];
  CHECK(rs_cameras(w, cams, 4) == 2);
  const rs_camera &front = std::strstr(cams[0].topic, "front") ? cams[0] : cams[1], &down = &front == cams ? cams[1] : cams[0];

  // What there is, and what is wrong.
  CHECK(tell("").find("server=no cameras=\"drone/down drone/front\" outputs=1 to1=rtp://127.0.0.1:25600 camera1=drone/down codec1=h264 size1=160x120") == 0);
  CHECK(rs_camera_wanted(w, down.id) && !rs_camera_wanted(w, front.id));
  CHECK(tell("camera=nobody to=" + out + "/a.mp4").find("there are: drone/down drone/front") != std::string::npos);
  CHECK(tell("camera=front to=" + out + "/a.doc").find("unknown kind of file .doc") != std::string::npos);
  CHECK(tell("camera=front to=" + out + "/a.mp4 codec=vp9").find("there is no codec vp9") != std::string::npos);
  CHECK(tell("camera=front to=http://x/").find("error: ") == 0);
  CHECK(tell("camera=drone to=" + out + "/a.mp4").find("there is no camera drone") != std::string::npos);  // two fit

  // Files, all at once. The camera makes 25 a second in the time of the world, however fast that goes.
  struct File { const char *name, *more, *codec; int frames; double least; };
  const File files[] = {{"a.mp4", "", "h264", 60, 30},       {"b.mkv", "codec=h265", "hevc", 60, 28},          {"c.avi", "", "mjpeg", 60, 30},
                        {"d.y4m", "", "rawvideo", 60, 30},   {"e.mkv", "codec=ffv1", "ffv1", 60, 60},          {"f.ts", "codec=h265 bitrate=3000", "hevc", 60, 28},
                        {"g.mkv", "codec=mjpeg", "mjpeg", 60, 30}, {"h.mp4", "size=160x120 rate=5", "h264", 12, 0}, {"i.mkv", "codec=raw pixels=uyvy422", "rawvideo", 60, 30},
                        {"j.h264", "", "h264", 60, 30}};
  for (const File &f : files) {
    const std::string answer = tell("camera=front to=" + out + "/" + f.name + " " + f.more);
    if (answer.find("error") == 0) std::fprintf(stderr, "%s: %s\n", f.name, answer.c_str());
    CHECK(answer.find("error") != 0);
  }
  CHECK(rs_camera_wanted(w, front.id));
  for (int i = 0; i < 60; ++i) {
    const auto picture = Painted(i);
    CHECK(rs_publish_image(w, front.id, RS_IMAGE_RGB8, i * 40'000'000ll, picture.data(), picture.size(), err, sizeof err) == 0);
  }
  CHECK(tell(std::string("stop=") + out + "/a.mp4").find("a.mp4") == std::string::npos);
  CHECK(tell("camera=front to=" + out + "/a.mp4").find("already a file") != std::string::npos);
  CHECK(tell("stop=drone/front").find("outputs=1 ") != std::string::npos);
  CHECK(!rs_camera_wanted(w, front.id));
  for (const File &f : files) {
    const Seen seen = Watch(out + "/" + f.name, nullptr, 1000);
    std::printf("%-7s %-8s %3d pictures, %.2f s, at least %.1f dB, %ju bytes %s\n", f.name, seen.codec.c_str(), seen.frames, seen.seconds, seen.worst,
                static_cast<uintmax_t>(std::filesystem::file_size(out + "/" + f.name)), seen.error.c_str());
    CHECK(seen.error.empty() && seen.codec == f.codec && std::abs(seen.frames - f.frames) <= (f.frames < 60 ? 1 : 0));
    CHECK(seen.worst > f.least);
    if (std::strcmp(f.name, "j.h264")) CHECK(std::fabs(seen.seconds - (f.frames < 60 ? 2.2 : 2.36)) < 0.02);
  }

  // Streams, while the camera goes on.
  CHECK(tell("listen=127.0.0.1 port=28554").find("server=rtsp://127.0.0.1:28") == 0);
  std::smatch m;
  const std::string said = told;
  CHECK(std::regex_search(said, m, std::regex("127.0.0.1:(\\d+)/")));
  const int port = std::atoi(m[1].str().c_str());
  const std::string base = "rtsp://127.0.0.1:" + std::to_string(port) + "/drone/front";
  std::atomic<bool> on{true};
  std::atomic<int> drawn{0};
  std::thread camera([&] {
    for (int i = 0; on; ++i) {
      char why[512];
      if (rs_camera_wanted(w, front.id)) {
        const auto picture = Painted(i);
        rs_publish_image(w, front.id, RS_IMAGE_RGB8, 3'000'000'000ll + i * 40'000'000ll, picture.data(), picture.size(), why, sizeof why);
        ++drawn;
      }
      const auto small = Painted(i, 161, 121);
      if (i % 2 == 0) rs_publish_image(w, down.id, RS_IMAGE_RGB8, 3'000'000'000ll + i * 50'000'000ll, small.data(), small.size(), why, sizeof why);
      std::this_thread::sleep_for(std::chrono::milliseconds(40));
    }
  });
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  CHECK(drawn == 0);  // nobody looks yet
  struct Stream { std::string url; const char *way, *codec; double least; };
  const Stream streams[] = {{base, "tcp", "h264", 28}, {base, "udp", "h264", 28}, {base + "/h265", "tcp", "hevc", 27}, {base + "/h265", "udp", "hevc", 27},
                            {base + "/mjpeg", "tcp", "mjpeg", 28}, {base + "/mjpeg", "udp", "mjpeg", 28}, {base + "/raw", "tcp", "rawvideo", 30}};
  std::vector<std::thread> watchers;
  std::vector<Seen> results(std::size(streams));
  for (size_t i = 0; i < std::size(streams); ++i) watchers.emplace_back([&, i] { results[i] = Watch(streams[i].url, streams[i].way, 25); });
  for (auto &t : watchers) t.join();
  for (size_t i = 0; i < std::size(streams); ++i) {
    std::printf("%s over %s: %s, %d pictures in %.2f s, at least %.1f dB %s\n", streams[i].url.c_str(), streams[i].way, results[i].codec.c_str(), results[i].frames, results[i].seconds, results[i].worst,
                results[i].error.c_str());
  }
  for (size_t i = 0; i < std::size(streams); ++i) {
    CHECK(results[i].frames == 25 && results[i].codec == streams[i].codec && results[i].worst > streams[i].least && results[i].waits == 0);
    CHECK(results[i].seconds > 0.6 && results[i].seconds < 2.5);  // the time of whoever watches
  }

  // What a browser gets.
  const std::string page = Fetch(port, "GET / HTTP/1.1\r\n\r\n", 1 << 20);
  CHECK(page.find("200 OK") != std::string::npos && page.find("/drone/front.mjpeg") != std::string::npos);
  const std::string one = Fetch(port, "GET /drone/front.jpg HTTP/1.1\r\n\r\n", 1 << 20);
  CHECK(one.find("200 OK") != std::string::npos && one.find("\xff\xd8\xff") != std::string::npos && one.substr(one.size() - 2) == "\xff\xd9");
  const std::string moving = Fetch(port, "GET /drone/front.mjpeg HTTP/1.1\r\n\r\n", 60000);
  size_t parts = 0;
  for (size_t at = 0; (at = moving.find("--picture", at)) != std::string::npos; ++at) ++parts;
  CHECK(parts >= 3);
  CHECK(Fetch(port, "GET /nobody.jpg HTTP/1.1\r\n\r\n", 1 << 20).find("404") != std::string::npos);
  CHECK(Fetch(port, "SETUP " + base + " RTSP/1.0\r\nCSeq: 7\r\nTransport: RTP/AVP;multicast\r\n\r\n", 60).find("461") != std::string::npos);

  // A stream of its own, that the model asks for: what a ground station gets.
  {
    std::FILE *f = std::fopen((out + "/down.sdp").c_str(), "w");
    std::fputs("v=0\no=- 0 0 IN IP4 127.0.0.1\ns=x\nc=IN IP4 127.0.0.1\nt=0 0\nm=video 25600 RTP/AVP 96\na=rtpmap:96 H264/90000\n", f);
    std::fclose(f);
    const Seen seen = Watch(out + "/down.sdp", nullptr, 10);
    std::printf("rtp: %s, %d pictures %s\n", seen.codec.c_str(), seen.frames, seen.error.c_str());
    CHECK(seen.frames == 10 && seen.codec == "h264");
  }
  // MPEG-TS, too.
  CHECK(tell("camera=front to=udp://127.0.0.1:25700 codec=h265").find("error") != 0);
  {
    const Seen seen = Watch("udp://127.0.0.1:25700?timeout=6000000", nullptr, 20);
    std::printf("udp: %s, %d pictures, at least %.1f dB %s\n", seen.codec.c_str(), seen.frames, seen.worst, seen.error.c_str());
    CHECK(seen.frames == 20 && seen.codec == "hevc" && seen.worst > 27);
  }
  CHECK(tell("stop=all").find("outputs=0") != std::string::npos);
  std::this_thread::sleep_for(std::chrono::milliseconds(6500));
  CHECK(!rs_camera_wanted(w, front.id));  // the players are gone, and the camera rests
  on = false;
  camera.join();
  CHECK(tell("camera=front to=" + out + "/end.mp4").find("error") != 0);
  const auto last = Painted(1);
  CHECK(rs_publish_image(w, front.id, RS_IMAGE_RGB8, 0, last.data(), last.size(), err, sizeof err) == 0);
  rs_close(w);  // closes the file, too
  CHECK(Watch(out + "/end.mp4", nullptr, 5).frames == 1);
  std::puts("video: ok");
}
