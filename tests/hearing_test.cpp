// Microphones in a world: a propeller by its speed, a ball that falls, a sound given to a thing, a recording, and what a person hears.
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <map>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include <gz/msgs/actuators.pb.h>
#include <gz/msgs/float_v.pb.h>
#include <gz/transport/Node.hh>

extern "C" {
#include <libavcodec/avcodec.h>
#include <libavformat/avformat.h>
}

#include "robosim/core.h"

#define CHECK(ok) \
  do { if (!(ok)) { std::fprintf(stderr, "FAIL line %d: %s\n", __LINE__, #ok); std::exit(1); } } while (0)

namespace {
std::mutex mutex;
gz::transport::Node node;
struct Heard {
  std::vector<float> all;
  double start = -1;
  int pieces = 0;
};
std::map<std::string, Heard> heard;
rs_world *w = nullptr;
std::string Tell(const std::string &words, bool works = true) {
  char answer[2048] = "";
  const int r = rs_tell(w, "sound", words.c_str(), answer, sizeof answer);
  if (works == (r != 0)) std::fprintf(stderr, "sound %s: %s\n", words.c_str(), answer), std::exit(1);
  return answer;
}
// What a microphone heard in the next so many seconds.
std::vector<float> Next(const char *topic, double seconds) {
  std::this_thread::sleep_for(std::chrono::milliseconds(50));
  size_t from;
  { std::lock_guard l(mutex); from = heard[topic].all.size(); }
  CHECK(!rs_step(w, static_cast<uint32_t>(std::lround(seconds / 0.002))));
  std::this_thread::sleep_for(std::chrono::milliseconds(200));
  std::lock_guard l(mutex);
  const auto &a = heard[topic].all;
  return {a.begin() + static_cast<std::ptrdiff_t>(from), a.end()};
}
double Level(const std::vector<float> &x, size_t from = 0) {
  double sum = 0;
  for (size_t i = from; i < x.size(); ++i) sum += double{x[i]} * x[i];
  return 10 * std::log10(sum / static_cast<double>(x.size() - from) / 4e-10 + 1e-9);
}
double Loudest(const std::vector<float> &x, double rate, double low, double high) {
  double best = 0, at = 0;
  for (double f = low; f <= high; f += 1) {
    double a = 0, b = 0;
    for (size_t i = 0; i < x.size(); ++i) a += x[i] * std::cos(2 * M_PI * f * static_cast<double>(i) / rate), b += x[i] * std::sin(2 * M_PI * f * static_cast<double>(i) / rate);
    if (const double t = std::hypot(a, b); t > best) best = t, at = f;
  }
  return at;
}
// The sound of a film, as shares of the loudest that fits in.
struct Film {
  std::vector<float> sound;
  int rate = 0, pictures = 0;
  std::string codec;
};
Film Open(const std::string &file) {
  Film film;
  AVFormatContext *in = nullptr;
  CHECK(avformat_open_input(&in, file.c_str(), nullptr, nullptr) >= 0 && avformat_find_stream_info(in, nullptr) >= 0 && in->nb_streams == 2);
  const auto *about = in->streams[1]->codecpar;
  film.codec = avcodec_get_name(about->codec_id), film.rate = about->sample_rate;
  AVCodecContext *codec = avcodec_alloc_context3(avcodec_find_decoder(about->codec_id));
  avcodec_parameters_to_context(codec, about);
  codec->pkt_timebase = in->streams[1]->time_base;
  CHECK(avcodec_open2(codec, nullptr, nullptr) >= 0);
  AVPacket *packet = av_packet_alloc();
  AVFrame *frame = av_frame_alloc();
  for (bool more = true; more;) {
    more = av_read_frame(in, packet) >= 0;
    if (more && packet->stream_index == 0) ++film.pictures;
    if (!more || packet->stream_index == 1) avcodec_send_packet(codec, more ? packet : nullptr);
    av_packet_unref(packet);
    while (avcodec_receive_frame(codec, frame) >= 0) {
      // At its place in time, as a player does it.
      const auto at = std::llround(static_cast<double>(frame->pts) * av_q2d(in->streams[1]->time_base) * film.rate);
      if (at >= 0 && film.sound.size() < static_cast<size_t>(at)) film.sound.resize(static_cast<size_t>(at));
      // What the encoder needed to begin lies before zero.
      for (int i = at < 0 ? static_cast<int>(-at) : 0; i < frame->nb_samples; ++i)
        film.sound.push_back(frame->format == AV_SAMPLE_FMT_FLTP ? reinterpret_cast<float *>(frame->data[0])[i] : reinterpret_cast<int16_t *>(frame->data[0])[i] / 32768.f);
    }
  }
  av_frame_free(&frame), av_packet_free(&packet), avcodec_free_context(&codec), avformat_close_input(&in);
  return film;
}
}  // namespace

int main(int argc, char **argv) {
  CHECK(argc == 4);
  const std::string folder = argv[3];
  char err[512] = "";
  rs_config config{RS_ABI_VERSION, argv[1], argv[2], nullptr};
  w = rs_open(&config, err, sizeof err);
  if (!w) std::fprintf(stderr, "%s\n", err);
  CHECK(w);
  for (const std::string topic : {"/mic", "/far"}) {
    const bool works = node.Subscribe<gz::msgs::Float_V>(topic, [topic](const gz::msgs::Float_V &m) {
      std::lock_guard l(mutex);
      Heard &h = heard[topic];
      const double t = static_cast<double>(m.header().stamp().sec()) + m.header().stamp().nsec() * 1e-9;
      if (h.start < 0) h.start = t;
      ++h.pieces, h.all.insert(h.all.end(), m.data().begin(), m.data().end());
    });
    CHECK(works);
  }
  auto motor = node.Advertise<gz::msgs::Actuators>("/rotor/command/motor_speed");
  std::this_thread::sleep_for(std::chrono::milliseconds(700));
  std::printf("%s\n", Tell("").c_str());
  CHECK(Tell("").find("rotor:rotor") != std::string::npos && Tell("").find("ears/mic") != std::string::npos);

  // The ball lands after 1 s, 5 m from one microphone; nothing else is heard.
  const auto fall = Next("/far", 1.6);
  double most = 0;
  size_t at = 0;
  for (size_t i = 0; i < fall.size(); ++i)
    if (std::fabs(fall[i]) > most) most = std::fabs(fall[i]), at = i;
  const double when = heard["/far"].start + static_cast<double>(at) / 48000;
  std::printf("%zu samples; the ball lands at 1.00 s and is heard at %.3f s with %.0f dB\n", fall.size(), when, 20 * std::log10(most / 28.3e-6));
  CHECK(std::fabs(when - 1.015) < 0.03 && most > 0.02);
  CHECK(Level(Next("/mic", 0.4)) < 35);

  // The propeller sounds by its speed: two blades.
  double levels[2];
  for (int i = 0; i < 2; ++i) {
    gz::msgs::Actuators m;
    m.add_velocity(i ? 700 : 400);
    motor.Publish(m);
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    Next("/mic", 0.4);
    const auto x = Next("/mic", 0.6);
    const double tone = Loudest(x, 16000, 80, 400), expected = (i ? 700 : 400) / M_PI;
    levels[i] = Level(x);
    std::printf("propeller at %d rad/s: %.0f Hz (%.0f), %.1f dB\n", i ? 700 : 400, tone, expected, levels[i]);
    CHECK(std::fabs(tone - expected) < 4);
  }
  CHECK(levels[0] > 50 && levels[1] > levels[0] + 7);
  gz::msgs::Actuators stop;
  stop.add_velocity(0), motor.Publish(stop);
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  Next("/mic", 0.5);

  // A sound given to a thing, one from a file, and a recording.
  const std::string file = folder + "/heard.wav";
  std::filesystem::remove(file);
  Tell("record=" + file + " microphone=ears/mic");
  Tell("model=box kind=siren level=120");
  Next("/mic", 0.3);
  const auto siren = Next("/mic", 1.4);
  std::printf("siren at 60 m: %.0f dB (84), %.0f Hz\n", Level(siren), Loudest(siren, 16000, 380, 640));
  CHECK(std::fabs(Level(siren) - 84) < 3);
  Tell("stop=" + file), Next("/mic", 0.1);
  CHECK(std::filesystem::file_size(file) > 50000);
  Tell("model=box file=" + file + " loop=no level=100");
  CHECK(Level(Next("/mic", 1.5)) > 45);
  Next("/mic", 1);
  CHECK(Level(Next("/mic", 0.4)) < 35);
  Tell("model=box kind=trumpet", false), Tell("model=box file=none.wav", false), Tell("record=" + file + " microphone=ears/mic", false), Tell("record=a.wav microphone=nose", false);

  // Films with sound: it begins with the first picture, and what is heard is where it is seen.
  {
    char told[4096] = "";
    const auto video = [&](const std::string &words) { return rs_tell(w, "video", words.c_str(), told, sizeof told) == 0; };
    rs_camera eye;
    CHECK(rs_cameras(w, &eye, 1) == 1);
    struct One { const char *name, *sound, *codec; int rate; };
    const One films[] = {{"film.mp4", "yes", "aac", 48000}, {"film.mkv", "ears/mic", "aac", 16000}, {"film.avi", "far", "pcm_s16le", 48000}};
    for (const One &f : films) {
      std::filesystem::remove(folder + "/" + f.name);
      if (!video("camera=eye to=" + folder + "/" + f.name + " sound=" + f.sound)) std::fprintf(stderr, "%s\n", told), std::exit(1);
    }
    CHECK(!video("camera=eye to=" + folder + "/film.ts sound=yes") && std::strstr(told, "not into .ts"));
    CHECK(!video("camera=eye to=udp://127.0.0.1:25711 sound=yes") && std::strstr(told, "only files"));
    CHECK(!video("camera=eye to=" + folder + "/film2.mp4 sound=nose") && std::strstr(told, "there are: ears/mic ears/far"));
    const std::vector<uint8_t> grey(64 * 48 * 3, 128);
    const auto before = rs_sim_time_ns(w);
    for (int i = 0; i < 40; ++i) {
      if (i == 20) Tell("model=box kind=siren level=120");
      CHECK(!rs_step(w, 25));
      if (i == 39) CHECK(!rs_step(w, 250));  // the last picture comes late; what is heard after it is not in the film
      CHECK(!rs_publish_image(w, eye.id, RS_IMAGE_RGB8, rs_sim_time_ns(w) - (i == 39 ? 500'000'000 : 0), grey.data(), grey.size(), err, sizeof err));
    }
    CHECK(video("stop=all"));
    std::printf("the siren begins %.2f s after the first picture, 60 m away\n", 19 * 0.05);
    for (const One &f : films) {
      const Film film = Open(folder + "/" + f.name);
      size_t from = 0;
      while (from < film.sound.size() && std::fabs(film.sound[from]) < 0.02) ++from;
      std::vector<float> loud(film.sound.begin() + static_cast<std::ptrdiff_t>(std::min(from + film.rate / 5, film.sound.size() - 1)), film.sound.end() - film.rate / 10);
      for (float &v : loud) v *= 1.41754f;
      std::printf("%s: %s, %d Hz, %d pictures, %.2f s of sound, the siren from %.3f s on with %.0f dB\n", f.name, film.codec.c_str(), film.rate, film.pictures,
                  static_cast<double>(film.sound.size()) / film.rate, static_cast<double>(from) / film.rate, Level(loud));
      CHECK(film.codec == f.codec && film.rate == f.rate && film.pictures == 40);
      CHECK(std::fabs(static_cast<double>(film.sound.size()) / film.rate - 2.0) < 0.07);
      const double late = std::strcmp(f.sound, "far") ? 0.95 + 0.175 : 0.95 + 0.2;
      CHECK(std::fabs(static_cast<double>(from) / film.rate - late) < 0.04);
      CHECK(std::fabs(Level(loud) - (std::strcmp(f.sound, "far") ? 84 : 82.5)) < 3);
    }
    CHECK(before > 0);
    Tell("model=box kind=none"), Next("/mic", 0.5);
  }

  // It is written into the file of the world.
  Tell("model=box kind=beep level=95");
  CHECK(!rs_step(w, 5));
  CHECK(!rs_save(w, (folder + "/saved.sdf").c_str(), err, sizeof err));
  std::stringstream saved;
  saved << std::ifstream(folder + "/saved.sdf").rdbuf();
  CHECK(saved.str().find("robosim:sound") != std::string::npos && saved.str().find("beep") != std::string::npos);

  // A person: louder at the ear that is nearer, silent when all stands still.
  rs_pose head{{0, 50, 0.5}, {1, 0, 0, 0}};  // looks along +x, the box is to the left
  std::vector<float> stereo(2 * 480), left, right;
  for (int i = 0; i < 100; ++i) {
    CHECK(!rs_step(w, 5));
    rs_listen(w, &head, stereo.data(), 480);
    for (size_t k = 0; k < 480 && i > 20; ++k) left.push_back(stereo[2 * k]), right.push_back(stereo[2 * k + 1]);
  }
  std::printf("a person: %.1f dB left, %.1f dB right\n", Level(left), Level(right));
  CHECK(Level(left) > Level(right) + 1.5 && Level(right) > 50);
  std::this_thread::sleep_for(std::chrono::milliseconds(600));
  for (int i = 0; i < 20; ++i) rs_listen(w, &head, stereo.data(), 480);
  for (const float v : stereo) CHECK(v == 0);
  rs_close(w);
  std::printf("ok\n");
}
