#include "video_output.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <stdexcept>

extern "C" {
#include <libavcodec/avcodec.h>
#include <libavformat/avformat.h>
#include <libavutil/imgutils.h>
#include <libavutil/opt.h>
#include <libswscale/swscale.h>
}

namespace robosim {
namespace {

constexpr int kClock = 90000;  // ticks a second, as RTP counts video
constexpr double kFull = 1.0023743 * 1.41421356;  // pascal: a tone of 94 dB, the usual reference of microphones, fills the file

// What is louder is pressed together instead of cut off.
float Softly(double x) { return static_cast<float>(std::fabs(x) <= 0.7 ? x : std::copysign(0.7 + 0.29 * std::tanh((std::fabs(x) - 0.7) / 0.29), x)); }

std::string Why(int code) {
  char text[AV_ERROR_MAX_STRING_SIZE] = "";
  av_strerror(code, text, sizeof text);
  return text;
}

void Check(int code, const std::string &what) {
  if (code < 0) throw std::runtime_error("video: " + what + ": " + Why(code));
}

std::string Ending(const std::string &file) {
  std::string e = std::filesystem::path(file).extension();
  std::transform(e.begin(), e.end(), e.begin(), [](unsigned char c) { return std::tolower(c); });
  return e;
}

}  // namespace

VideoOutput::VideoOutput(Way way, VideoFormat format, uint32_t width, uint32_t height, double rate, const std::string &file, Send send)
    : way_(way), format_(std::move(format)), from_width_(width), from_height_(height), send_(std::move(send)) {
  static const bool quiet = (av_log_set_level(AV_LOG_FATAL), true);
  (void)quiet;
  const std::string ending = way == Way::kFile ? Ending(file) : "";
  if (format_.codec == "h.264" || format_.codec == "avc") format_.codec = "h264";
  if (format_.codec == "h.265" || format_.codec == "hevc") format_.codec = "h265";
  if (format_.codec == "yuv" || format_.codec == "uncompressed") format_.codec = "raw";
  if (format_.codec == "jpeg" || format_.codec == "motion_jpeg") format_.codec = "mjpeg";
  if (format_.codec.empty())
    format_.codec = ending == ".y4m" || ending == ".yuv" ? "raw" : ending == ".avi" || ending == ".mjpeg" || way == Way::kPictures ? "mjpeg" : ending == ".h265" ? "h265" : "h264";
  // Colours are stored for two by two pixels.
  format_.width = (format_.width ? format_.width : width) & ~1u, format_.height = (format_.height ? format_.height : height) & ~1u;
  if (format_.width < 16 || format_.height < 16 || format_.width > 7680 || format_.height > 7680) throw std::runtime_error("video: the picture must be 16 to 7680 pixels wide and high");
  format_.rate = format_.rate > 0 ? std::min(format_.rate, rate) : rate;
  if (!(format_.keys > 0)) format_.keys = 1;
  if (format_.bitrate <= 0) format_.bitrate = std::clamp(format_.width * format_.height * format_.rate * (format_.codec == "h265" ? 0.06 : 0.1) / 1000, 300.0, 50000.0);
  try {
    Open(file);
  } catch (...) {
    Close();
    throw;
  }
  thread_ = std::thread([this] { Run(); });
}

VideoOutput::~VideoOutput() { Finish(); }

void VideoOutput::Finish() {
  std::call_once(over_, [this] {
    {
      std::lock_guard lock(mutex_);
      stop_ = true;
    }
    changed_.notify_all();
    thread_.join();
    Close();
  });
}

std::string VideoOutput::Error() const {
  std::lock_guard lock(mutex_);
  return error_;
}

bool VideoOutput::Hear(double time, const std::vector<float> &pascal) {
  {
    std::lock_guard lock(mutex_);
    if (stop_ || !error_.empty() || !voice_) return false;
    heard_.push_back({time, pascal});
    if (heard_.size() > 5000) heard_.pop_front();  // no pictures come
  }
  return true;
}

int VideoOutput::Write(void *self, const uint8_t *data, int size) {
  auto *me = static_cast<VideoOutput *>(self);
  me->bytes_ += size;
  me->send_(data, size);
  return size;
}

void VideoOutput::Open(const std::string &file) {
  const std::string &name = format_.codec;
  const char *encoder = name == "h264" ? "libopenh264" : name == "h265" ? "libkvazaar" : name == "mjpeg" ? "mjpeg" : name == "raw" ? "rawvideo" : name == "ffv1" ? "ffv1" : nullptr;
  if (!encoder) throw std::runtime_error("video: there is no codec " + name + "; there are h264, h265, mjpeg, raw and ffv1");
  const AVCodec *codec = avcodec_find_encoder_by_name(encoder);
  if (!codec) throw std::runtime_error("video: this build has no encoder for " + name);
  codec_ = avcodec_alloc_context3(codec);
  codec_->width = static_cast<int>(format_.width), codec_->height = static_cast<int>(format_.height);
  AVPixelFormat pixels = AV_PIX_FMT_YUV420P;
  if (name == "raw") {
    const std::string wanted = format_.pixels.empty() ? "yuv420p" : format_.pixels == "yuyv" ? "yuyv422" : format_.pixels == "uyvy" ? "uyvy422" : format_.pixels == "i420" ? "yuv420p" : format_.pixels;
    pixels = av_get_pix_fmt(wanted.c_str());
    if (pixels != AV_PIX_FMT_YUV420P && pixels != AV_PIX_FMT_NV12 && pixels != AV_PIX_FMT_YUYV422 && pixels != AV_PIX_FMT_UYVY422 && pixels != AV_PIX_FMT_RGB24 && pixels != AV_PIX_FMT_GRAY8)
      throw std::runtime_error("video: raw pixels are yuv420p, nv12, yuyv422, uyvy422, rgb24 or gray, not " + wanted);
    format_.pixels = wanted;
  } else {
    format_.pixels.clear();
  }
  if (name == "ffv1") pixels = AV_PIX_FMT_BGR0;  // nothing gets lost
  const bool rgb = pixels == AV_PIX_FMT_BGR0 || pixels == AV_PIX_FMT_RGB24;
  codec_->pix_fmt = pixels;
  codec_->color_range = rgb || name == "mjpeg" ? AVCOL_RANGE_JPEG : AVCOL_RANGE_MPEG;
  codec_->colorspace = rgb ? AVCOL_SPC_RGB : name == "mjpeg" ? AVCOL_SPC_BT470BG : AVCOL_SPC_BT709;
  codec_->color_primaries = AVCOL_PRI_BT709, codec_->color_trc = AVCOL_TRC_BT709;
  const AVRational rate = av_d2q(format_.rate, 1001000);
  const std::string ending = way_ == Way::kFile ? Ending(file) : "";
  // These know nothing of times, only of a rate.
  const bool even = ending == ".y4m" || ending == ".avi";
  codec_->time_base = even ? av_inv_q(rate) : AVRational{1, kClock};
  codec_->framerate = rate;
  const int keys = std::max(1, static_cast<int>(std::lround(format_.keys * format_.rate)));
  AVDictionary *options = nullptr;
  if (name == "h264" || name == "h265") codec_->bit_rate = static_cast<int64_t>(format_.bitrate * 1000), codec_->gop_size = keys, codec_->max_b_frames = 0;
  if (name == "h264") {
    codec_->thread_count = codec_->slices = format_.height >= 480 ? 4 : 1;
    av_dict_set(&options, "allow_skip_frames", "0", 0);
    if (way_ == Way::kFile) av_dict_set(&options, "profile", "high", 0);
  }
  if (name == "h265") {
    // Without B pictures: players would hold each picture back for one more, and ffmpeg could not copy the stream.
    const std::string more = "enable-logging=0,preset=ultrafast,threads=4,owf=1,gop=0,bipred=0,period=" + std::to_string(keys);
    av_dict_set(&options, "kvazaar-params", more.c_str(), 0);
  }
  if (name == "mjpeg") {
    codec_->flags |= AV_CODEC_FLAG_QSCALE;
    codec_->global_quality = 3 * FF_QP2LAMBDA;
    codec_->strict_std_compliance = FF_COMPLIANCE_UNOFFICIAL;  // the full range in yuv420p
    codec_->thread_count = way_ == Way::kRtp ? 1 : 4, codec_->thread_type = FF_THREAD_SLICE;  // RTP carries no slices of it
    av_dict_set(&options, "huffman", "default", 0);  // RTP knows no other tables
  }

  const char *muxer = way_ == Way::kRtp ? "rtp" : way_ == Way::kTs ? "mpegts" : way_ == Way::kPictures ? nullptr : "";
  if (muxer) {
    const char *kind = *muxer ? muxer : ending == ".yuv" ? "rawvideo" : ending == ".h265" ? "hevc" : ending == ".ts" ? "mpegts" : ending == ".mjpg" ? "mjpeg" : nullptr;
    if (avformat_alloc_output_context2(&muxer_, nullptr, kind, way_ == Way::kFile ? file.c_str() : nullptr) < 0 || !muxer_)
      throw std::runtime_error("video: unknown kind of file " + ending + "; there are .mp4 .mkv .avi .ts .y4m .yuv .h264 .h265 .mjpeg");
    if (avformat_query_codec(muxer_->oformat, codec->id, FF_COMPLIANCE_EXPERIMENTAL) == 0)
      throw std::runtime_error("video: " + (way_ == Way::kFile ? ending + " files" : std::string("this stream")) + " cannot hold " + name);
    if (muxer_->oformat->flags & AVFMT_GLOBALHEADER || way_ != Way::kFile) codec_->flags |= AV_CODEC_FLAG_GLOBAL_HEADER;
  }
  const int opened = avcodec_open2(codec_, codec, &options);
  av_dict_free(&options);
  Check(opened, "cannot encode " + name + " at " + std::to_string(format_.width) + "x" + std::to_string(format_.height));

  frame_ = av_frame_alloc(), packet_ = av_packet_alloc();
  frame_->width = codec_->width, frame_->height = codec_->height, frame_->format = pixels;
  frame_->color_range = codec_->color_range, frame_->colorspace = codec_->colorspace;
  Check(av_frame_get_buffer(frame_, 0), "no memory");
  const bool same = format_.width == (from_width_ & ~1u) && format_.height == (from_height_ & ~1u);
  // An odd line at the edge falls away.
  scale_ = sws_getContext(static_cast<int>(same ? format_.width : from_width_), static_cast<int>(same ? format_.height : from_height_), AV_PIX_FMT_RGB24, codec_->width, codec_->height, pixels,
                          same ? SWS_POINT | SWS_ACCURATE_RND : SWS_AREA, nullptr, nullptr, nullptr);
  if (!scale_) throw std::runtime_error("video: these colours cannot be made");
  if (!rgb) {
    const int *table = sws_getCoefficients(name == "mjpeg" ? SWS_CS_ITU601 : SWS_CS_ITU709);
    sws_setColorspaceDetails(scale_, table, 1, table, name == "mjpeg" ? 1 : 0, 0, 1 << 16, 1 << 16);
  }
  if (!muxer_) return;

  AVStream *stream = avformat_new_stream(muxer_, nullptr);
  Check(avcodec_parameters_from_context(stream->codecpar, codec_), "no parameters");
  stream->time_base = codec_->time_base, stream->avg_frame_rate = stream->r_frame_rate = rate;
  if (format_.sound) OpenSound(ending);
  if (way_ == Way::kFile) {
    std::error_code error;
    if (const auto folder = std::filesystem::path(file).parent_path(); !folder.empty()) std::filesystem::create_directories(folder, error);
    if (std::filesystem::exists(file)) throw std::runtime_error("video: there is already a file " + file);
    Check(avio_open(&muxer_->pb, file.c_str(), AVIO_FLAG_WRITE), "cannot write " + file);
  } else {
    constexpr int kUdp = 1316;  // seven packets of MPEG-TS, and small enough for every network
    const int most = way_ == Way::kRtp ? 1400 : kUdp;
    muxer_->pb = avio_alloc_context(static_cast<uint8_t *>(av_malloc(most)), most, 1, this, nullptr, &Write, nullptr);
    muxer_->pb->max_packet_size = most, muxer_->packet_size = most;
    muxer_->flags |= AVFMT_FLAG_FLUSH_PACKETS;
    headers_ = name == "h264" || name == "h265";
  }
  AVDictionary *more = nullptr;
  if (ending == ".mp4" || ending == ".mov")  // can be read even when the simulator dies
    av_dict_set(&more, "movflags", "+hybrid_fragmented+frag_keyframe", 0);
  const int begun = avformat_write_header(muxer_, &more);
  av_dict_free(&more);
  Check(begun, "cannot begin");
  begun_ = true;
  if (way_ == Way::kRtp) {
    char text[4096] = "";
    AVFormatContext *one[] = {muxer_};
    Check(av_sdp_create(one, 1, text, sizeof text), "no description of the stream");
    sdp_ = text;
  }
}

void VideoOutput::OpenSound(const std::string &ending) {
  const bool plain = ending == ".avi";
  if (way_ != Way::kFile || !(plain || ending == ".mp4" || ending == ".mov" || ending == ".mkv")) throw std::runtime_error("video: sound goes into .mp4 .mov .mkv and .avi files, not into " + (ending.empty() ? "streams" : ending));
  const AVCodec *codec = avcodec_find_encoder(plain ? AV_CODEC_ID_PCM_S16LE : AV_CODEC_ID_AAC);
  if (!codec) throw std::runtime_error("video: this build has no encoder for sound");
  voice_ = avcodec_alloc_context3(codec);
  voice_->sample_rate = static_cast<int>(format_.sound), voice_->sample_fmt = plain ? AV_SAMPLE_FMT_S16 : AV_SAMPLE_FMT_FLTP;
  voice_->time_base = {1, voice_->sample_rate};
  voice_->bit_rate = std::min<int64_t>(128000, 4 * voice_->sample_rate);
  av_channel_layout_default(&voice_->ch_layout, 1);
  if (muxer_->oformat->flags & AVFMT_GLOBALHEADER) voice_->flags |= AV_CODEC_FLAG_GLOBAL_HEADER;
  Check(avcodec_open2(voice_, codec, nullptr), "cannot encode the sound");
  voice_stream_ = avformat_new_stream(muxer_, nullptr);
  Check(avcodec_parameters_from_context(voice_stream_->codecpar, voice_), "no parameters");
  voice_stream_->time_base = voice_->time_base;
  voice_frame_ = av_frame_alloc();
  voice_frame_->nb_samples = voice_->frame_size ? voice_->frame_size : 1024;
  voice_frame_->format = voice_->sample_fmt, voice_frame_->sample_rate = voice_->sample_rate;
  av_channel_layout_copy(&voice_frame_->ch_layout, &voice_->ch_layout);
  Check(av_frame_get_buffer(voice_frame_, 0), "no memory");
}

// Sound begins with the first picture and stays with the time of the world: gaps become silence, what comes twice falls away.
void VideoOutput::EncodeSound(bool end) {
  if (!voice_ || first_ < 0) return;
  std::deque<Heard> heard;
  {
    std::lock_guard lock(mutex_);
    heard.swap(heard_);
  }
  const double rate = format_.sound;
  for (const Heard &h : heard) {
    const int64_t at = std::llround((h.time + (shift_ - first_) * 1e-9) * rate), slack = static_cast<int64_t>(rate / 50);
    int64_t skip = at < voiced_ - slack || voiced_ == 0 ? voiced_ - at : 0;
    if (skip >= static_cast<int64_t>(h.samples.size())) continue;
    if (at > voiced_ + slack || (voiced_ == 0 && at > 0)) {
      const int64_t gap = std::min(at - voiced_, static_cast<int64_t>(600 * rate));
      samples_.insert(samples_.end(), static_cast<size_t>(gap), 0.f), voiced_ += gap;
    }
    skip = std::max<int64_t>(skip, 0);
    for (size_t i = static_cast<size_t>(skip); i < h.samples.size(); ++i) samples_.push_back(Softly(h.samples[i] / kFull));
    voiced_ += static_cast<int64_t>(h.samples.size()) - skip;
  }
  const auto size = static_cast<size_t>(voice_->frame_size ? voice_->frame_size : 1024);
  // Not beyond the last picture, which comes later than its sound.
  const auto until = static_cast<int64_t>(((last_time_ + shift_ - first_) * 1e-9 + 1 / format_.rate) * rate) - voice_pts_;
  auto due = static_cast<size_t>(std::clamp<int64_t>(until, 0, static_cast<int64_t>(samples_.size())));
  if (end) samples_.resize(due), samples_.resize(due = (due + size - 1) / size * size, 0.f);
  const auto take = [&](const AVFrame *frame) {
    Check(avcodec_send_frame(voice_, frame), "encoding the sound");
    for (int got; (got = avcodec_receive_packet(voice_, packet_)) != AVERROR(EAGAIN) && got != AVERROR_EOF;) {
      Check(got, "encoding the sound");
      bytes_ += packet_->size;
      packet_->stream_index = voice_stream_->index;
      av_packet_rescale_ts(packet_, voice_->time_base, voice_stream_->time_base);
      Check(av_interleaved_write_frame(muxer_, packet_), "writing");
    }
  };
  size_t done = 0;
  for (; done + size <= due; done += size) {
    Check(av_frame_make_writable(voice_frame_), "no memory");
    for (size_t i = 0; i < size; ++i) {
      if (voice_->sample_fmt == AV_SAMPLE_FMT_FLTP) reinterpret_cast<float *>(voice_frame_->data[0])[i] = samples_[done + i];
      else reinterpret_cast<int16_t *>(voice_frame_->data[0])[i] = static_cast<int16_t>(std::lround(32767 * samples_[done + i]));
    }
    voice_frame_->pts = voice_pts_, voice_pts_ += static_cast<int64_t>(size);
    take(voice_frame_);
  }
  samples_.erase(samples_.begin(), samples_.begin() + static_cast<std::ptrdiff_t>(done));
  if (end) take(nullptr);
}

void VideoOutput::Close() {
  if (muxer_ && begun_) av_write_trailer(muxer_);
  if (muxer_ && muxer_->pb) {
    if (way_ == Way::kFile) {
      avio_closep(&muxer_->pb);
    } else {
      av_freep(&muxer_->pb->buffer);
      avio_context_free(&muxer_->pb);
    }
  }
  avformat_free_context(muxer_), muxer_ = nullptr;
  av_frame_free(&voice_frame_), avcodec_free_context(&voice_);
  av_frame_free(&frame_), av_packet_free(&packet_);
  sws_freeContext(scale_), scale_ = nullptr;
  avcodec_free_context(&codec_);
}

void VideoOutput::Put(const std::shared_ptr<const Picture> &picture) {
  std::unique_lock lock(mutex_);
  if (stop_ || !error_.empty()) return;
  // A live picture that comes late is worth nothing; a file waits for the encoder.
  if (way_ == Way::kFile) changed_.wait_for(lock, std::chrono::seconds(2), [this] { return queue_.size() < 8 || stop_; });
  if (queue_.size() >= (way_ == Way::kFile ? 8u : 2u)) queue_.pop_front(), ++missed_;
  queue_.push_back(picture);
  lock.unlock();
  changed_.notify_all();
}

void VideoOutput::Run() {
  try {
    while (true) {
      std::shared_ptr<const Picture> next;
      {
        std::unique_lock lock(mutex_);
        changed_.wait(lock, [this] { return stop_ || !queue_.empty(); });
        if (queue_.empty()) break;
        if (stop_ && way_ != Way::kFile) break;
        next = std::move(queue_.front());
        queue_.pop_front();
      }
      changed_.notify_all();
      Encode(next.get());
      EncodeSound(false);
    }
    if (way_ == Way::kFile) Encode(nullptr), EncodeSound(true);
  } catch (const std::exception &e) {
    std::lock_guard lock(mutex_);
    error_ = e.what();
    queue_.clear();
  }
}

void VideoOutput::Encode(const Picture *picture) {
  if (picture) {
    const double seconds = picture->time * 1e-9, step = 1 / format_.rate;
    if (seconds < due_ - 10 * step) due_ = -1e18;  // the world began anew
    if (seconds < due_ - 0.1 * step) return;
    due_ = seconds > due_ + 2 * step ? seconds + step : due_ + step;

    Check(av_frame_make_writable(frame_), "no memory");
    const uint8_t *from[1] = {picture->rgb.data()};
    const int stride[1] = {static_cast<int>(from_width_ * 3)};
    const bool same = format_.width == (from_width_ & ~1u) && format_.height == (from_height_ & ~1u);
    sws_scale(scale_, from, stride, 0, static_cast<int>(same ? format_.height : from_height_), frame_->data, frame_->linesize);
    // A file plays in the time of the world, a stream in that of whoever watches.
    int64_t now = way_ == Way::kFile ? picture->time : std::chrono::steady_clock::now().time_since_epoch().count();
    if (first_ < 0) first_ = now;
    if (way_ == Way::kFile && now < last_time_) shift_ += last_time_ - now + static_cast<int64_t>(1e9 * step);
    last_time_ = now;
    int64_t pts = av_rescale_q(now + shift_ - first_, {1, 1000000000}, codec_->time_base);
    if (pts <= last_pts_) pts = last_pts_ + 1;
    last_pts_ = frame_->pts = pts;
    frame_->pict_type = key_.exchange(false) ? AV_PICTURE_TYPE_I : AV_PICTURE_TYPE_NONE;
    frame_->quality = codec_->global_quality;
  }
  Check(avcodec_send_frame(codec_, picture ? frame_ : nullptr), "encoding");
  while (true) {
    const int got = avcodec_receive_packet(codec_, packet_);
    if (got == AVERROR(EAGAIN) || got == AVERROR_EOF) return;
    Check(got, "encoding");
    ++frames_;
    if (way_ == Way::kPictures) {
      bytes_ += packet_->size;
      send_(packet_->data, packet_->size);
      av_packet_unref(packet_);
      continue;
    }
    if (headers_ && packet_->flags & AV_PKT_FLAG_KEY && codec_->extradata_size > 0) {
      // Whoever comes later needs the parameters, too.
      const int more = codec_->extradata_size, old = packet_->size;
      Check(av_grow_packet(packet_, more), "no memory");
      Check(av_packet_make_writable(packet_), "no memory");
      std::memmove(packet_->data + more, packet_->data, old);
      std::memcpy(packet_->data, codec_->extradata, more);
    }
    if (way_ == Way::kFile) bytes_ += packet_->size;
    if (packet_->duration <= 0) packet_->duration = av_rescale_q(1, av_inv_q(codec_->framerate), codec_->time_base);
    packet_->stream_index = 0;
    av_packet_rescale_ts(packet_, codec_->time_base, muxer_->streams[0]->time_base);
    const int written = way_ == Way::kFile ? av_interleaved_write_frame(muxer_, packet_) : av_write_frame(muxer_, packet_);
    av_packet_unref(packet_);
    Check(written, "writing");
    if (way_ != Way::kFile) avio_flush(muxer_->pb);
  }
}

}  // namespace robosim
