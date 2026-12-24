#!/usr/bin/env bash
# Builds what sends and records the pictures of cameras: FFmpeg without its GPL parts (LGPL 2.1), with OpenH264 (BSD) for
# H.264 and kvazaar (BSD) for H.265 in the place of x264 and x265, which are GPL.
# usage: build_video.sh   (result: build/video/{include,lib}; done once, takes about three minutes)
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"; W="$ROOT/build/video"
[ ! -f "$W/.done-1" ] || exit 0
mkdir -p "$W/src"; cd "$W/src"
fetch() { # FILE URL SHA256
  [ -f "$1" ] || { curl -fsSL -o "$1.part" "$2"; mv "$1.part" "$1"; }
  echo "$3  $1" | sha256sum -c --quiet; tar -xf "$1"
}
fetch nasm-2.16.03.tar.xz https://www.nasm.us/pub/nasm/releasebuilds/2.16.03/nasm-2.16.03.tar.xz 1412a1c760bbd05db026b6c0d1657affd6631cd0a63cddb6f73cc6d4aa616148
fetch openh264-2.6.0.tar.gz https://github.com/cisco/openh264/archive/refs/tags/v2.6.0.tar.gz 558544ad358283a7ab2930d69a9ceddf913f4a51ee9bf1bfb9e377322af81a69
fetch kvazaar-2.3.1.tar.gz https://github.com/ultravideo/kvazaar/releases/download/v2.3.1/kvazaar-2.3.1.tar.gz 2510b8ecc2bf384bbc7b8fc2756bbfa8a8c173b57634c8dfdd8bea6733e56c46
fetch ffmpeg-7.1.1.tar.xz https://ffmpeg.org/releases/ffmpeg-7.1.1.tar.xz 733984395e0dbbe5c046abda2dc49a5544e7e0e1e2366bba849222ae9e3a03b1
run() { env -i HOME="$HOME" PATH="$W/tools/bin:/usr/bin:/bin" PKG_CONFIG_PATH="$W/lib/pkgconfig" "$@"; }
J="${JOBS:-6}"
(cd nasm-2.16.03; run ./configure -q --prefix="$W/tools"; run make -s -j"$J" nasm; mkdir -p "$W/tools/bin"; cp nasm "$W/tools/bin/")
(cd openh264-2.6.0; run make -s -j"$J" PREFIX="$W" BUILDTYPE=Release install-shared)
(cd kvazaar-2.3.1; run ./configure -q --prefix="$W" --disable-static; run make -s -j"$J" -C src libkvazaar.la; run make -s install)
(cd ffmpeg-7.1.1
  # Everything off, and only what cameras need on. No --enable-gpl, no --enable-nonfree.
  run ./configure --prefix="$W" --enable-shared --disable-static --disable-programs --disable-doc --disable-everything --disable-autodetect \
    --enable-pthreads --enable-libopenh264 --enable-libkvazaar --enable-zlib \
    --enable-encoder=libopenh264,libkvazaar,mjpeg,rawvideo,ffv1,pcm_s16le,aac --enable-decoder=h264,hevc,mjpeg,rawvideo,ffv1,pcm_s16le,aac \
    --enable-muxer=rtp,mp4,matroska,mpegts,mpjpeg,yuv4mpegpipe,rawvideo,avi,h264,hevc,mjpeg,wav \
    --enable-demuxer=rtp,rtsp,sdp,mov,matroska,mpegts,mjpeg,mpjpeg,yuv4mpegpipe,rawvideo,avi,h264,hevc,wav \
    --enable-parser=h264,hevc,mjpeg,aac --enable-protocol=file,udp,rtp,tcp,http \
    --enable-bsf=h264_mp4toannexb,hevc_mp4toannexb,extract_extradata,dump_extra --enable-filter=null \
    --disable-avdevice --disable-avfilter --disable-postproc --extra-ldflags="-Wl,-rpath,'\$\$ORIGIN'" >configure.txt
  grep -q '^License: LGPL' configure.txt || { echo "video: FFmpeg would not be LGPL"; exit 1; }
  run make -s -j"$J"; run make -s install)
touch "$W/.done-1"; echo "video: ok, $W/lib"
