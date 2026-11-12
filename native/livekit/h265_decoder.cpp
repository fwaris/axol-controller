// Copyright 2026 Axol Controller contributors. SPDX-License-Identifier:
// Apache-2.0 Native LiveKit decoder: encoded frames remain in WebRTC's RTP/RTCP
// pipeline.
#include "h265_decoder.h"
#include <algorithm>
#include <filesystem>
#include <windows.h>
extern "C" {
#include <libavcodec/avcodec.h>
#include <libavutil/imgutils.h>
#include <libswscale/swscale.h>
}
#include "api/video/i420_buffer.h"
#include "modules/video_coding/include/video_error_codes.h"
#include "rtc_base/logging.h"

namespace livekit_ffi {
namespace {
// Resolve the separate LGPL FFmpeg runtime explicitly. libwebrtc also embeds a
// restricted FFmpeg; linking unprefixed avcodec symbols would mix the two ABIs.
struct Ffmpeg {
#define FN(name) decltype(&name) name##_fn = nullptr
  FN(avcodec_find_decoder);
  FN(avcodec_alloc_context3);
  FN(avcodec_open2);
  FN(avcodec_free_context);
  FN(avcodec_send_packet);
  FN(avcodec_receive_frame);
  FN(avcodec_flush_buffers);
  FN(av_packet_alloc);
  FN(av_new_packet);
  FN(av_packet_free);
  FN(av_frame_alloc);
  FN(av_frame_free);
  FN(av_frame_unref);
  FN(sws_getCachedContext);
  FN(sws_scale);
  FN(sws_freeContext);
#undef FN
  bool available = false;
  Ffmpeg() {
    wchar_t override_path[32768];
    auto count =
        GetEnvironmentVariableW(L"LK_FFMPEG_DIR", override_path, 32768);
    std::filesystem::path directory;
    if (count > 0 && count < 32768) {
      directory = override_path;
    } else {
      HMODULE self = nullptr;
      GetModuleHandleExW(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS |
                             GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,
                         reinterpret_cast<LPCWSTR>(&CreateAxolH265Decoder),
                         &self);
      wchar_t path[32768];
      auto size = GetModuleFileNameW(self, path, 32768);
      if (!size || size >= 32768)
        return;
      // NuGet normally loads runtimes/win-x64/native/livekit_ffi.dll,
      // while application content is copied to <application>/video.
      auto parent = std::filesystem::path(path).parent_path();
      for (int depth = 0; depth <= 3; ++depth) {
        directory = parent / L"video";
        if (std::filesystem::is_regular_file(directory / L"avcodec-63.dll"))
          break;
        parent = parent.parent_path();
      }
    }
    constexpr DWORD flags =
        LOAD_LIBRARY_SEARCH_DLL_LOAD_DIR | LOAD_LIBRARY_SEARCH_DEFAULT_DIRS;
    auto util =
        LoadLibraryExW((directory / L"avutil-61.dll").c_str(), nullptr, flags);
    // avcodec's swresample dependency must be resolvable from its own
    // directory.
    auto codec =
        LoadLibraryExW((directory / L"avcodec-63.dll").c_str(), nullptr, flags);
    auto scale =
        LoadLibraryExW((directory / L"swscale-10.dll").c_str(), nullptr, flags);
    if (!util || !codec || !scale) {
      RTC_LOG(LS_ERROR) << "Axol H265: pinned LGPL FFmpeg runtime unavailable";
      return;
    }
#define LOAD(module, name)                                                     \
  name##_fn =                                                                  \
      reinterpret_cast<decltype(name##_fn)>(GetProcAddress(module, #name));    \
  if (!name##_fn)                                                              \
  return
    LOAD(codec, avcodec_find_decoder);
    LOAD(codec, avcodec_alloc_context3);
    LOAD(codec, avcodec_open2);
    LOAD(codec, avcodec_free_context);
    LOAD(codec, avcodec_send_packet);
    LOAD(codec, avcodec_receive_frame);
    LOAD(codec, avcodec_flush_buffers);
    LOAD(codec, av_packet_alloc);
    LOAD(codec, av_new_packet);
    LOAD(codec, av_packet_free);
    LOAD(util, av_frame_alloc);
    LOAD(util, av_frame_free);
    LOAD(util, av_frame_unref);
    LOAD(scale, sws_getCachedContext);
    LOAD(scale, sws_scale);
    LOAD(scale, sws_freeContext);
#undef LOAD
    available = avcodec_find_decoder_fn(AV_CODEC_ID_HEVC) != nullptr;
  }
};
Ffmpeg &Api() {
  static Ffmpeg api;
  return api;
}

class H265Decoder final : public webrtc::VideoDecoder {
public:
  ~H265Decoder() override { Release(); }
  bool Configure(const Settings &settings) override {
    Release();
    auto &api = Api();
    if (!api.available || settings.codec_type() != webrtc::kVideoCodecH265)
      return false;
    context_ = api.avcodec_alloc_context3_fn(
        api.avcodec_find_decoder_fn(AV_CODEC_ID_HEVC));
    frame_ = api.av_frame_alloc_fn();
    if (!context_ || !frame_) {
      Release();
      return false;
    }
    // Slice threads produce each frame synchronously: no frame-thread delay.
    context_->thread_type = FF_THREAD_SLICE;
    context_->thread_count = std::clamp(settings.number_of_cores(), 1, 4);
    context_->max_pixels = 4096LL * 4096LL;
    context_->flags |= AV_CODEC_FLAG_LOW_DELAY;
    if (api.avcodec_open2_fn(context_, context_->codec, nullptr) < 0) {
      Release();
      return false;
    }
    needs_keyframe_ = true;
    RTC_LOG(LS_INFO)
        << "Axol H265 native LiveKit decoder configured (FFmpeg LGPL)";
    return true;
  }
  int32_t RegisterDecodeCompleteCallback(
      webrtc::DecodedImageCallback *callback) override {
    callback_ = callback;
    return WEBRTC_VIDEO_CODEC_OK;
  }
  int32_t Release() override {
    auto &api = Api();
    if (scale_)
      api.sws_freeContext_fn(scale_);
    scale_ = nullptr;
    if (frame_)
      api.av_frame_free_fn(&frame_);
    if (context_)
      api.avcodec_free_context_fn(&context_);
    needs_keyframe_ = true;
    return WEBRTC_VIDEO_CODEC_OK;
  }
  DecoderInfo GetDecoderInfo() const override {
    DecoderInfo info;
    info.implementation_name = "Axol FFmpeg H265 (native LiveKit)";
    info.is_hardware_accelerated = false;
    return info;
  }
  int32_t Decode(const webrtc::EncodedImage &input, bool missing,
                 int64_t) override {
    if (!context_ || !callback_)
      return WEBRTC_VIDEO_CODEC_UNINITIALIZED;
    auto &api = Api();
    if (!input.data() || !input.size() || input.size() > 8 * 1024 * 1024)
      return WEBRTC_VIDEO_CODEC_ERR_PARAMETER;
    if (missing) {
      api.avcodec_flush_buffers_fn(context_);
      needs_keyframe_ = true;
    }
    const bool key = input._frameType == webrtc::VideoFrameType::kVideoFrameKey;
    if (needs_keyframe_ && !key)
      return WEBRTC_VIDEO_CODEC_ERROR;
    auto packet = api.av_packet_alloc_fn();
    if (!packet)
      return WEBRTC_VIDEO_CODEC_MEMORY;
    // av_new_packet provides FFmpeg's mandatory zero padding beyond the
    // payload.
    auto status = api.av_new_packet_fn(packet, static_cast<int>(input.size()));
    if (status >= 0) {
      memcpy(packet->data, input.data(), input.size());
      packet->pts = packet->dts = input.RtpTimestamp();
      status = api.avcodec_send_packet_fn(context_, packet);
    }
    api.av_packet_free_fn(&packet);
    if (status < 0) {
      needs_keyframe_ = true;
      return WEBRTC_VIDEO_CODEC_ERROR;
    }
    needs_keyframe_ = false;
    while ((status = api.avcodec_receive_frame_fn(context_, frame_)) >= 0) {
      if (frame_->width < 1 || frame_->height < 1 || frame_->width > 4096 ||
          frame_->height > 4096 || frame_->pts == AV_NOPTS_VALUE) {
        api.av_frame_unref_fn(frame_);
        needs_keyframe_ = true;
        return WEBRTC_VIDEO_CODEC_ERROR;
      }
      auto pixels = webrtc::I420Buffer::Create(frame_->width, frame_->height);
      scale_ = api.sws_getCachedContext_fn(
          scale_, frame_->width, frame_->height,
          static_cast<AVPixelFormat>(frame_->format), frame_->width,
          frame_->height, AV_PIX_FMT_YUV420P, SWS_BILINEAR, nullptr, nullptr,
          nullptr);
      if (!scale_) {
        api.av_frame_unref_fn(frame_);
        return WEBRTC_VIDEO_CODEC_MEMORY;
      }
      uint8_t *destination[] = {pixels->MutableDataY(), pixels->MutableDataU(),
                                pixels->MutableDataV(), nullptr};
      int strides[] = {pixels->StrideY(), pixels->StrideU(), pixels->StrideV(),
                       0};
      auto rows = api.sws_scale_fn(scale_, frame_->data, frame_->linesize, 0,
                                   frame_->height, destination, strides);
      if (rows != frame_->height) {
        api.av_frame_unref_fn(frame_);
        return WEBRTC_VIDEO_CODEC_ERROR;
      }
      auto decoded = webrtc::VideoFrame::Builder()
                         .set_video_frame_buffer(pixels)
                         .set_timestamp_rtp(static_cast<uint32_t>(frame_->pts))
                         .build();
      api.av_frame_unref_fn(frame_);
      callback_->Decoded(decoded, std::nullopt, std::nullopt);
    }
    if (status != AVERROR(EAGAIN) && status != AVERROR_EOF) {
      needs_keyframe_ = true;
      return WEBRTC_VIDEO_CODEC_ERROR;
    }
    return WEBRTC_VIDEO_CODEC_OK;
  }

private:
  AVCodecContext *context_ = nullptr;
  AVFrame *frame_ = nullptr;
  SwsContext *scale_ = nullptr;
  webrtc::DecodedImageCallback *callback_ = nullptr;
  bool needs_keyframe_ = true;
};
} // namespace
bool AxolH265DecoderAvailable() { return Api().available; }
std::unique_ptr<webrtc::VideoDecoder> CreateAxolH265Decoder() {
  return std::make_unique<H265Decoder>();
}
} // namespace livekit_ffi
