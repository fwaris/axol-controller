// Copyright 2026 Axol Controller contributors. SPDX-License-Identifier:
// Apache-2.0
#pragma once
#include "api/video_codecs/video_decoder.h"
#include <memory>
namespace livekit_ffi {
bool AxolH265DecoderAvailable();
std::unique_ptr<webrtc::VideoDecoder> CreateAxolH265Decoder();
} // namespace livekit_ffi
