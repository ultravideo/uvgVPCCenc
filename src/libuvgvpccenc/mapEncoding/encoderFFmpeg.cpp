/*****************************************************************************
 * This file is part of uvgVPCCenc V-PCC encoder.
 *
 * Copyright (c) 2024-present, Tampere University, ITU/ISO/IEC, project contributors
 * All rights reserved.
 * 
 * Redistribution and use in source and binary forms, with or without modification,
 * are permitted (subject to the limitations in the disclaimer below) provided that the following conditions are met:
 * 
 * * Redistributions of source code must retain the above copyright notice, this
 *   list of conditions and the following disclaimer.
 * 
 * * Redistributions in binary form must reproduce the above copyright notice, this
 *   list of conditions and the following disclaimer in the documentation and/or
 *   other materials provided with the distribution.
 * 
 * * Neither the name of Tampere University, ITU/ISO/IEC nor the names of its
 *   contributors may be used to endorse or promote products derived from
 *   this software without specific prior written permission.
 * 
 * NO EXPRESS OR IMPLIED LICENSES TO ANY PARTY'S PATENT RIGHTS ARE GRANTED BY THIS LICENSE.
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND
 * ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
 * WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR
 * ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
 * INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 * LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION HOWEVER CAUSED AND ON
 * ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 * INCLUDING NEGLIGENCE OR OTHERWISE ARISING IN ANY WAY OUT OF THE USE OF THIS
 ****************************************************************************/

/// \file Interface between uvgVPCCenc and the encoders of the FFmpeg library libavcodec, implementing 'abstract2DMapEncoder'.

#include "encoderFFmpeg.hpp"

extern "C" {
#include <libavcodec/avcodec.h>
#include <libavutil/dict.h>
#include <libavutil/error.h>
#include <libavutil/frame.h>
#include <libavutil/log.h>
}

#include <array>
#include <cstdarg>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <iterator>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "utils/parameters.hpp"
#include "utils/types.hpp"
#include "uvgutils/log.hpp"

using namespace uvgvpcc_enc;

namespace {

// ISO/IEC 23090-5 ptl_profile_codec_group_idc values of the codecs FFmpeg can encode.
constexpr uint8_t CODEC_GROUP_AVC_PROGRESSIVE_HIGH = 0;
constexpr uint8_t CODEC_GROUP_HEVC_MAIN10 = 1;

// The picture size of the probe encoder opened by the constructor.
constexpr int PROBE_SIZE = 64;

struct CodecContextDeleter {
    void operator()(AVCodecContext* context) const { avcodec_free_context(&context); }
};
struct FrameDeleter {
    void operator()(AVFrame* frame) const { av_frame_free(&frame); }
};
struct PacketDeleter {
    void operator()(AVPacket* packet) const { av_packet_free(&packet); }
};
using CodecContext = std::unique_ptr<AVCodecContext, CodecContextDeleter>;
using Frame = std::unique_ptr<AVFrame, FrameDeleter>;
using Packet = std::unique_ptr<AVPacket, PacketDeleter>;

// FFmpeg error messages of the calling thread, added to the exceptions: they explain why an option is refused.
std::string& ffmpegThreadLog() {
    thread_local std::string log;
    return log;
}

// The FFmpeg error messages of the calling thread, to end an exception message.
std::string ffmpegErrors() {
    std::string log = ffmpegThreadLog();
    while (!log.empty() && log.back() == '\n') {
        log.pop_back();
    }
    return log.empty() ? "" : "\n" + log;
}

std::string errorString(const int error) {
    std::array<char, AV_ERROR_MAX_STRING_SIZE> buffer{};
    av_strerror(error, buffer.data(), buffer.size());
    return buffer.data();
}

// FFmpeg messages go to the uvgVPCCenc logger. The informative messages of the encoders (settings, statistics) are DEBUG messages; the
// verbose and debug messages of FFmpeg are dropped before being formatted.
void ffmpegLogCallback(void* avClass, int level, const char* format, va_list args) {
    if (level > AV_LOG_INFO) {
        return;
    }
    thread_local int printPrefix = 1;
    thread_local std::string pendingLine;
    std::array<char, 1024> line{};
    av_log_format_line2(avClass, level, format, args, line.data(), static_cast<int>(line.size()), &printPrefix);
    pendingLine += line.data();
    // FFmpeg may write a line in several calls: only complete lines are logged, so that the lines of parallel encoders do not interleave.
    for (size_t end = pendingLine.find('\n'); end != std::string::npos; end = pendingLine.find('\n')) {
        const std::string message = pendingLine.substr(0, end + 1);
        pendingLine.erase(0, end + 1);
        if (level <= AV_LOG_ERROR) {
            ffmpegThreadLog() += message;
            uvgutils::Logger::log<uvgutils::LogLevel::ERROR>("FFMPEG", message);
        } else if (level == AV_LOG_WARNING) {
            uvgutils::Logger::log<uvgutils::LogLevel::WARNING>("FFMPEG", message);
        } else {
            uvgutils::Logger::log<uvgutils::LogLevel::DEBUG>("FFMPEG", message);
        }
    }
}

// The command line of a map video, "-key value" pairs in the syntax of the ffmpeg tool. The video stream specifier of a key is dropped:
// "-b:v 2M" sets the option "b". Quoted values are not supported: the values of the FFmpeg encoders do not need spaces
// ("-x265-params qp=22:aq-mode=0").
std::vector<std::pair<std::string, std::string>> parseCommandLine(const std::string& commandLine, const std::string& parameterName) {
    std::istringstream stream(commandLine);
    const std::vector<std::string> tokens{std::istream_iterator<std::string>(stream), std::istream_iterator<std::string>()};
    std::vector<std::pair<std::string, std::string>> options;
    for (size_t i = 0; i < tokens.size(); i += 2) {
        const std::string& key = tokens[i];
        if (key.size() < 2 || key[0] != '-') {
            throw std::invalid_argument("The parameter '" + parameterName + "' holds '" + key +
                                        "' where an option is expected. Its syntax is the one of the ffmpeg tool, a list of '-option value' "
                                        "pairs, for example '-c:v libx265 -crf 22'.");
        }
        if (i + 1 == tokens.size()) {
            throw std::invalid_argument("The option '" + key + "' of the parameter '" + parameterName + "' has no value.");
        }
        std::string name = key.substr(1);
        if (name.size() > 2 && name.compare(name.size() - 2, 2, ":v") == 0) {
            name.resize(name.size() - 2);
        }
        options.emplace_back(name, tokens[i + 1]);
    }
    return options;
}

void sendFrame(AVCodecContext* context, const AVFrame* frame, const std::string& encoderName) {
    const int ret = avcodec_send_frame(context, frame);
    if (ret < 0) {
        throw std::runtime_error(encoderName + ": avcodec_send_frame failed: " + errorString(ret) + "." + ffmpegErrors());
    }
}

// Appends the packets ready at the encoder output to the bitstream (Annex B byte stream, as Kvazaar writes it).
void receivePackets(AVCodecContext* context, AVPacket* packet, std::vector<uint8_t>& bitstream, const std::string& encoderName) {
    while (true) {
        const int ret = avcodec_receive_packet(context, packet);
        if (ret == AVERROR(EAGAIN) || ret == AVERROR_EOF) {
            return;
        }
        if (ret < 0) {
            throw std::runtime_error(encoderName + ": avcodec_receive_packet failed: " + errorString(ret) + "." + ffmpegErrors());
        }
        bitstream.insert(bitstream.end(), packet->data, packet->data + packet->size);
        av_packet_unref(packet);
    }
}

// Opens the encoder of a video of nbPictures pictures. An encoder is opened for each GOF, as Kvazaar is.
CodecContext openEncoder(const AVCodec* codec, const std::vector<std::pair<std::string, std::string>>& options, const MapVideo& video,
                         const std::string& encoderName, const size_t width, const size_t height, const size_t nbPictures) {
    CodecContext context(avcodec_alloc_context3(codec));
    if (!context) {
        throw std::runtime_error(encoderName + ": failed to allocate the codec context.");
    }
    context->width = static_cast<int>(width);
    context->height = static_cast<int>(height);
    context->pix_fmt = AV_PIX_FMT_YUV420P;
    // A V-PCC video has no frame rate of its own. The time base matters only to the rate control of a bitrate target (-b:v), which
    // then counts 25 pictures per second, i.e. 12.5 point cloud frames per second in double layer.
    context->time_base = {1, 25};
    context->framerate = {25, 1};
    context->thread_count = static_cast<int>(video.nbThreads);

    // The GOP structure of the encoding mode, as the Kvazaar encoder sets it. AI: every picture intra, except the far layer picture of
    // a frame in double layer, predicted from its near layer picture. RA: the B-frames of the encoder. LD, and the occupancy video in RA:
    // each picture predicted from previous pictures only.
    if (video.mode == "AI") {
        context->gop_size = static_cast<int>(video.picturesPerFrame);
        context->max_b_frames = 0;
    } else if (video.mode == "RA" || video.mode == "LD") {
        context->gop_size = static_cast<int>(p_->intraFramePeriod != 0 ? p_->intraFramePeriod : nbPictures);
        if (video.mode == "LD" || video.lowDelayInRA) {
            context->max_b_frames = 0;
        }
    } else {
        throw std::runtime_error(encoderName + ": unknown encoding mode '" + video.mode + "'. Only AI, RA and LD are available.");
    }

    AVDictionary* dictionary = nullptr;
    for (const auto& [key, value] : options) {
        av_dict_set(&dictionary, key.c_str(), value.c_str(), 0);
    }
    const int ret = avcodec_open2(context.get(), codec, &dictionary);
    // avcodec_open2 leaves in the dictionary the options that neither libavcodec nor the encoder knows.
    std::string unknownOptions;
    for (const AVDictionaryEntry* entry = av_dict_get(dictionary, "", nullptr, AV_DICT_IGNORE_SUFFIX); entry != nullptr;
         entry = av_dict_get(dictionary, "", entry, AV_DICT_IGNORE_SUFFIX)) {
        unknownOptions += std::string(unknownOptions.empty() ? "" : ", ") + "'-" + entry->key + "'";
    }
    av_dict_free(&dictionary);
    if (ret < 0) {
        throw std::invalid_argument(encoderName + ": the encoder does not open with the options of the parameter '" + video.name +
                                    "FFmpeg': " + errorString(ret) + "." + ffmpegErrors());
    }
    if (!unknownOptions.empty()) {
        throw std::invalid_argument(encoderName + ": the encoder does not know these options of the parameter '" + video.name +
                                    "FFmpeg': " + unknownOptions + ".");
    }
    return context;
}

}  // anonymous namespace

void EncoderFFmpeg::initializeLogCallback() { av_log_set_callback(ffmpegLogCallback); }

EncoderFFmpeg::EncoderFFmpeg(const ENCODER_TYPE& encoderType, const std::string& commandLine) : Abstract2DMapEncoder(encoderType) {
    const std::string parameterName = video_.name + "FFmpeg";
    std::string codecName;
    for (const auto& [key, value] : parseCommandLine(commandLine, parameterName)) {
        if (key == "c" || key == "codec" || key == "vcodec") {
            if (!codecName.empty()) {
                throw std::invalid_argument("The parameter '" + parameterName + "' selects the encoder twice: '" + codecName + "' and '" +
                                            value + "'.");
            }
            codecName = value;
        } else if (key == "g" || key == "bf" || key == "threads" || key == "pix_fmt" || key == "s") {
            throw std::invalid_argument(
                "The option '-" + key + "' of the parameter '" + parameterName +
                "' is set by uvgVPCCenc: the GOP structure follows the encoding mode (AI, RA or LD) and intraFramePeriod, the number of "
                "threads follows " + video_.name + "EncodingNbThread, and the picture size and format are those of the " + video_.name +
                " maps (8-bit YUV 4:2:0).");
        } else {
            options_.emplace_back(key, value);
        }
    }
    if (codecName.empty()) {
        throw std::invalid_argument("The parameter '" + parameterName + "' does not select an encoder: add '-c:v <encoder>', for example "
                                    "'-c:v libx265'. 'ffmpeg -encoders' lists the encoders of the installed FFmpeg.");
    }
    codec_ = avcodec_find_encoder_by_name(codecName.c_str());
    if (codec_ == nullptr) {
        throw std::invalid_argument("The encoder '" + codecName + "' of the parameter '" + parameterName +
                                    "' is not in the installed FFmpeg. 'ffmpeg -encoders' lists its encoders.");
    }
    if (codec_->type != AVMEDIA_TYPE_VIDEO) {
        throw std::invalid_argument("The encoder '" + codecName + "' of the parameter '" + parameterName + "' is not a video encoder.");
    }
    if (codec_->id != AV_CODEC_ID_HEVC && codec_->id != AV_CODEC_ID_H264) {
        throw std::invalid_argument("The encoder '" + codecName + "' of the parameter '" + parameterName +
                                    "' codes neither HEVC nor AVC, the codecs of the V-PCC codec groups uvgVPCCenc signals.");
    }
    encoderName_ = "FFmpeg " + video_.name + " map encoder (" + codecName + ")";
    if (codec_->id == AV_CODEC_ID_H264) {
        uvgutils::Logger::log<uvgutils::LogLevel::WARNING>(
            "MAP ENCODING", "The " + video_.name + " video is coded in AVC. uvgVPCCdec decodes only HEVC videos, and the TMC2 decoder "
                            "decodes AVC videos only when it is built with the JM video codec.\n");
    }

    // Probe: an unknown option, or an invalid value, makes the encoder fail to open.
    ffmpegThreadLog().clear();
    openEncoder(codec_, options_, video_, encoderName_, PROBE_SIZE, PROBE_SIZE, 1);
}

uint8_t EncoderFFmpeg::codecGroupIdc() const {
    return codec_->id == AV_CODEC_ID_H264 ? CODEC_GROUP_AVC_PROGRESSIVE_HIGH : CODEC_GROUP_HEVC_MAIN10;
}

void EncoderFFmpeg::encodeGOFMaps(const std::shared_ptr<uvgvpcc_enc::GOF>& gof) {
    if (video_.bitDepth != 8) {
        throw std::logic_error(encoderName_ + ": the bit depth " + std::to_string(video_.bitDepth) +
                               ": the FFmpeg videos are coded at 8 bits (adaptToFFmpegEncoders).");
    }
    const size_t width = videoWidth();
    const size_t height = videoHeight(gof);
    const std::vector<std::reference_wrapper<std::vector<uint8_t>>> mapList = gofMaps(gof);

    ffmpegThreadLog().clear();
    const CodecContext context = openEncoder(codec_, options_, video_, encoderName_, width, height, mapList.size());
    const Frame frame(av_frame_alloc());
    const Packet packet(av_packet_alloc());
    if (!frame || !packet) {
        throw std::runtime_error(encoderName_ + ": failed to allocate a frame or a packet.");
    }
    frame->format = AV_PIX_FMT_YUV420P;
    frame->width = static_cast<int>(width);
    frame->height = static_cast<int>(height);
    frame->linesize[0] = static_cast<int>(width);
    frame->linesize[1] = frame->linesize[2] = static_cast<int>(width / 2);

    std::vector<uint8_t>& bitstream = gofBitstream(gof);
    const size_t lumaSize = width * height;
    for (size_t i = 0; i < mapList.size(); ++i) {
        // All maps are already converted to YUV420. The frame is not reference counted: libavcodec copies the map in avcodec_send_frame.
        uint8_t* map = mapList[i].get().data();
        frame->data[0] = map;
        frame->data[1] = map + lumaSize;
        frame->data[2] = map + lumaSize + lumaSize / 4;
        frame->pts = static_cast<int64_t>(i);
        sendFrame(context.get(), frame.get(), encoderName_);
        receivePackets(context.get(), packet.get(), bitstream, encoderName_);
    }
    sendFrame(context.get(), nullptr, encoderName_);  // Flush
    receivePackets(context.get(), packet.get(), bitstream, encoderName_);

    exportGofBitstream(gof);
}
