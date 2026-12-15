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

#include <algorithm>
#include <array>
#include <atomic>
#include <cassert>
#include <chrono>
#include <csignal>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iostream>
#include <iterator>
#include <memory>
#include <regex>
#include <semaphore>
#include <span>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "cli.hpp"
#include "uvgformat/uvgFrame.hpp"
#include "uvgformat/uvgformat.hpp"
#include "uvgutils/log.hpp"
#include "uvgutils/utils.hpp"
#include "uvgvpccenc/uvgvpccenc.hpp"
#include "uvgvpccgsenc/uvgvpccgsenc.hpp"

#ifdef ENABLE_V3CRTP
#include <uvgv3crtp/v3c_api.h>
#include <uvgv3crtp/version.h>

#include <uvgrtp/util.hh>
#endif

namespace {

// Semaphores for synchronization.
std::binary_semaphore available_input_slot{0};
std::binary_semaphore filled_input_slot{0};

enum class Retval : std::uint8_t { Running, Failure, Eof };

// Shared by the input thread and the main thread. 'frame_in' and 'retval' are handed over through a single slot: the input thread writes
// them between available_input_slot.acquire() and filled_input_slot.release(), the main thread reads them between filled_input_slot.acquire()
// and available_input_slot.release(). The semaphores order these accesses, so they need no atomic. Only 'stopRequested' is accessed
// concurrently.
struct input_handler_args {
    // Parameters passed from main thread to input thread.

    // NOLINTNEXTLINE(cppcoreguidelines-avoid-const-or-ref-data-members)
    const cli::opts_t& opts;

    // Picture and thread status passed from input thread to main thread.
    std::shared_ptr<uvgformat::uvgFrame> frame_in;
    std::atomic<bool> stopRequested;

    Retval retval;
    input_handler_args(const cli::opts_t& opts, std::shared_ptr<uvgformat::uvgFrame> frame, Retval retval)
        : opts(opts), frame_in(std::move(frame)), stopRequested(false), retval(retval) {}
};

const size_t MAX_PATH_SIZE = 4096;
const size_t FORCED_V3C_SIZE_PRECISION = 5;  // Should be enough to hold any V3C unit sizes

/// @brief This function is used to write a number (V3C unit size) to a field of size len.
/// @param value
/// @param dst
/// @param len
void create_bytes(uint64_t value, char* dst, size_t len) {
    const uint64_t mask = 0xFF;
    for (size_t i = 0; i < len; ++i) {
        *std::next(dst, static_cast<std::ptrdiff_t>(len - 1U - i)) = static_cast<char>((value >> (8 * i)) & mask);
        // dst[len - 1 - i] = static_cast<uint8_t>((value >> (8 * i)) & mask);
    }
}


/// @brief Application thread reading the input .ply files.
/// @param args
void inputReadThread(const std::shared_ptr<input_handler_args>& args) {
    const cli::opts_t& appParameters = args->opts;
    size_t frameId = 0;
    bool run = true;
    const size_t totalNbFrames = appParameters.nbFrames * appParameters.nbLoops;
    Retval returnValue = Retval::Running;

    // For input frame limiter
    std::chrono::steady_clock::time_point lastFrameTimeStamp{};

    // Producer thread that reads input frames.
    while (run) {
        if (args->stopRequested.load()) {
            break;
        }

        // Signal that all input frames has been load
        if (appParameters.nbLoops != 0 && frameId == totalNbFrames) {
            available_input_slot.acquire();
            if (args->stopRequested.load()) {
                break;
            }
            args->frame_in = nullptr;
            args->retval = Retval::Eof;
            filled_input_slot.release();
            break;
        }

        // Produce an item
        std::vector<char> pointCloudPath(MAX_PATH_SIZE);
        const int nbBytes =
            // NOLINTNEXTLINE(cppcoreguidelines-pro-type-vararg,hicpp-vararg)
            snprintf(pointCloudPath.data(), MAX_PATH_SIZE, appParameters.inputPath.c_str(),
                     appParameters.startFrame + (frameId % appParameters.nbFrames));
        if (nbBytes < 0) {
            uvgutils::Logger::log<uvgutils::LogLevel::FATAL>("APPLICATION",
                                                             "Error occurred while formatting string storing the point cloud path.\n");
            returnValue = Retval::Failure;
            break;
        }
        std::shared_ptr<uvgformat::uvgFrame> frame;
        try {
            frame = uvgformat::API::loadPly(std::string(pointCloudPath.data(), static_cast<size_t>(nbBytes)),
    appParameters.startFrame + (frameId % appParameters.nbFrames));

        } catch (const std::runtime_error& e) {
            uvgutils::Logger::log<uvgutils::LogLevel::FATAL>(
                "APPLICATION", "Could not load an input frame: " + std::string(e.what()) + "\n");
            returnValue = Retval::Failure;
        }

        if (appParameters.inputFramePerSecondLimiter != 0) {
            const auto targetDelay = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                std::chrono::duration<double>(1.0 / static_cast<double>(appParameters.inputFramePerSecondLimiter)));
            const auto currentFrameStamp = std::chrono::steady_clock::now();
            const auto delay = currentFrameStamp - lastFrameTimeStamp;
            if (delay < targetDelay) {
                std::this_thread::sleep_for(targetDelay - delay);
                lastFrameTimeStamp = currentFrameStamp + (targetDelay - delay);
            } else {
                lastFrameTimeStamp = currentFrameStamp;
            }
        }

        // Signal that an item has been produced
        available_input_slot.acquire();
        if (args->stopRequested.load()) {
            break;
        }
        args->frame_in = frame;
        if (returnValue == Retval::Failure) {
            args->retval = Retval::Failure;
            run = false;
        } else {
            assert(returnValue == Retval::Running && args->retval == Retval::Running);
        }
        filled_input_slot.release();

        frameId++;
    }
}

/// @brief Application thread writing the final output bitstream.
/// @param batches
/// @param file Output file, opened by the caller before the encoding starts
template <typename StreamT>
void file_writer(StreamT* output, std::ofstream file) {
    size_t v3c_size_precision = FORCED_V3C_SIZE_PRECISION;
    if constexpr (requires { output->v3c_unit_size_precision_bytes; }) {
        if (output->v3c_unit_size_precision_bytes != 0) {
            v3c_size_precision = output->v3c_unit_size_precision_bytes;
        }
    }
    const char v3c_sample_stream_header = static_cast<char>((v3c_size_precision - 1U) << 5U);
    file.write(&v3c_sample_stream_header, 1);

    while (true) {
        output->available_chunks.acquire();
        std::unique_lock lock(output->io_mutex);

        if constexpr (requires { output->v3c_unit_batches; }) {
            const auto& batch = output->v3c_unit_batches.front();
            if (batch.v3c_units.empty()) {
                uvgutils::Logger::log<uvgutils::LogLevel::TRACE>("APPLICATION", "All batches written to file.\n");
                file.close();
                break;
            }

            for (const auto& unit : batch.v3c_units) {
                std::array<char, FORCED_V3C_SIZE_PRECISION> size_field{};
                create_bytes(unit.len, size_field.data(), FORCED_V3C_SIZE_PRECISION);
                file.write(size_field.data(), static_cast<std::streamsize>(FORCED_V3C_SIZE_PRECISION));

                // NOLINTNEXTLINE(concurrency-mt-unsafe)
                file.write(unit.data.get(), static_cast<std::streamsize>(unit.len));
            }

            uvgutils::Logger::log<uvgutils::LogLevel::TRACE>(
                "APPLICATION", "Wrote V3C batch to file, units " + std::to_string(batch.v3c_units.size()) + ".\n");

            output->v3c_unit_batches.pop();
        } else {
            const auto& chunk = output->v3c_chunks.front();
            if (chunk.data == nullptr && chunk.len == 0) {
                uvgutils::Logger::log<uvgutils::LogLevel::TRACE>("APPLICATION", "All chunks written to file.\n");
                file.close();
                break;
            }

            if (!chunk.v3c_unit_sizes.empty()) {
                size_t offset = 0;
                for (const size_t unit_size : chunk.v3c_unit_sizes) {
                    std::vector<char> size_field(v3c_size_precision);
                    create_bytes(unit_size, size_field.data(), v3c_size_precision);
                    file.write(size_field.data(), static_cast<std::streamsize>(v3c_size_precision));

                    // NOLINTNEXTLINE(concurrency-mt-unsafe)
                    file.write(chunk.data.get() + static_cast<std::ptrdiff_t>(offset), static_cast<std::streamsize>(unit_size));
                    offset += unit_size;
                }
            } else {
                // Fallback for chunk producers that already serialize their own unit boundaries.
                file.write(chunk.data.get(), static_cast<std::streamsize>(chunk.len));
            }

            uvgutils::Logger::log<uvgutils::LogLevel::TRACE>(
                "APPLICATION", "Wrote V3C chunk to file, bytes " + std::to_string(chunk.len) + ".\n");

            output->v3c_chunks.pop();
        }
    }
}

/// @brief Application thread for sending output over RTP.
/// @param batches
/// @param dst_address
/// @param dst_port
/// @param sdp_output_dir
// NOLINTNEXTLINE(misc-unused-parameters)
void v3c_sender(uvgv3cbitstream::v3c_unit_stream* batches, const std::string& dst_address, const std::vector<uint16_t>& dst_port,
                const std::string& sdp_output_dir) {
#ifdef ENABLE_V3CRTP

    // ******** Print library version info **********
    uvgutils::Logger::log<uvgutils::LogLevel::TRACE>("V3CRTP", "Using uvgV3CRTP lib version " + uvgV3CRTP::get_version() + "\n");

    // ******** Create sender state object to manage sending ***********
    //
    // If only one port is given, use it for all V3C unit types. Otherwise, use the given ports in order VPS, AD, OVD, GVD, AVD
    uint16_t ports[uvgV3CRTP::NUM_V3C_UNIT_TYPES] = {};

    // Use lambda to pick correct constructor to get correct scope for state object
    uvgV3CRTP::V3C_State<uvgV3CRTP::V3C_Sender> state = ([&]() {
        if (dst_port.size() == 1) {
            // Set ports to the same value
            std::fill(std::begin(ports), std::end(ports), dst_port.front());
            return uvgV3CRTP::V3C_State<uvgV3CRTP::V3C_Sender>(
                uvgV3CRTP::INIT_FLAGS::AD | uvgV3CRTP::INIT_FLAGS::OVD | uvgV3CRTP::INIT_FLAGS::GVD | uvgV3CRTP::INIT_FLAGS::AVD |
                    (sdp_output_dir.empty() ? uvgV3CRTP::INIT_FLAGS::VPS : uvgV3CRTP::INIT_FLAGS::NUL),  // Only send VPS if no SDP is created
                dst_address.c_str(), dst_port.front()                                                    // Receiver address and port
            );
        } else {
            if (sdp_output_dir.empty())
                std::copy(dst_port.begin(), dst_port.end(), ports);  // Use all given ports
            else
                std::copy(dst_port.begin(), dst_port.end(), std::next(ports));  // Leave first port as 0 if SDP is created

            return uvgV3CRTP::V3C_State<uvgV3CRTP::V3C_Sender>(
                uvgV3CRTP::INIT_FLAGS::AD | uvgV3CRTP::INIT_FLAGS::OVD | uvgV3CRTP::INIT_FLAGS::GVD | uvgV3CRTP::INIT_FLAGS::AVD |
                    (sdp_output_dir.empty() ? uvgV3CRTP::INIT_FLAGS::VPS : uvgV3CRTP::INIT_FLAGS::NUL),  // Only send VPS if no SDP is created
                dst_address.c_str(), ports                                                               // Receiver address and ports
            );
        }
    })();

    //
    // *****************************************************************

    // ******** Start sending sample stream **********
    //
    auto last_sleep_time = std::chrono::high_resolution_clock::now();
    bool re_init = true;  // If sample stream is cleared, need to re-init the state
    bool write_sdp = !sdp_output_dir.empty();

    while (state.get_error_flag() == uvgV3CRTP::ERROR_TYPE::OK) {
        if (re_init) {
            state.init_sample_stream(FORCED_V3C_SIZE_PRECISION);  // Use the forced precision for now
            if (state.get_error_flag() != uvgV3CRTP::ERROR_TYPE::OK) {
                throw std::runtime_error(std::string("V3C Sender : Error initializing state (message: ") + state.get_error_msg() + ")");
            }
            re_init = false;
        }

        // Get batches and add them to state for sending
        batches->available_chunks.acquire();
        batches->io_mutex.lock();

        const uvgv3cbitstream::v3c_unit_batch& batch = batches->v3c_unit_batches.front();
        if (batch.v3c_units.empty()) {
            uvgutils::Logger::log<uvgutils::LogLevel::TRACE>("V3CRTP", "All batches sent.\n");
            batches->io_mutex.unlock();

            break;
        }

        // Add new data to state
        size_t len = 0;
        for (const auto& unit : batch.v3c_units) {
            // Add the V3C unit to existing sample stream
            // NOLINTNEXTLINE(concurrency-mt-unsafe)
            state.append_to_sample_stream(unit.data.get(), unit.len);
            len += unit.len;
        }

        batches->v3c_unit_batches.pop();
        batches->io_mutex.unlock();

        // Write SDP files if needed
        if (write_sdp) {
            // Define template SDP message and map V3C unit types to SDP media types
            static constexpr const char* video_codec = "H265";
            static constexpr RTP_FORMAT video_format = RTP_FORMAT_H265;
            static const std::array<std::tuple<uvgV3CRTP::V3C_UNIT_TYPE, std::string, std::string, RTP_FORMAT, std::string>, 4> v3c_to_sdp{
                {{uvgV3CRTP::V3C_AD, "AD", "application", RTP_FORMAT_ATLAS, "v3c"},
                 {uvgV3CRTP::V3C_OVD, "OVD", "video", video_format, video_codec},
                 {uvgV3CRTP::V3C_GVD, "GVD", "video", video_format, video_codec},
                 {uvgV3CRTP::V3C_AVD, "AVD", "video", video_format, video_codec}}};
            static constexpr const char* sdp_template =
                "m={1} {2} RTP/AVP {3}\n"
                "a=rtpmap:{3} {4}/{5}\n"
                "a=v3cfmtp:sprop-v3c-unit-header={6};sprop-v3c-parameter-set={7}\n ";

            if (!std::filesystem::is_directory(sdp_output_dir)) {
                uvgutils::Logger::log<uvgutils::LogLevel::WARNING>(
                    "V3CRTP", "SDP output directory " + sdp_output_dir + " does not exist, trying to create it.\n");
                try {
                    std::filesystem::create_directories(sdp_output_dir);
                } catch (const std::exception& e) {
                    throw std::runtime_error("V3C Sender : Could not create the directory " + sdp_output_dir +
                                             " for SDP output (message: " + std::string(e.what()) + ")");
                }
            }

            // Get V3C parameter set from current gof
            auto vps = std::unique_ptr<char, decltype(&free)>(
                state.get_cur_gof_unit_info_string(uvgV3CRTP::V3C_VPS, uvgV3CRTP::INFO_FMT::NONE, uvgV3CRTP::INFO_FMT::NONE,
                                                   uvgV3CRTP::INFO_FMT::NONE, uvgV3CRTP::INFO_FMT::BASE64),
                &free);

            // Write separate SDP for each unit type
            for (const auto& [type, type_str, media_name, format, codec] : v3c_to_sdp) {
                if (!state.cur_gof_has_unit(type)) continue;  // No such unit in the stream

                const std::string sdp_file = sdp_output_dir + "/V3C_" + type_str + ".sdp";

                // Use current gof to get parameters for SDP
                size_t header_len = 0;
                auto unit_header = std::unique_ptr<char, decltype(&free)>(
                    state.get_cur_gof_unit_info_string(type, uvgV3CRTP::INFO_FMT::NONE, uvgV3CRTP::INFO_FMT::BASE64,
                                                       uvgV3CRTP::INFO_FMT::NONE, uvgV3CRTP::INFO_FMT::NONE, &header_len),
                    &free);

                if (state.get_error_flag() != uvgV3CRTP::ERROR_TYPE::OK) {
                    throw std::runtime_error(std::string("V3C Sender : Error creating SDP file (message: ") + state.get_error_msg() + ")");
                }

                const auto sdp = "m=" + media_name + " " + std::to_string(ports[type]) + " RTP/AVP " + std::to_string(format) +
                                 "\n"
                                 "a=rtpmap:" +
                                 std::to_string(format) + " " + codec + "/" + std::to_string(uvgV3CRTP::RTP_CLOCK_RATE) +
                                 "\n"
                                 "a=v3cfmtp:sprop-v3c-unit-header=" +
                                 std::string(unit_header.get(), header_len - 2) + ";\n  sprop-v3c-parameter-set=" + vps.get();

                // Write the SDP to file
                std::ofstream sdp_stream(sdp_file);
                if (!sdp_stream.is_open()) {
                    throw std::runtime_error("V3C Sender : Could not open SDP file " + sdp_file + " for writing.");
                }
                sdp_stream << sdp;

                uvgutils::Logger::log<uvgutils::LogLevel::TRACE>("V3CRTP", "Wrote SDP file to " + sdp_file + ".\n");
            }

            write_sdp = false;  // Only write once
        }

        // Send newly added data
        while (state.get_error_flag() == uvgV3CRTP::ERROR_TYPE::OK) {
            // Send gof if full
            if (state.cur_gof_is_full()) {
                uvgV3CRTP::send_gof(&state);
                state.next_gof();

                uvgutils::Logger::log<uvgutils::LogLevel::TRACE>("V3CRTP", "Sent one gof " + std::to_string(len) + " bytes.\n");
            } else {
                // TODO: track which unit has been sent if sending partially filled gof
                //    for (uint8_t id = 0; id < uvgV3CRTP::NUM_V3C_UNIT_TYPES; id++) {
                //    if (!state.cur_gof_has_unit(uvgV3CRTP::V3C_UNIT_TYPE(id))) continue;

                //    // TODO: send side-channel info

                //    uvgV3CRTP::send_unit(&state, uvgV3CRTP::V3C_UNIT_TYPE(id));
                //}
                // state.next_gof();
                break;
            }
            // Get difference from last sleep and sleep if needed
            const auto elapsed_time = std::chrono::high_resolution_clock::now() - last_sleep_time;
            last_sleep_time = std::chrono::high_resolution_clock::now();  // Update last send time
            uvgutils::Logger::log<uvgutils::LogLevel::TRACE>(
                "V3CRTP", "Delay since last sending iteration: " +
                              std::to_string(std::chrono::duration_cast<std::chrono::milliseconds>(elapsed_time).count()) + "ms.\n");
        }

        uvgutils::Logger::log<uvgutils::LogLevel::TRACE>("V3CRTP", "Processed V3C batch of size " + std::to_string(len) + " bytes.\n");

        // Check if we should clear the sample stream
        if (state.num_gofs() >= uvgV3CRTP::RECEIVE_BUFFER_SIZE) {
            // Write bitstream info before clearing
            size_t len = 0;
            auto info = std::unique_ptr<char, decltype(&free)>(state.get_bitstream_info_string(uvgV3CRTP::INFO_FMT::LOGGING, &len), &free);
            uvgutils::Logger::log<uvgutils::LogLevel::TRACE>("V3CRTP", "Bitstream info string: \n" + std::string(info.get(), len) + "\n");
            uvgutils::Logger::log<uvgutils::LogLevel::TRACE>(
                "V3CRTP", "Cleared sample stream after sending " + std::to_string(state.num_gofs()) + " gofs.\n");
            if (state.get_error_flag() != uvgV3CRTP::ERROR_TYPE::EOS) {
                uvgutils::Logger::log<uvgutils::LogLevel::WARNING>("V3CRTP",
                                                                   "Clearing sample stream before EOS, some data may not have been sent.\n");
            }
            state.clear_sample_stream();
            re_init = true;                       // Need to re-init the state
            write_sdp = !sdp_output_dir.empty();  // Write new SDP if needed
        }

        if (state.get_error_flag() == uvgV3CRTP::ERROR_TYPE::EOS) {
            state.reset_error_flag();  // More chunks are added later so reset EOS
        }
    }

    // ******** Print info about sample stream **********
    //
    // Print state and bitstream info
    // state.print_state(false);

    // std::cout << "Bitstream info: " << std::endl;
    // state.print_bitstream_info();

    size_t len = 0;
    auto info = std::unique_ptr<char, decltype(&free)>(state.get_bitstream_info_string(uvgV3CRTP::INFO_FMT::LOGGING, &len), &free);
    uvgutils::Logger::log<uvgutils::LogLevel::TRACE>("V3CRTP", "Bitstream info string: \n" + std::string(info.get(), len) + "\n");
    //
    //  **************************************

    if (state.get_error_flag() != uvgV3CRTP::ERROR_TYPE::OK && state.get_error_flag() != uvgV3CRTP::ERROR_TYPE::EOS) {
        uvgutils::Logger::log<uvgutils::LogLevel::FATAL>(
            "V3CRTP", std::string("V3C Sender : Sending error (message: ") + state.get_error_msg() + ")\n");
    }
#else
    throw std::runtime_error("V3C RTP not enabled, re-run cmake with '-DENABLE_V3CRTP=ON'.");
#endif
}

/// @brief Parse a comma-separated "key=value" string and call setter for each pair.
/// @param parametersCommand  Comma-separated list of "key=value" pairs.
/// @param setter             Called with (name, value) for each pair.
void setParameters(const std::string& parametersCommand, const std::function<void(const std::string&, const std::string&)>& setter) {
    std::string segment;
    std::stringstream ss(parametersCommand);
    while (std::getline(ss, segment, ',')) {
        if (segment.empty()) {
            continue;
        }
        std::smatch match;
        if (std::regex_match(segment, match, std::regex(R"((\w+)=([^,]*))"))) {
            setter(match[1], match[2]);
        } else {
            throw std::runtime_error(
                "Invalid format detected here: '" + segment +
                "'. Here is the expected format: 'parameterName=parameterValue'.\nThe full parameters command: " + parametersCommand + "\n");
        }
    }
}

/// @brief Common encoding loop shared by both V-PCC and GS encoder paths.
///
/// Drives the frame semaphore, calls encodeFrame for each input frame, then
/// signals end-of-stream to the output stream once the queue is drained.
/// @tparam StreamT  v3c_unit_stream type (uvgvpcc_enc or uvgvpccgs_enc variant)
/// @param output         The output stream written to by the encoder.
/// @param in_args        Shared state with the input reader thread.
/// @param inputTh        Input reader thread (joined on failure).
/// @param encoderName    Display name used in error messages.
/// @param encodeFrame    Encoder-specific frame submission callback.
/// @param emptyQueue     Encoder-specific drain callback.
/// @return EXIT_SUCCESS or EXIT_FAILURE.
template <typename StreamT>
int runFrameLoop(StreamT& output,
                 const std::shared_ptr<input_handler_args>& in_args,
                 std::thread& inputTh,
                 const std::string& encoderName,
                 const std::function<void(std::shared_ptr<uvgformat::uvgFrame>)>& encodeFrame,
                 const std::function<void()>& emptyQueue,
                 const std::function<void()>& stopEncoder) {
    size_t frameRead = 0;
    std::shared_ptr<uvgformat::uvgFrame> currFrame;
    bool outputClosed = false;
    auto signalOutputEnd = [&]() {
        if (outputClosed) {
            return;
        }
        const std::lock_guard lock(output.io_mutex);
        if constexpr (requires { output.v3c_unit_batches; }) {
            output.v3c_unit_batches.emplace();  // Push empty batch to signal end of data
        } else {
            output.v3c_chunks.emplace();
        }
        outputClosed = true;
        output.available_chunks.release();
    };
    // The output writer threads are joined by the caller once the end of data is signaled.
    auto stopAndJoinInput = [&]() {
        // The encoder jobs still in flight write into 'output': they must end before it is destroyed.
        stopEncoder();
        in_args->stopRequested = true;
        while (available_input_slot.try_acquire()) {
        }
        available_input_slot.release();

        signalOutputEnd();

        if (inputTh.joinable()) inputTh.join();
    };

    for (;;) {
        filled_input_slot.acquire();
        currFrame = in_args->frame_in;
        in_args->frame_in = nullptr;
        if (in_args->retval == Retval::Eof) {
            break;
        }
        if (in_args->retval == Retval::Failure) {
            stopAndJoinInput();
            return EXIT_FAILURE;
        }
        available_input_slot.release();

        try {
            encodeFrame(currFrame);
        } catch (const std::exception& e) {
            // Only one try and catch block. All exceptions thrown by the library are catched here.
            uvgutils::Logger::log<uvgutils::LogLevel::FATAL>(
                "APPLICATION", "Caught exception using " + encoderName + ": " + std::string(e.what()) + "\n");
            stopAndJoinInput();
            return EXIT_FAILURE;
        }
        frameRead++;
    }

    // After all frames are encoded, an empty batch is pushed to output. It signals end of data to consumer threads.
    try {
        emptyQueue();
    } catch (const std::exception& e) {
        uvgutils::Logger::log<uvgutils::LogLevel::FATAL>("APPLICATION",
                                                         "Caught exception using " + encoderName + ": " + std::string(e.what()) + "\n");
        stopAndJoinInput();
        return EXIT_FAILURE;
    }
    stopEncoder();
    signalOutputEnd();

    uvgutils::Logger::log<uvgutils::LogLevel::INFO>("APPLICATION",
                                                    "Encoded " + std::to_string(frameRead) + " frames.\n");
    return EXIT_SUCCESS;
}

}  // anonymous namespace

/// @brief This example application offers a simple approach to working with the uvgVPCCenc library and highlights the essential setup steps
/// required for its use.
/// @param argc
/// @param argv Application command line
/// @return
int main(const int argc, const char* const argv[]) {
    uvgutils::Logger::log<uvgutils::LogLevel::INFO>("APPLICATION", "uvgVPCCenc application starts.\n");

    // Parse application parameters //
    cli::opts_t appParameters;
    bool exitOnParse = false;
    try {
        exitOnParse = cli::opts_parse(appParameters, argc, std::span<const char* const>(argv, argc));
    } catch (const std::exception& e) {
        uvgutils::Logger::log<uvgutils::LogLevel::FATAL>("APPLICATION",
                                                         "An exception was caught during the parsing of the application parameters.\n");
        uvgutils::Logger::log<uvgutils::LogLevel::FATAL>("APPLICATION", e.what() + std::string("\n"));
        cli::print_usage();
        return EXIT_FAILURE;
    }
    if (exitOnParse) {
        // --version or --help //
        return EXIT_SUCCESS;
    }
    if (appParameters.nbLoops == 0) {
        uvgutils::Logger::log<uvgutils::LogLevel::WARNING>("APPLICATION",
                                                           "The loop count is 0: the input frames are encoded in an infinite loop.\n");
    }

    // Verify application configuration //
    if (!appParameters.outputPath.empty() && !appParameters.dstAddress.empty()) {
        uvgutils::Logger::log<uvgutils::LogLevel::FATAL>(
            "APPLICATION",
            "The application parameters 'outputPath' and 'dstAddress' are both non empty.\nIt seems you are trying to write the output V-PCC "
            "bistream in a file as well as sending it with uvgRTP. Currently, uvgVPCCenc does not support both feature at the same time.\n");
        return EXIT_FAILURE;
    }

    if (appParameters.nbFrames > 1 && appParameters.inputPath.find("%0") == std::string::npos) {
        uvgutils::Logger::log<uvgutils::LogLevel::FATAL>(
            "APPLICATION", "The inputPath path must contain '%04d' (or a similar pattern) when encoding multiple frames.\n");
        return EXIT_FAILURE;
    }

    // Format library init (common to both encoders). In GS mode, after the encoder: its preset decides the adaptive
    // quantization (importance scores) of the format library.
    const auto initializeFormat = [&]() {
        try {
            setParameters(appParameters.uvgformatParametersString, uvgformat::API::setParameter);
            uvgformat::API::setParameter("geoPrecisionInput", std::to_string(appParameters.inputGeoPrecision));
            uvgformat::API::setParameter("attrPrecisionInput", std::to_string(appParameters.inputAttrPrecision));
            uvgformat::API::setParameter("nbThreads", std::to_string(appParameters.threads));
            if (appParameters.gsc) {
                uvgformat::API::setParameter("adaptiveQuantization", uvgvpccgs_enc::API::adaptiveQuantization() ? "true" : "false");
            }
            uvgformat::API::initializeFormat();
        } catch (const std::exception& e) {
            uvgutils::Logger::log<uvgutils::LogLevel::FATAL>("LIBRARY", "An exception was caught when setting format parameters.\n");
            uvgutils::Logger::log<uvgutils::LogLevel::FATAL>("LIBRARY", std::string(e.what()) + "\n");
            return false;
        }
        return true;
    };
    if (!appParameters.gsc && !initializeFormat()) {
        return EXIT_FAILURE;
    }

    // Encoder init — branching only for the parts that genuinely differ
    try {
        if (appParameters.gsc) {
            setParameters(appParameters.uvgvpccgsencParametersString, uvgvpccgs_enc::API::setParameter);
            uvgvpccgs_enc::API::setParameter("geoPrecisionInput", std::to_string(appParameters.inputGeoPrecision));
            uvgvpccgs_enc::API::setParameter("attrPrecisionInput", std::to_string(appParameters.inputAttrPrecision));
            uvgvpccgs_enc::API::setParameter("nbThreadGSPart", std::to_string(appParameters.threads));
            uvgvpccgs_enc::API::setParameter("geometryEncodingNbThread", std::to_string(appParameters.threads));
            uvgvpccgs_enc::API::setParameter("attributeEncodingNbThread", std::to_string(appParameters.threads));
            uvgvpccgs_enc::API::initializeEncoder();
        } else {
            setParameters(appParameters.uvgvpccParametersString, uvgvpcc_enc::API::setParameter);
            uvgvpcc_enc::API::setParameter("geoBitDepthInput", std::to_string(appParameters.inputGeoPrecision));
            uvgvpcc_enc::API::setParameter("nbThreads", std::to_string(appParameters.threads));
            uvgvpcc_enc::API::initializeEncoder();
        }
    } catch (const std::exception& e) {
        uvgutils::Logger::log<uvgutils::LogLevel::FATAL>("LIBRARY", "An exception was caught during the initialization of the encoder.\n");
        uvgutils::Logger::log<uvgutils::LogLevel::FATAL>("LIBRARY", e.what() + std::string("\n"));
        cli::print_usage();
        return EXIT_FAILURE;
    }
    if (appParameters.gsc && !initializeFormat()) {
        return EXIT_FAILURE;
    }

    if (appParameters.dummyRun) {
        uvgutils::Logger::log<uvgutils::LogLevel::INFO>("APPLICATION", "Dummy run finished without errors.\n");
        return EXIT_SUCCESS;
    }

    // Input thread (common)
    const std::shared_ptr<input_handler_args> in_args = std::make_shared<input_handler_args>(appParameters, nullptr, Retval::Running);
    // The output file is opened before any thread starts: an output path that cannot be written is reported at once.
    std::ofstream outputFile;
    if (!appParameters.outputPath.empty()) {
        outputFile.open(appParameters.outputPath, std::ios::binary);
        if (!outputFile.is_open()) {
            uvgutils::Logger::log<uvgutils::LogLevel::FATAL>("APPLICATION", "Could not open the output file " + appParameters.outputPath + "\n");
            return EXIT_FAILURE;
        }
    }

    std::thread inputTh(&inputReadThread, in_args);
    available_input_slot.release();
    int ret = EXIT_SUCCESS;

    uvgv3cbitstream::v3c_unit_stream output;
    const std::string encoderName = appParameters.gsc ? "uvgvpccgs_enc" : "uvgvpcc_enc";
    const std::function<void(std::shared_ptr<uvgformat::uvgFrame>)> encodeFrame = [&](std::shared_ptr<uvgformat::uvgFrame> frame) {
        if (appParameters.gsc) {
            uvgvpccgs_enc::API::encodeFrame(frame, &output);
        } else {
            uvgvpcc_enc::API::encodeFrame(frame, &output);
        }
    };
    const std::function<void()> emptyQueue = [&]() {
        if (appParameters.gsc) {
            uvgvpccgs_enc::API::emptyFrameQueue();
        } else {
            uvgvpcc_enc::API::emptyFrameQueue();
        }
    };
    const std::function<void()> stopEncoder = [&]() {
        if (appParameters.gsc) {
            uvgvpccgs_enc::API::stopEncoder();
        } else {
            uvgvpcc_enc::API::stopEncoder();
        }
    };

    std::thread fw;
    std::thread rtp;
    if (!appParameters.outputPath.empty()) {
        fw = std::thread(file_writer<uvgv3cbitstream::v3c_unit_stream>, &output, std::move(outputFile));
    }
    if (!appParameters.gsc && !appParameters.dstAddress.empty()) {
        rtp = std::thread(v3c_sender, &output, appParameters.dstAddress, appParameters.dstPort, appParameters.sdpOutdir);
    }

    ret = runFrameLoop(output, in_args, inputTh, encoderName, encodeFrame, emptyQueue, stopEncoder);

    if (fw.joinable()) fw.join();
    if (rtp.joinable()) rtp.join();

    if (inputTh.joinable()) inputTh.join();
    return ret;
}
