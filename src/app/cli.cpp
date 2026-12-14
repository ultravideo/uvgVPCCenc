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

#include "cli.hpp"

// NOLINTBEGIN(misc-include-cleaner)
#include <charconv>
#include <cstddef>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <regex>
#include <span>
#include <sstream>
#include <stdexcept>
#include <string>
#include <system_error>

#include "extras/getopt.h"
#include "uvgutils/log.hpp"
#include "uvgvpccenc/version.hpp"

namespace cli {

namespace {

// NOLINTNEXTLINE(cert-err58-cpp,bugprone-throwing-static-initialization)
const std::string short_options = "i:g:a:l:n:o:s:t:b:d:h";
const std::array<struct option, 20> long_options{{{"input", required_argument, nullptr, 'i'},
                                                  {"output", required_argument, nullptr, 'o'},
                                                  {"frames", required_argument, nullptr, 'n'},
                                                  {"start-frame", required_argument, nullptr, 's'},
                                                  {"geo-precision", required_argument, nullptr, 'g'},
                                                  {"attr-precision", required_argument, nullptr, 'a'},
                                                  {"threads", required_argument, nullptr, 't'},
                                                  {"uvgvpcc", required_argument, nullptr, 0},
                                                  {"loop-input", required_argument, nullptr, 'l'},
                                                  {"dummy-run", required_argument, nullptr, 'd'},
                                                  {"help", no_argument, nullptr, 'h'},
                                                  {"version", no_argument, nullptr, 0},
                                                  {"dst-address", required_argument, nullptr, 0},
                                                  {"dst-port", required_argument, nullptr, 0},
                                                  {"sdp-outdir", required_argument, nullptr, 0},
                                                  {"input-fps-limiter", required_argument, nullptr, 0},
                                                  {"uvgformat", required_argument, nullptr, 0},
                                                  {"gsc", no_argument, nullptr, 0},
                                                  {"uvgvpccgsenc", required_argument, nullptr, 0},
                                                  {nullptr, 0, nullptr, 0}}};

/**
 * \brief Try to detect voxel size from file name automatically
 *
 * \param file_name    file name to get voxel size from
 * \return voxel_size on success, 0 on fail
 */
size_t select_voxel_size_auto(std::string& file_name) {
    const std::regex pattern("vox([0-9]+)");
    std::smatch match;
    size_t number = 0;
    if (std::regex_search(file_name, match, pattern)) {
        // The first match captures the entire pattern, so we need to access the second capture group (index 1)
        const std::string number_str = match[1].str();
        number = static_cast<size_t>(std::stoi(number_str));
    }
    return number;
}

/**
 * \brief Try to detect frame count from file name automatically
 *
 * \param file_name    file name to get frame count from
 * \return frame count on success, 0 on fail
 */
size_t select_frame_count_auto(std::string& file_name) {
    const std::regex pattern("([0-9]+)_%");
    std::smatch match;
    int number = 0;
    if (std::regex_search(file_name, match, pattern)) {
        // The first match captures the entire pattern, so we need to access the second capture group (index 1)
        const std::string number_str = match[1].str();
        number = std::stoi(number_str);
    }
    return number;
}

/**
 * \brief Try to detect start frame from file name automatically
 *
 * \param file_name    file name to get frame count from
 * \return start frame on success, 0 on fail
 */
size_t select_start_frame_auto(std::string& file_name) {
    const std::regex pattern("([0-9]+)_[0-9]+_%");
    std::smatch match;
    int number = 0;
    if (std::regex_search(file_name, match, pattern)) {
        // The first match captures the entire pattern, so we need to access the second capture group (index 1)
        const std::string number_str = match[1].str();
        number = std::stoi(number_str);
    }
    return number;
}
}  // anonymous namespace

size_t stringToInt(const std::string& s) {
    size_t value = 0;
    const char* const end = s.data() + s.size();
    const auto [ptr, ec] = std::from_chars(s.data(), end, value);
    if (ec == std::errc::result_out_of_range) {
        throw std::runtime_error("Input error: Value out of range: " + s);
    }
    if (ec != std::errc() || ptr != end) {
        throw std::runtime_error("Input error: Invalid argument, expected a non-negative integer but got: '" + s + "'");
    }
    return value;
}

size_t stringToInt(const char* c) {
    if (c == nullptr) {
        throw std::runtime_error("A null pointer was passed to stringToInt. This may indicate an invalid command-line option (for example, a long option written with a single dash such as '-frames' instead of '--frames').");
    }
    return stringToInt(std::string(c));
}

/// @brief Parse command line options
/// @return True if the execution should end (for exemple if the flag --help is used).
bool opts_parse(cli::opts_t& opts, const int& argc, const std::span<const char* const>& args) {
    for (optind = 0;;) {
        int long_options_index = -1;

        const int c =
            // NOLINTNEXTLINE(concurrency-mt-unsafe,cppcoreguidelines-pro-type-const-cast)
            getopt_long(argc, const_cast<char* const*>(args.data()), short_options.c_str(), long_options.data(), &long_options_index);
        if (c == -1) {
            break;
        }

        if (long_options_index < 0) {
            for (int i = 0; static_cast<bool>(long_options[i].name); i++) {
                if (long_options[i].val == c) {
                    long_options_index = i;
                    break;
                }
            }
        }
        if (long_options_index < 0) {
            // getopt_long has already printed which option is unknown or misses its argument.
            throw std::runtime_error("Input error: Unknown option or missing option argument.");
        }

        const std::string name = long_options[long_options_index].name;
        if (name == "input") {
            if (!opts.inputPath.empty()) {
                throw std::runtime_error("Input error: More than one input file given.");
            }
            opts.inputPath = optarg;
        } else if (name == "output") {
            if (!opts.outputPath.empty()) {
                throw std::runtime_error("Input error: More than one output file given.");
            }
            opts.outputPath = optarg;
        } else if (name == "geo-precision") {
            opts.inputGeoPrecision = stringToInt(optarg);
            if (opts.inputGeoPrecision == 0) {
                throw std::runtime_error("Input error: Geometry precision is set to zero");
            }
        } else if (name == "attr-precision") {
            opts.inputAttrPrecision = stringToInt(optarg);
            if (opts.inputAttrPrecision == 0) {
                throw std::runtime_error("Input error: Attribute precision is set to zero");
            }
        } else if (name == "frames") {
            opts.nbFrames = stringToInt(optarg);
            if (opts.nbFrames == 0) {
                throw std::runtime_error("Input error: Frame count is zero");
            }
        } else if (name == "start-frame") {
            opts.startFrame = stringToInt(optarg);
        } else if (name == "threads") {
            if (stringToInt(optarg) < 0) {
                throw std::runtime_error("Input error: Given thread count should positive (threads=0 to leave it in auto).");
            }
            opts.threads = stringToInt(optarg);
        } else if (name == "uvgvpcc") {
            opts.uvgvpccParametersString = optarg;
        } else if (name == "loop-input") {
            opts.nbLoops = stringToInt(optarg);
        } else if (name == "version") {
            cli::print_version();
            return true;
        } else if (name == "dummy-run") {
            opts.dummyRun = static_cast<bool>(stringToInt(optarg));
        } else if (name == "help") {
            cli::print_help();
            return true;
        } else if (name == "dst-address") {
            opts.dstAddress = optarg;  // TODO(jl): Check that the address is valid
        } else if (name == "dst-port") {
            std::stringstream port_list(optarg);
            std::string tmp;
            while (std::getline(port_list, tmp, ',')) {
                try {
                    const int port = stringToInt(tmp);
                    if (port < 0 || port > 65535) {
                        throw std::runtime_error("Input error: Given port number is out of range (0-65535).");
                    }
                    opts.dstPort.push_back(static_cast<uint16_t>(port));
                } catch (const std::invalid_argument&) {
                    throw std::runtime_error("Input error: Given port number is not a valid integer.");
                } catch (const std::out_of_range&) {
                    throw std::runtime_error("Input error: Given port number is out of range (0-65535).");
                }
            }
        } else if (name == "sdp-outdir") {
            opts.sdpOutdir = optarg;
        } else if (name == "input-fps-limiter") {
            opts.inputFramePerSecondLimiter = stringToInt(optarg);
        } else if (name == "uvgformat") {
            opts.uvgformatParametersString = optarg;
        } else if (name == "gsc") {
            opts.gsc = true;
        } else if (name == "uvgvpccgsenc") {
            opts.uvgvpccgsencParametersString = optarg;
        } else {
            // Every option of long_options is handled above: unknown options are refused before this chain.
            throw std::logic_error("Input error: The option '" + name + "' is declared but not handled.");
        }
    }

    // Check for extra arguments.
    if (args.size() - optind > 0) {
        throw std::runtime_error("Input error: A space might be missing in the command line or extra argument has been added: " + std::string(args[optind]) + ".");
    }

    // Check that the required files were defined
    if (opts.inputPath.empty()) {
        throw std::runtime_error("Input error: Input path is empty\n");
    }

    // Check that at least one output method is defined
    if (opts.outputPath.empty() && opts.dstAddress.empty()) {
        throw std::runtime_error("Input error: At least one output should be specified (e.g. 'output' or 'dst-address')\n");
    }

    // The RTP sender handles the V-PCC output only
    if (opts.gsc && !opts.dstAddress.empty()) {
        throw std::runtime_error("Input error: RTP streaming (dst-address) is not available with the Gaussian splat encoder (gsc).\n");
    }

    // Check that the number of ports is valid
    if (!opts.dstAddress.empty()) {
        if (opts.sdpOutdir.empty() && opts.dstPort.size() != 1 && opts.dstPort.size() != 5) {
            throw std::runtime_error(
                "Input error: When using rtp streaming, either one port or five ports should be specified (one for each of the V3C layers).");
        }
        if (!opts.sdpOutdir.empty() && opts.dstPort.size() != 1 && opts.dstPort.size() != 4) {
            throw std::runtime_error(
                "Input error: When using rtp streaming with sdp output, one or four ports should be specified (one for each of the V3C "
                "layers except VPS).");
        }
    }

    const size_t detectedVoxelSize = select_voxel_size_auto(opts.inputPath);
    if (opts.inputGeoPrecision == 0) {
        if (detectedVoxelSize == 0) {
            throw std::runtime_error("Input geometry precision (inputGeoPrecision, geoBitDepthInput) is required but was neither set nor detected from the input file name. "
                "Specify it with the '-g' command-line option or via uvgvpcc_enc::API::setParameter().");
        } else {
            opts.inputGeoPrecision = detectedVoxelSize;
            uvgutils::Logger::log<uvgutils::LogLevel::INFO>("APPLICATION","Input geometry precision was not specified and was automatically detected from the input file name: " +
                    std::to_string(opts.inputGeoPrecision) + ".\n");            
        }
    } else {
        if(detectedVoxelSize != 0) {
            if (opts.inputGeoPrecision != detectedVoxelSize) {
                uvgutils::Logger::log<uvgutils::LogLevel::WARNING>("APPLICATION","The specified input geometry precision (" + std::to_string(opts.inputGeoPrecision) +
                ") differs from the value detected from the input file (" + std::to_string(detectedVoxelSize) + "). The specified value will be used.\n");
            }
        }
        uvgutils::Logger::log<uvgutils::LogLevel::DEBUG>("APPLICATION","Input geometry precision was specified and set to: " +
            std::to_string(opts.inputGeoPrecision) + ".\n");    
    }

    if (opts.nbFrames == 0) {
        opts.nbFrames = select_frame_count_auto(opts.inputPath);
        uvgutils::Logger::log<uvgutils::LogLevel::INFO>("APPLICATION",
                                                        "Detected frame count from file name: " + std::to_string(opts.nbFrames) + ".\n");
        if (opts.nbFrames == 0) {
            throw std::runtime_error("Input error: Frame count is zero");
        }
    }

    if (opts.startFrame == std::numeric_limits<size_t>::max()) {
        opts.startFrame = select_start_frame_auto(opts.inputPath);
        uvgutils::Logger::log<uvgutils::LogLevel::INFO>("APPLICATION",
                                                        "Detected start frame from file name: " + std::to_string(opts.startFrame) + ".\n");
        if (opts.startFrame == std::numeric_limits<size_t>::max()) {
            throw std::runtime_error("Input error: Frame count is zero");
        }
    }

    return false;
}

/// @brief Print the default usage of the application.
/// @param
void print_usage(void) {
    std::cout << "usage: uvgVPCCenc -i <input> -n <frame number> -o <output>\n"
              << "       --help for more information" << std::endl;
}

/// @brief Print the version of the uvgVPCCenc library.
/// @param
void print_version(void) { std::cout << "uvgVPCC " << uvgvpcc_enc::get_version() << std::endl; }

/// @brief Print the help message of the application.
/// @param
void print_help(void) {
    std::cout << "Usage: uvgVPCCenc -i <input> -n <frame number> -o <output>\n\n";
    /* Word wrap to this width to stay under 80 characters (including ") *************/
    std::cout << "Options:\n";
    std::cout << "  -i, --input <file>           Input filename\n";
    std::cout << "  -o, --output <file>          Output filename\n";
    std::cout << "  -n, --frames <number>        Number of frames to encode\n";
    std::cout << "  -s, --start-frame <number>   Frame number to start the encoding\n";
    std::cout << "  -g, --geo-precision <number> Geometry precision for encoding\n";
    std::cout << "  -a, --attr-precision <number> Attribute precision for encoding\n";
    std::cout << "  -t, --threads <number>       Maximum number of threads to be used\n";
    std::cout << "  -l, --loop-input <number>    Number of input loop\n";
    std::cout << "  -d, --dummy-run <number>     Verify config without encoding\n";
    std::cout << "      --uvgvpcc <params>       Encoder configuration parameters\n";
    std::cout << "      --uvgvpccgsenc <params>  GS encoder configuration parameters\n";
    std::cout << "      --uvgformat <params>     Format library configuration parameters\n";
    std::cout << "      --gsc                    Use the Gaussian Splatting encoder\n";
    std::cout << "  -h, --help                   Show this help message\n";
    std::cout << "      --version                Show version information\n";
#ifdef ENABLE_V3CRTP
    std::cout << "      --dst-address <IP>       Destination IP address for an rtp stream\n";
    std::cout << "      --dst-port <number-list> Destination port or ports (comma separated) for an rtp stream. Should specify either 1 or 5 "
                 "numbers (4 if --sdp-outdir is set)\n";
    std::cout << "      --sdp - outdir<dir>      Destination directory where out-of-band info is written in the SDP-format. Disables VPS "
                 "sending over RTP\n";
#endif
    std::cout << "\nDescription:\n";
    std::cout << "  This tool encodes point cloud video frames using the uvgVPCCenc codec\n";
    std::cout << "  with specified parameters.\n";
    std::cout << "  The input file path must be specified using \%0Xd\n";
}
}  // namespace cli
// NOLINTEND(misc-include-cleaner)
