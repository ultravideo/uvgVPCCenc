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

/// \file Main file of the uvgVPCCgsenc library. Implements the public API.

#include "uvgvpccgsenc/uvgvpccgsenc.hpp"

#include <algorithm>
#include <utility>
#include <vector>
#include <chrono>
#include <memory>
#include <mutex>
#include <string>
#include <regex>
#include <stdexcept>

#include "uvgutils/jobManagement.hpp"
#include "uvgutils/threadqueue.hpp"


#include "bitstreamGeneration/bitstreamGeneration.hpp"
#include "mapEncoding/mapEncoding.hpp"
#include "mapGeneration/mapGeneration.hpp"
#include "patchGeneration/patchGeneration.hpp"
#include "patchPacking/patchPacking.hpp"
#include "utils/parameters.hpp"
#include "utils/preset.hpp"
#include "utils/types.hpp"

namespace uvgvpccgs_enc {

namespace {

Parameters param;
std::unordered_map<std::string, std::string> apiInputParameters;
// Lifecycle of the encoder, as in the point cloud encoder: setParameter... -> initializeEncoder -> encodeFrame... -> emptyFrameQueue ->
// stopEncoder. One sequence per process.
enum class EncoderState { Created, Initialized, Flushed, Stopped };
EncoderState encoderState = EncoderState::Created;
std::mutex apiCallMutex;

struct ThreadHandler {
    size_t gofId=0;
    std::shared_ptr<GOF> currentGOF = nullptr;
    // Patch generation of the previous frame: with enableInterPatchSorting, a frame reads the patches of the previous one
    std::shared_ptr<uvgutils::Job> previousFramePatchGenJob = nullptr;
};

ThreadHandler g_threadHandler;

static void initializeContext() {
    uvgutils::Logger::log<uvgutils::LogLevel::TRACE>("API", "Initialize context.\n");
    uvgutils::JobManager::initThreadQueue(p_->nbThreadGSPart);
    g_threadHandler.gofId = 0;
}

void setLogParameters() {
    uvgutils::Logger::setErrorsAreFatal(true);

    auto logLevelIt = apiInputParameters.find("logLevel");
    if (logLevelIt != apiInputParameters.end()) {  // logLevel has been defined by the application
        setParameterValue("logLevel", logLevelIt->second, false);
        uvgutils::Logger::log<uvgutils::LogLevel::INFO>("API", "The logLevel is set to '" + p_->logLevel + "'.\n");
    } else {  // logLevel default value
        setParameterValue("logLevel", uvgutils::LogLevelStr[static_cast<size_t>(uvgutils::logLevelDefaultValue)], false);
        uvgutils::Logger::log<uvgutils::LogLevel::INFO>("API", "The logLevel is set by default to '" + p_->logLevel + "'.\n");
    }
    uvgutils::Logger::setLogLevel(static_cast<uvgutils::LogLevel>(std::distance(
        std::begin(uvgutils::LogLevelStr), std::find(std::begin(uvgutils::LogLevelStr), std::end(uvgutils::LogLevelStr), p_->logLevel))));
}

void setInputPrecision() {
    auto geoPrecisionInputIt = apiInputParameters.find("geoPrecisionInput");
    if (geoPrecisionInputIt == apiInputParameters.end()) {
        throw std::runtime_error("The parameter 'geoPrecisionInput' has to be defined.");
    }

    // geoPrecisionInput has been defined by the application
    setParameterValue("geoPrecisionInput", geoPrecisionInputIt->second, false);
    uvgutils::Logger::log<uvgutils::LogLevel::INFO>("API",
                                                    "The geoPrecisionInput is set to '" + std::to_string(p_->geoPrecisionInput) + "'.\n");
    
        
    auto attrPrecisionInputIt = apiInputParameters.find("attrPrecisionInput");
    if (attrPrecisionInputIt == apiInputParameters.end()) {
        throw std::runtime_error("The parameter 'attrPrecisionInput' has to be defined.");
    }

    // attrPrecisionInput has been defined by the application
    setParameterValue("attrPrecisionInput", attrPrecisionInputIt->second, false);
    uvgutils::Logger::log<uvgutils::LogLevel::INFO>("API",
                                                    "The attrPrecisionInput is set to '" + std::to_string(p_->attrPrecisionInput) + "'.\n");
}

void setRate() {
    auto rateIt = apiInputParameters.find("rate");
    if (rateIt != apiInputParameters.end()) {  // rate has been defined by the application
        // Here is the expected format: rate=[geometryQP]-[attributeQP](-[shQP]) c.f. ctc rate config files in TMC2
        std::smatch matches;
        if (std::regex_match(rateIt->second, matches, std::regex(R"((\d+)-(\d+)(?:-(\d+))?)"))) {
            try {
                setParameterValue("geometryEncodingQp", matches[1], false);
                setParameterValue("attributeEncodingQp", matches[2], false);
                if (matches[3].matched) {
                    setParameterValue("attributeShEncodingQp", matches[3], false);
                }
            } catch (const std::invalid_argument& e) {
                uvgutils::Logger::log<uvgutils::LogLevel::FATAL>(
                    "LIBRARY", "A problem occured when assigning the values from the 'rate' parameter. Here is the full match: '" +
                                   matches[0].str() + "'\n");
                throw;
            }
        } else {
            throw std::invalid_argument(
                "The value assigned to the parameter 'rate' does not have a correct format. Here is the given value: '" + rateIt->second +
                "'. The expected format is the following: '[geometryQP]-[attributeQP]' or '[geometryQP]-[attributeQP]-[shQP]'. "
                "Here is a correct usage: 'rate=4-2'.");
        }
        uvgutils::Logger::log<uvgutils::LogLevel::INFO>("API", "The rate used is '" + rateIt->second + "'.\n");
    } else {  // The rate is not set by the application. Use the default rate which is rate=4-2 (R5)
        try {
            setParameterValue("geometryEncodingQp", "4", false);
            setParameterValue("attributeEncodingQp", "2", false);
        } catch (const std::invalid_argument& e) {
            uvgutils::Logger::log<uvgutils::LogLevel::FATAL>("API",
                                                             "A problem occured when assigning the values from the 'rate' parameter.\n");
            throw;
        }
        uvgutils::Logger::log<uvgutils::LogLevel::INFO>(
            "API", "The rate is not defined in the library command line. The default rate used is '4-2'.\n");
    }
}

void setPreset() {
    auto presetNameIt = apiInputParameters.find("presetName");
    if (presetNameIt != apiInputParameters.end()) {  // presetName has been defined by the application
        setParameterValue("presetName", presetNameIt->second, false);
        uvgutils::Logger::log<uvgutils::LogLevel::INFO>("API", "The presetName is set to '" + p_->presetName + "'.\n");
    } else {  // default: the TMC2 GS CTC anchor settings
        setParameterValue("presetName", "veryslow", false);
        uvgutils::Logger::log<uvgutils::LogLevel::INFO>("API", "The presetName is set by default to '" + p_->presetName + "'.\n");
    }
    applyPreset(param);
}

void parseUvgvpccParameters() {
    // Special parameters need to be handle first
    setLogParameters();
    setInputPrecision();
    setPreset();
    setRate();


    // Now that the preset is applied, all other parameters set by the application can overwrite the preset values.
    for (const auto& paramPair : apiInputParameters) {
        if (paramPair.first == "logLevel" || paramPair.first == "presetName" || paramPair.first == "rate" || paramPair.first == "geoPrecisionInput" || paramPair.first == "attrPrecisionInput") {
            // Those parameters have been handled at the top of this function
            continue;
        }
        setParameterValue(paramPair.first, paramPair.second, false);
    }

    // CPUs usable by the process (affinity and cgroup quota): in a container, hardware_concurrency reports the host's
    // CPUs and more threads than CPUs only slow the encoders down.
    const std::string detectedThreadNumber = std::to_string(uvgutils::availableCpuCount());
    if (p_->nbThreadGSPart == 0) {
        uvgutils::Logger::log<uvgutils::LogLevel::INFO>("API",
                                                        "'nbThreadGSPart' is set to 0. The number of thread used for the Point Cloud "
                                                        "part of uvgVPCC is then the detected number of threads: " +
                                                            detectedThreadNumber + "\n");
        setParameterValue("nbThreadGSPart", detectedThreadNumber, false);
    }
    if (p_->maxConcurrentFrames == 0) {
        uvgutils::Logger::log<uvgutils::LogLevel::INFO>("API",
                                                        "'maxConcurrentFrames' is set to 0. The maximum number of frame processed in "
                                                        "parallel by uvgVPCCenc is then four times the GOF size: " +
                                                            std::to_string(4 * p_->sizeGOF) + "\n");
        setParameterValue("maxConcurrentFrames", std::to_string(4 * p_->sizeGOF), false);
    }
    if (p_->geometryEncodingNbThread == 0) {
        uvgutils::Logger::log<uvgutils::LogLevel::DEBUG>("API",
                                                         "'geometryEncodingNbThread' is set to 0. The number of thread used for the "
                                                         "geometry video 2D encoding is then the detected number of threads: " +
                                                             detectedThreadNumber + "\n");
        setParameterValue("geometryEncodingNbThread", detectedThreadNumber, false);
    }
    if (p_->attributeEncodingNbThread == 0) {
        uvgutils::Logger::log<uvgutils::LogLevel::DEBUG>("API",
                                                         "'attributeEncodingNbThread' is set to 0. The number of thread used for the "
                                                         "attribute video 2D encoding is then the detected number of threads: " +
                                                             detectedThreadNumber + "\n");
        setParameterValue("attributeEncodingNbThread", detectedThreadNumber, false);
    }
}
// Refuses the configurations that crash, hang or silently produce a wrong bitstream, and warns about options that have no effect.
// Called once all parameters are set (preset, rate, user values, thread defaults).
void verifyConfig() {
    const auto error = [](const std::string& message) {
        uvgutils::Logger::log<uvgutils::LogLevel::FATAL>("API", message + "\n");
        throw std::invalid_argument(message);
    };

    // GOF and frame scheduling
    if (p_->sizeGOF == 0 || p_->sizeGOF > MAX_GOF_SIZE) {
        error("sizeGOF (" + std::to_string(p_->sizeGOF) + ") must be between 1 and " + std::to_string(MAX_GOF_SIZE) + ".");
    }
    // The frames of a GOF are released only once the whole GOF is encoded
    if (p_->maxConcurrentFrames < p_->sizeGOF) {
        error("maxConcurrentFrames (" + std::to_string(p_->maxConcurrentFrames) + ") must be at least sizeGOF (" +
              std::to_string(p_->sizeGOF) + ").");
    }

    // Input and maps: the map pipeline stores 10-bit samples in 16-bit maps
    if (p_->attrPrecisionInput != 10) {
        error("attrPrecisionInput (" + std::to_string(p_->attrPrecisionInput) + ") must be 10: the Gaussian splat maps are 10-bit.");
    }
    if (p_->encoder2Dbitdepth != 10) {
        error("encoder2Dbitdepth (" + std::to_string(p_->encoder2Dbitdepth) + ") must be 10: the Gaussian splat maps are 10-bit.");
    }
    if (p_->mapWidth == 0) {
        error("mapWidth must be greater than 0.");
    }
    if (p_->enableGeometryPrediction && p_->geometryPredictionSegmentSize == 0) {
        error("geometryPredictionSegmentSize must be greater than 0 when enableGeometryPrediction is set.");
    }

    // 2D encoding (Kvazaar would refuse these when opening the encoder, without telling why)
    const auto checkQp = [&](const std::string& name, long long qp) {
        if (qp > 51) {
            error(name + " (" + std::to_string(qp) + ") must be at most 51.");
        }
    };
    checkQp("geometryEncodingQp", static_cast<long long>(p_->geometryEncodingQp));
    checkQp("attributeEncodingQp", static_cast<long long>(p_->attributeEncodingQp));
    checkQp("attributeShEncodingQp", p_->attributeShEncodingQp);
    if (p_->mapEncodingMode == "RA" && p_->sizeGOF > 1) {
        if (p_->sizeGOP2DEncoding != 8 && p_->sizeGOP2DEncoding != 16) {
            error("sizeGOP2DEncoding (" + std::to_string(p_->sizeGOP2DEncoding) + ") must be 8 or 16 in RA.");
        }
        if (p_->intraFramePeriod % p_->sizeGOP2DEncoding != 0) {
            error("intraFramePeriod (" + std::to_string(p_->intraFramePeriod) + ") must be a multiple of sizeGOP2DEncoding (" +
                  std::to_string(p_->sizeGOP2DEncoding) + ") in RA.");
        }
    }
    static const std::vector<std::string> kvazaarPresets = {"ultrafast", "superfast", "veryfast", "faster", "fast",
                                                            "medium",    "slow",      "slower",   "veryslow"};
    for (const auto& [name, value] : {std::pair<std::string, std::string>{"geometryEncodingPreset", p_->geometryEncodingPreset},
                                      std::pair<std::string, std::string>{"attributeEncodingPreset", p_->attributeEncodingPreset}}) {
        if (std::find(kvazaarPresets.begin(), kvazaarPresets.end(), value) == kvazaarPresets.end()) {
            error(name + " ('" + value + "') is not a Kvazaar preset (ultrafast, superfast, veryfast, faster, fast, medium, slow, "
                  "slower, veryslow).");
        }
    }

    // Not supported yet: the adaptation parameter sets of the GOFs after the first one would not be sent
    if (p_->singleParamSets) {
        error("singleParamSets is not supported by the Gaussian splat encoder yet.");
    }

    // Options without effect
    if (apiInputParameters.contains("maskedResidual") && !p_->maskEncoding) {
        uvgutils::Logger::log<uvgutils::LogLevel::WARNING>("API", "maskedResidual has no effect without maskEncoding.\n");
    }
}
}  // namespace

const Parameters* p_ = &param;


void API::setParameter(const std::string& parameterName, const std::string& parameterValue) {
    if (encoderState != EncoderState::Created) {
        throw std::logic_error("The API function 'setParameter' can't be called after the API function 'initializeEncoder'.");
    }
    apiInputParameters.emplace(parameterName, parameterValue);
}

void API::initializeEncoder() {
    uvgutils::Logger::log<uvgutils::LogLevel::TRACE>("API", "Initialize the encoder.\n");
    if (encoderState != EncoderState::Created) {
        throw std::logic_error(
            "The API function 'initializeEncoder' can only be called once. Encoding a second sequence in the same process is not supported.");
    }
    uvgvpccgs_enc::initializeParameterMap(param);
    parseUvgvpccParameters();
    verifyConfig();
    MapEncoding::initializeStaticParameters();
    MapEncoding::initializeEncoderPointers();
    initializeContext();
    encoderState = EncoderState::Initialized;
}



void API::encodeFrame(std::shared_ptr<uvgformat::uvgFrame> uvgframe, uvgv3cbitstream::v3c_unit_stream* output) {
    const std::lock_guard<std::mutex> lock(apiCallMutex);
    switch (encoderState) {
        case EncoderState::Created:
            throw std::logic_error("The API function 'encodeFrame' can't be called before the API function 'initializeEncoder'.");
        case EncoderState::Flushed:
            throw std::logic_error(
                "The API function 'encodeFrame' can't be called after the API function 'emptyFrameQueue', which ends the sequence.");
        case EncoderState::Stopped:
            throw std::logic_error("The API function 'encodeFrame' can't be called after the API function 'stopEncoder'.");
        case EncoderState::Initialized:
            break;
    }
    static size_t nextFrameId = 0;
    static std::shared_ptr<std::counting_semaphore<UINT16_MAX>> conccurentFrameSem =
        std::make_shared<std::counting_semaphore<UINT16_MAX>>(std::min(p_->maxConcurrentFrames, size_t(UINT16_MAX)));

    if (uvgframe == nullptr) {
        throw std::invalid_argument("encodeFrame: the frame argument is a null pointer (empty std::shared_ptr<uvgformat::uvgFrame>).");
    }

    // An exception thrown by a job is rethrown here, in the application thread. The frames in flight of a failed encoding may never be
    // released, so the wait is regularly interrupted to check for a job exception.
    uvgutils::JobManager::threadQueue->rethrowJobException();
    while (!conccurentFrameSem->try_acquire_for(std::chrono::milliseconds(10))) {
        uvgutils::JobManager::threadQueue->rethrowJobException();
    }

    if (!std::holds_alternative<uvgformat::GeometryGaussianSplatAttr10>(uvgframe->payload) && !std::holds_alternative<uvgformat::GeometryGaussianSplatAttr8>(uvgframe->payload)) {
        conccurentFrameSem->release();
        throw std::runtime_error(
            "uvgVPCCgsenc: encodeFrame() requires a GeometryGaussianSplatAttr10 or GeometryGaussianSplatAttr8 frame.");
    }

    auto frame = std::make_shared<FrameContext>(nextFrameId++, std::move(uvgframe));
    
    frame->conccurentFrameSem = conccurentFrameSem;

    uvgutils::Logger::log<uvgutils::LogLevel::TRACE>("API", "Encoding frame " + std::to_string(frame->frameId) + "\n");

    std::shared_ptr<uvgutils::Job> initGOFMG = nullptr;
    std::shared_ptr<uvgutils::Job> encodeGOF = nullptr;

    if (frame->frameId % p_->sizeGOF == 0) {
        // The current frame is the first of its GOF. Create all GOF related jobs.
        g_threadHandler.currentGOF = std::make_shared<GOF>(g_threadHandler.gofId++);
        g_threadHandler.currentGOF->nbFrames = 0;
        g_threadHandler.currentGOF->mapHeightGOF = p_->minimumMapHeight;
        initGOFMG = JOBG(g_threadHandler.currentGOF->gofId, 3, MapGeneration::initGOFMapGeneration, g_threadHandler.currentGOF);
        encodeGOF = JOBG(g_threadHandler.currentGOF->gofId, 5, MapEncoding::encodeGOFMaps, g_threadHandler.currentGOF);
        auto bsJob =
            JOBG(g_threadHandler.currentGOF->gofId, 5, BitstreamGeneration::createV3CGOFBitstream, g_threadHandler.currentGOF, output);

        encodeGOF->addDependency(initGOFMG);
        bsJob->addDependency(encodeGOF);
        if (g_threadHandler.currentGOF->gofId > 0) {
            bsJob->addDependency(
                uvgutils::JobManager::getJob(g_threadHandler.currentGOF->gofId - 1, TO_STRING(BitstreamGeneration::createV3CGOFBitstream)));
        }
    } else {
        initGOFMG = uvgutils::JobManager::getJob(g_threadHandler.currentGOF->gofId, TO_STRING(MapGeneration::initGOFMapGeneration));
        encodeGOF = uvgutils::JobManager::getJob(g_threadHandler.currentGOF->gofId, TO_STRING(MapEncoding::encodeGOFMaps));
        
        // If inter-patch sorting is enabled, set the reference frame for the current frame to be the previous frame in the GOF
        if (p_->enableInterPatchSorting) {
            frame->reference_frame_ = g_threadHandler.currentGOF->frames.back();
        }
    }

    g_threadHandler.currentGOF->frames.push_back(frame);
    g_threadHandler.currentGOF->nbFrames++;
    frame->gof = g_threadHandler.currentGOF;
    frame->gofId = g_threadHandler.currentGOF->gofId;
    g_threadHandler.currentGOF->setFrameMemoryPtrs(frame);

    auto patchGen = JOBF(g_threadHandler.currentGOF->gofId, frame->frameId, 0, PatchGeneration::generateFramePatches, frame);
    if (frame->reference_frame_ != nullptr) {
        // The patches of the reference frame must be final (generated, sorted and merged) before this frame reads them
        patchGen->addDependency(g_threadHandler.previousFramePatchGenJob);
    }
    g_threadHandler.previousFramePatchGenJob = patchGen;

    auto patchPack = JOBF(g_threadHandler.currentGOF->gofId, frame->frameId, 1, PatchPacking::framePatchPacking, frame);

    patchPack->addDependency(patchGen);
    initGOFMG->addDependency(patchPack);

    auto mapGen = JOBF(g_threadHandler.currentGOF->gofId, frame->frameId, 4, MapGeneration::generateFrameMaps, frame);

    mapGen->addDependency(initGOFMG);
    encodeGOF->addDependency(mapGen);

    uvgutils::JobManager::submitCurrentFrameJobs();
    if (g_threadHandler.currentGOF->nbFrames == p_->sizeGOF) {
        uvgutils::JobManager::submitCurrentGOFJobs();
    }
}

bool API::adaptiveQuantization() {
    if (encoderState == EncoderState::Created) {
        throw std::logic_error("The API function 'adaptiveQuantization' can't be called before the API function 'initializeEncoder'.");
    }
    return p_->adaptiveQuantization;
}

void API::emptyFrameQueue() {
    const std::lock_guard<std::mutex> lock(apiCallMutex);
    if (encoderState == EncoderState::Created || encoderState == EncoderState::Stopped) {
        throw std::logic_error("The API function 'emptyFrameQueue' can only be called between 'initializeEncoder' and 'stopEncoder'.");
    }
    encoderState = EncoderState::Flushed;
    if (g_threadHandler.currentGOF != nullptr) {
        if (g_threadHandler.currentGOF->nbFrames < p_->sizeGOF) {
            uvgutils::JobManager::submitCurrentGOFJobs();
        }
        uvgutils::JobManager::threadQueue->waitForJob(
            uvgutils::JobManager::getJob(g_threadHandler.currentGOF->gofId, TO_STRING(BitstreamGeneration::createV3CGOFBitstream)));
    }
    uvgutils::JobManager::threadQueue->rethrowJobException();
}

// Calling it before 'initializeEncoder' or a second time does nothing.
void API::stopEncoder() {
    if (encoderState == EncoderState::Initialized || encoderState == EncoderState::Flushed) {
        uvgutils::JobManager::threadQueue->stop();
    }
    if (encoderState != EncoderState::Created) {
        encoderState = EncoderState::Stopped;
    }
}

}  // namespace uvgvpccgs_enc
