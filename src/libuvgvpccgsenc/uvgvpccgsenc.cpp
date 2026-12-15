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

#include <chrono>
#include <memory>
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
bool initializationDone = false;

struct ThreadHandler {
    size_t gofId=0;
    std::shared_ptr<GOF> currentGOF = nullptr;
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
}  // namespace

const Parameters* p_ = &param;


void API::setParameter(const std::string& parameterName, const std::string& parameterValue) {
    if (initializationDone) {
        uvgutils::Logger::log<uvgutils::LogLevel::FATAL>(
            "API", "The API function 'setParameter' can't be called after the API function 'initializeEncoder'.\n");
        throw std::runtime_error("");
    }
    apiInputParameters.emplace(parameterName, parameterValue);
}

void API::initializeEncoder() {
    uvgutils::Logger::log<uvgutils::LogLevel::TRACE>("API", "Initialize the encoder.\n");
    uvgvpccgs_enc::initializeParameterMap(param);
    parseUvgvpccParameters();
    MapEncoding::initializeStaticParameters();
    MapEncoding::initializeEncoderPointers();
    initializeContext();
    initializationDone = true;
}



void API::encodeFrame(std::shared_ptr<uvgformat::uvgFrame> uvgframe, uvgv3cbitstream::v3c_unit_stream* output) {
        static size_t nextFrameId = 0;
    static std::shared_ptr<std::counting_semaphore<UINT16_MAX>> conccurentFrameSem =
        std::make_shared<std::counting_semaphore<UINT16_MAX>>(std::min(p_->maxConcurrentFrames, size_t(UINT16_MAX)));

    if (uvgframe == nullptr) {
        uvgutils::Logger::log<uvgutils::LogLevel::ERROR>("API", "The frame is null.\n");
        throw std::runtime_error("");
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
    if (!initializationDone) {
        throw std::logic_error("The API function 'adaptiveQuantization' can't be called before the API function 'initializeEncoder'.");
    }
    return p_->adaptiveQuantization;
}

void API::emptyFrameQueue() {
    if (g_threadHandler.currentGOF != nullptr) {
        if (g_threadHandler.currentGOF->nbFrames < p_->sizeGOF) {
            uvgutils::JobManager::submitCurrentGOFJobs();
        }
        uvgutils::JobManager::threadQueue->waitForJob(
            uvgutils::JobManager::getJob(g_threadHandler.currentGOF->gofId, TO_STRING(BitstreamGeneration::createV3CGOFBitstream)));
    }
    uvgutils::JobManager::threadQueue->rethrowJobException();
}

void API::stopEncoder() {
    // Placeholder — encoder teardown to be implemented.
}

}  // namespace uvgvpccgs_enc
