/*****************************************************************************
 * This file is part of uvgVPCCenc V-PCC encoder.
 *
 * Copyright (c) 2024, Tampere University, ITU/ISO/IEC, project contributors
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

/// \file Generic parameter type system, validation, and string-to-type conversion.

#include <algorithm>
#include <cassert>
#include <charconv>
#include <cmath>
#include <cstddef>
#include <exception>
#include <limits>
#include <regex>
#include <stdexcept>
#include <string>
#include <system_error>
#include <type_traits>
#include <vector>

#include "uvgutils/log.hpp"
#include "uvgutils/parameterManager.hpp"

namespace uvgutils {

namespace {

// The whole value must be a number: no leading space, no '+' sign, no trailing characters. Out-of-range and non-finite values are refused.
template <typename T>
T toNumber(const std::string& paramValue, const std::string& paramName, const std::string& expected) {
    T value{};
    const char* const end = paramValue.data() + paramValue.size();
    const auto [ptr, ec] = std::from_chars(paramValue.data(), end, value);
    bool valid = ec == std::errc() && ptr == end;
    if constexpr (std::is_floating_point_v<T>) {
        valid = valid && std::isfinite(value);
    }
    if (!valid) {
        throw std::invalid_argument("Invalid value for parameter '" + paramName + "': '" + paramValue + "'. Expected " + expected +
                                    (ec == std::errc::result_out_of_range ? ", and the value is out of range." : "."));
    }
    return value;
}

inline bool toBool(const std::string& paramValue, const std::string& paramName) {
    if (paramValue == "true" || paramValue == "True" || paramValue == "1") {
        return true;
    }
    if (paramValue == "false" || paramValue == "False" || paramValue == "0") {
        return false;
    }
    throw std::invalid_argument("Invalid value for parameter '" + paramName + "': '" + paramValue +
                                "'. Accepted values are: [true,True,1,false,False,0]");
}

size_t levenshteinDistance(const std::string& a, const std::string& b) {
    const size_t m = a.size();
    const size_t n = b.size();
    std::vector<std::vector<size_t>> dp(m + 1, std::vector<size_t>(n + 1));
    for (size_t i = 0; i <= m; ++i) {
        dp[i][0] = i;
    }
    for (size_t j = 0; j <= n; ++j) {
        dp[0][j] = j;
    }
    for (size_t i = 1; i <= m; ++i) {
        for (size_t j = 1; j <= n; ++j) {
            const int cost = (a[i - 1] == b[j - 1]) ? 0 : 1;
            dp[i][j] = std::min({
                dp[i - 1][j] + 1,        // Deletion
                dp[i][j - 1] + 1,        // Insertion
                dp[i - 1][j - 1] + cost  // Substitution
            });
        }
    }
    return dp[m][n];
}

// Returns the closest parameter name, or an empty string when no name is close enough to be a likely typo.
std::string suggestClosestString(const ParameterMap& parameterMap, const std::string& inputStr) {
    size_t minDistance = std::numeric_limits<size_t>::max();
    std::string closestString;
    for (const auto& option : parameterMap) {
        const size_t distance = levenshteinDistance(inputStr, option.first);
        if (distance < minDistance) {
            minDistance = distance;
            closestString = option.first;
        }
    }
    return minDistance <= std::max<size_t>(2U, inputStr.size() / 3U) ? closestString : "";
}

}  // anonymous namespace

void setParameterValue(ParameterMap& parameterMap, const std::string& parameterName, const std::string& parameterValue,
                       bool fromPreset) {
    uvgutils::Logger::log<uvgutils::LogLevel::DEBUG>("API", "Set parameter value: " + parameterName + " -> " + parameterValue + "\n");

    if (!parameterMap.contains(parameterName)) {
        const std::string suggestion = suggestClosestString(parameterMap, parameterName);
        throw std::invalid_argument(std::string(fromPreset ? "[PRESET] " : "") + "Unknown parameter '" + parameterName + "'." +
                                    (suggestion.empty() ? "" : " Did you mean '" + suggestion + "'?") +
                                    " The parameters are listed in parameterMap (utils/parameters.cpp).");
    }
    if (parameterValue.empty()) {
        throw std::invalid_argument("Empty value for parameter '" + parameterName + "'.");
    }
    ParameterInfo& paramInfo = parameterMap.find(parameterName)->second;
    if (!paramInfo.possibleValues.empty()) {
        const std::regex possibleValueRegex("^(" + std::regex_replace(paramInfo.possibleValues, std::regex(","), "|") + ")$");
        if (!std::regex_match(parameterValue, possibleValueRegex)) {
            throw std::invalid_argument("Invalid value for parameter '" + parameterName + "': '" + parameterValue +
                                        "'. Accepted values are: [" + paramInfo.possibleValues + "]");
        }
    }

    switch (paramInfo.type) {
        case INT:
            *static_cast<int*>(paramInfo.parameterPtr) = toNumber<int>(parameterValue, parameterName, "an integer (int)");
            break;
        case BOOL:
            *static_cast<bool*>(paramInfo.parameterPtr) = toBool(parameterValue, parameterName);
            break;
        case UINT:
            *static_cast<size_t*>(paramInfo.parameterPtr) = toNumber<size_t>(parameterValue, parameterName, "a non-negative integer (size_t)");
            break;
        case FLOAT:
            *static_cast<float*>(paramInfo.parameterPtr) = toNumber<float>(parameterValue, parameterName, "a decimal number (float)");
            break;
        case DOUBLE:
            *static_cast<double*>(paramInfo.parameterPtr) = toNumber<double>(parameterValue, parameterName, "a decimal number (double)");
            break;
        case STRING:
            *static_cast<std::string*>(paramInfo.parameterPtr) = parameterValue;
            break;
        case CUSTOM:
            paramInfo.customSetter(parameterValue);
            break;
        default:
            assert(false);
    }

    if (fromPreset) {
        paramInfo.inPreset = true;
    } else if (paramInfo.inPreset) {
        uvgutils::Logger::log<uvgutils::LogLevel::INFO>(
            "API", "The value assigned to parameter '" + parameterName + "' overwrite the preset value.\n");
    }
}

}  // namespace uvgutils
