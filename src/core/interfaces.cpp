/**
 * @file interfaces.cpp
 * @brief Implementation of interface helper functions
 * 
 * @copyright Defense-grade CUAS Radar Tracker System
 */

#include <cuas/tracker/core/interfaces.hpp>

namespace cuas {
namespace tracker {

const char* filterTypeToString(FilterType type) {
    switch (type) {
        case FilterType::EKF: return "EKF";
        case FilterType::IMM: return "IMM";
        case FilterType::PF:  return "PF";
        case FilterType::MHT: return "MHT";
        default: return "UNKNOWN";
    }
}

} // namespace tracker
} // namespace cuas
