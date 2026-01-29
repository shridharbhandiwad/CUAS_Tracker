/**
 * @file logger.cpp
 * @brief Implementation of logger helper functions
 * 
 * @copyright Defense-grade CUAS Radar Tracker System
 */

#include <cuas/tracker/core/logger.hpp>

namespace cuas {
namespace tracker {

const char* logLevelToString(LogLevel level) {
    switch (level) {
        case LogLevel::TRACE: return "TRACE";
        case LogLevel::DEBUG: return "DEBUG";
        case LogLevel::INFO:  return "INFO ";
        case LogLevel::WARN:  return "WARN ";
        case LogLevel::ERROR: return "ERROR";
        case LogLevel::FATAL: return "FATAL";
        case LogLevel::OFF:   return "OFF  ";
        default: return "?????";
    }
}

} // namespace tracker
} // namespace cuas
