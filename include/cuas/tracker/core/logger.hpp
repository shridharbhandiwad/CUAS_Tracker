/**
 * @file logger.hpp
 * @brief Thread-safe logging system with multiple severity levels
 * 
 * Cross-platform support: Windows and Linux/POSIX
 * 
 * @copyright Defense-grade CUAS Radar Tracker System
 */

#ifndef CUAS_TRACKER_CORE_LOGGER_HPP
#define CUAS_TRACKER_CORE_LOGGER_HPP

#include <iostream>
#include <fstream>
#include <sstream>
#include <string>
#include <mutex>
#include <chrono>
#include <ctime>
#include <iomanip>
#include <memory>
#include <atomic>

#include "platform.hpp"

namespace cuas {
namespace tracker {

/**
 * @brief Log severity levels
 */
enum class LogLevel : int {
    TRACE = 0,
    DEBUG = 1,
    INFO = 2,
    WARN = 3,
    ERROR = 4,
    FATAL = 5,
    OFF = 6
};

inline const char* logLevelToString(LogLevel level) {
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

/**
 * @brief Thread-safe logger singleton
 */
class Logger {
public:
    static Logger& instance() {
        static Logger logger;
        return logger;
    }
    
    void setLevel(LogLevel level) {
        level_.store(static_cast<int>(level), std::memory_order_relaxed);
    }
    
    LogLevel getLevel() const {
        return static_cast<LogLevel>(level_.load(std::memory_order_relaxed));
    }
    
    void setFileOutput(const std::string& filename) {
        std::lock_guard<std::mutex> lock(mutex_);
        file_.open(filename, std::ios::out | std::ios::app);
        if (!file_.is_open()) {
            std::cerr << "Failed to open log file: " << filename << std::endl;
        }
    }
    
    void setConsoleOutput(bool enable) {
        console_enabled_.store(enable, std::memory_order_relaxed);
    }
    
    void setModule(const std::string& module) {
        std::lock_guard<std::mutex> lock(mutex_);
        module_ = module;
    }
    
    template<typename... Args>
    void log(LogLevel level, const char* file, int line, Args&&... args) {
        if (static_cast<int>(level) < level_.load(std::memory_order_relaxed)) {
            return;
        }
        
        std::ostringstream ss;
        
        // Timestamp
        auto now = std::chrono::system_clock::now();
        auto time_t = std::chrono::system_clock::to_time_t(now);
        auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(
            now.time_since_epoch()) % 1000;
        
// Use localtime with appropriate thread-safe variant
        struct std::tm tm_buf{};
#ifdef CUAS_PLATFORM_WINDOWS
        localtime_s(&tm_buf, &time_t);
#else
        // Note: localtime_r is POSIX; using localtime with mutex lock instead
        {
            std::lock_guard<std::mutex> time_lock(time_mutex_);
            std::tm* ptm = std::localtime(&time_t);
            if (ptm) tm_buf = *ptm;
        }
#endif
        ss << std::put_time(&tm_buf, "%Y-%m-%d %H:%M:%S");
        ss << '.' << std::setfill('0') << std::setw(3) << ms.count();
        
        // Level
        ss << " [" << logLevelToString(level) << "] ";
        
        // Module
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (!module_.empty()) {
                ss << "[" << module_ << "] ";
            }
        }
        
        // File:line (optional, for debug builds)
#ifdef DEBUG
        ss << file << ":" << line << " ";
#else
        (void)file;
        (void)line;
#endif
        
        // Message
        ((ss << std::forward<Args>(args)), ...);
        ss << "\n";
        
        std::string message = ss.str();
        
        // Output
        std::lock_guard<std::mutex> lock(mutex_);
        
        if (console_enabled_.load(std::memory_order_relaxed)) {
            // Color coding for console (cross-platform)
            const char* color = "";
            const char* reset = colors_.reset();
            
            switch (level) {
                case LogLevel::TRACE: color = colors_.gray(); break;
                case LogLevel::DEBUG: color = colors_.cyan(); break;
                case LogLevel::INFO:  color = colors_.green(); break;
                case LogLevel::WARN:  color = colors_.yellow(); break;
                case LogLevel::ERROR: color = colors_.red(); break;
                case LogLevel::FATAL: color = colors_.magenta(); break;
                default: break;
            }
            std::cerr << color << message << reset;
        }
        
        if (file_.is_open()) {
            file_ << message;
            file_.flush();
        }
    }

private:
    Logger() 
        : level_(static_cast<int>(LogLevel::INFO))
        , console_enabled_(true) {
        // Enable console colors on Windows
        colors_ = platform::ConsoleColorManager();
    }
    
    ~Logger() {
        if (file_.is_open()) {
            file_.close();
        }
    }
    
    Logger(const Logger&) = delete;
    Logger& operator=(const Logger&) = delete;
    
    std::mutex mutex_;
    mutable std::mutex time_mutex_;  // For localtime thread safety on POSIX
    std::atomic<int> level_;
    std::atomic<bool> console_enabled_;
    std::ofstream file_;
    std::string module_;
    platform::ConsoleColorManager colors_;
};

// Logging macros
#define LOG_TRACE(...) cuas::tracker::Logger::instance().log(cuas::tracker::LogLevel::TRACE, __FILE__, __LINE__, __VA_ARGS__)
#define LOG_DEBUG(...) cuas::tracker::Logger::instance().log(cuas::tracker::LogLevel::DEBUG, __FILE__, __LINE__, __VA_ARGS__)
#define LOG_INFO(...)  cuas::tracker::Logger::instance().log(cuas::tracker::LogLevel::INFO,  __FILE__, __LINE__, __VA_ARGS__)
#define LOG_WARN(...)  cuas::tracker::Logger::instance().log(cuas::tracker::LogLevel::WARN,  __FILE__, __LINE__, __VA_ARGS__)
#define LOG_ERROR(...) cuas::tracker::Logger::instance().log(cuas::tracker::LogLevel::ERROR, __FILE__, __LINE__, __VA_ARGS__)
#define LOG_FATAL(...) cuas::tracker::Logger::instance().log(cuas::tracker::LogLevel::FATAL, __FILE__, __LINE__, __VA_ARGS__)

} // namespace tracker
} // namespace cuas

#endif // CUAS_TRACKER_CORE_LOGGER_HPP
