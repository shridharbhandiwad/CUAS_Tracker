/**
 * @file platform.hpp
 * @brief Platform abstraction layer for cross-platform compatibility
 * 
 * Provides OS detection macros and platform-specific definitions for:
 * - Windows (MSVC, MinGW)
 * - Linux
 * - macOS
 * 
 * @copyright Defense-grade CUAS Radar Tracker System
 */

#ifndef CUAS_TRACKER_CORE_PLATFORM_HPP
#define CUAS_TRACKER_CORE_PLATFORM_HPP

//=============================================================================
// PLATFORM DETECTION
//=============================================================================

#if defined(_WIN32) || defined(_WIN64) || defined(__WIN32__) || defined(__WINDOWS__)
    #define CUAS_PLATFORM_WINDOWS 1
    #define CUAS_PLATFORM_NAME "Windows"
#elif defined(__linux__) || defined(__linux) || defined(linux)
    #define CUAS_PLATFORM_LINUX 1
    #define CUAS_PLATFORM_NAME "Linux"
#elif defined(__APPLE__) && defined(__MACH__)
    #define CUAS_PLATFORM_MACOS 1
    #define CUAS_PLATFORM_NAME "macOS"
#elif defined(__unix__) || defined(__unix)
    #define CUAS_PLATFORM_UNIX 1
    #define CUAS_PLATFORM_NAME "Unix"
#else
    #error "Unsupported platform"
#endif

// POSIX-like systems (Linux, macOS, Unix)
#if defined(CUAS_PLATFORM_LINUX) || defined(CUAS_PLATFORM_MACOS) || defined(CUAS_PLATFORM_UNIX)
    #define CUAS_PLATFORM_POSIX 1
#endif

//=============================================================================
// COMPILER DETECTION
//=============================================================================

#if defined(_MSC_VER)
    #define CUAS_COMPILER_MSVC 1
    #define CUAS_COMPILER_NAME "MSVC"
    #define CUAS_COMPILER_VERSION _MSC_VER
#elif defined(__GNUC__)
    #define CUAS_COMPILER_GCC 1
    #define CUAS_COMPILER_NAME "GCC"
    #define CUAS_COMPILER_VERSION (__GNUC__ * 10000 + __GNUC_MINOR__ * 100 + __GNUC_PATCHLEVEL__)
#elif defined(__clang__)
    #define CUAS_COMPILER_CLANG 1
    #define CUAS_COMPILER_NAME "Clang"
    #define CUAS_COMPILER_VERSION (__clang_major__ * 10000 + __clang_minor__ * 100 + __clang_patchlevel__)
#endif

//=============================================================================
// PLATFORM-SPECIFIC INCLUDES
//=============================================================================

#ifdef CUAS_PLATFORM_WINDOWS
    // Windows headers - must be included before other headers
    #ifndef WIN32_LEAN_AND_MEAN
        #define WIN32_LEAN_AND_MEAN
    #endif
    #ifndef NOMINMAX
        #define NOMINMAX
    #endif
    
    #include <winsock2.h>
    #include <ws2tcpip.h>
    #include <windows.h>
    
    // Link with Winsock library
    #pragma comment(lib, "ws2_32.lib")
    
#else // POSIX
    #include <sys/socket.h>
    #include <sys/types.h>
    #include <netinet/in.h>
    #include <arpa/inet.h>
    #include <unistd.h>
    #include <fcntl.h>
    #include <poll.h>
    #include <errno.h>
    #include <netdb.h>
    #include <signal.h>
#endif

#include <cstring>
#include <cstdint>
#include <string>

//=============================================================================
// SOCKET TYPE DEFINITIONS
//=============================================================================

namespace cuas {
namespace tracker {
namespace platform {

#ifdef CUAS_PLATFORM_WINDOWS
    using SocketHandle = SOCKET;
    using SocketLength = int;
    using SocketSendSize = int;
    using SocketRecvSize = int;
    
    constexpr SocketHandle INVALID_SOCKET_HANDLE = INVALID_SOCKET;
    constexpr int SOCKET_ERROR_CODE = SOCKET_ERROR;
    
    // Windows uses different type for setsockopt value
    using SockOptValue = const char*;
    
#else // POSIX
    using SocketHandle = int;
    using SocketLength = socklen_t;
    using SocketSendSize = ssize_t;
    using SocketRecvSize = ssize_t;
    
    constexpr SocketHandle INVALID_SOCKET_HANDLE = -1;
    constexpr int SOCKET_ERROR_CODE = -1;
    
    using SockOptValue = const void*;
#endif

//=============================================================================
// SOCKET INITIALIZATION/CLEANUP
//=============================================================================

/**
 * @brief Initialize socket subsystem (required on Windows)
 * @return true on success
 */
inline bool initializeSockets() {
#ifdef CUAS_PLATFORM_WINDOWS
    WSADATA wsaData;
    int result = WSAStartup(MAKEWORD(2, 2), &wsaData);
    return result == 0;
#else
    return true; // No initialization needed on POSIX
#endif
}

/**
 * @brief Cleanup socket subsystem (required on Windows)
 */
inline void cleanupSockets() {
#ifdef CUAS_PLATFORM_WINDOWS
    WSACleanup();
#endif
}

/**
 * @brief RAII wrapper for socket initialization
 */
class SocketInitializer {
public:
    SocketInitializer() : initialized_(initializeSockets()) {}
    ~SocketInitializer() { if (initialized_) cleanupSockets(); }
    
    bool isInitialized() const { return initialized_; }
    
    // Non-copyable
    SocketInitializer(const SocketInitializer&) = delete;
    SocketInitializer& operator=(const SocketInitializer&) = delete;
    
private:
    bool initialized_;
};

//=============================================================================
// SOCKET OPERATIONS
//=============================================================================

/**
 * @brief Close a socket
 */
inline int closeSocket(SocketHandle socket) {
#ifdef CUAS_PLATFORM_WINDOWS
    return closesocket(socket);
#else
    return close(socket);
#endif
}

/**
 * @brief Set socket to non-blocking mode
 * @return true on success
 */
inline bool setSocketNonBlocking(SocketHandle socket) {
#ifdef CUAS_PLATFORM_WINDOWS
    unsigned long mode = 1;
    return ioctlsocket(socket, FIONBIO, &mode) == 0;
#else
    int flags = fcntl(socket, F_GETFL, 0);
    if (flags < 0) return false;
    return fcntl(socket, F_SETFL, flags | O_NONBLOCK) >= 0;
#endif
}

/**
 * @brief Set socket receive timeout
 * @param timeout_ms Timeout in milliseconds
 * @return true on success
 */
inline bool setSocketReceiveTimeout(SocketHandle socket, int timeout_ms) {
#ifdef CUAS_PLATFORM_WINDOWS
    DWORD timeout = static_cast<DWORD>(timeout_ms);
    return setsockopt(socket, SOL_SOCKET, SO_RCVTIMEO, 
                      reinterpret_cast<const char*>(&timeout), sizeof(timeout)) == 0;
#else
    struct timeval tv;
    tv.tv_sec = timeout_ms / 1000;
    tv.tv_usec = (timeout_ms % 1000) * 1000;
    return setsockopt(socket, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv)) >= 0;
#endif
}

/**
 * @brief Set socket send timeout
 * @param timeout_ms Timeout in milliseconds
 * @return true on success
 */
inline bool setSocketSendTimeout(SocketHandle socket, int timeout_ms) {
#ifdef CUAS_PLATFORM_WINDOWS
    DWORD timeout = static_cast<DWORD>(timeout_ms);
    return setsockopt(socket, SOL_SOCKET, SO_SNDTIMEO, 
                      reinterpret_cast<const char*>(&timeout), sizeof(timeout)) == 0;
#else
    struct timeval tv;
    tv.tv_sec = timeout_ms / 1000;
    tv.tv_usec = (timeout_ms % 1000) * 1000;
    return setsockopt(socket, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv)) >= 0;
#endif
}

/**
 * @brief Set socket receive buffer size
 */
inline bool setSocketReceiveBufferSize(SocketHandle socket, int size) {
#ifdef CUAS_PLATFORM_WINDOWS
    return setsockopt(socket, SOL_SOCKET, SO_RCVBUF, 
                      reinterpret_cast<const char*>(&size), sizeof(size)) == 0;
#else
    return setsockopt(socket, SOL_SOCKET, SO_RCVBUF, &size, sizeof(size)) >= 0;
#endif
}

/**
 * @brief Enable socket address reuse
 */
inline bool setSocketReuseAddr(SocketHandle socket) {
    int opt = 1;
#ifdef CUAS_PLATFORM_WINDOWS
    return setsockopt(socket, SOL_SOCKET, SO_REUSEADDR, 
                      reinterpret_cast<const char*>(&opt), sizeof(opt)) == 0;
#else
    return setsockopt(socket, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt)) >= 0;
#endif
}

/**
 * @brief Enable socket broadcast
 */
inline bool setSocketBroadcast(SocketHandle socket) {
    int opt = 1;
#ifdef CUAS_PLATFORM_WINDOWS
    return setsockopt(socket, SOL_SOCKET, SO_BROADCAST, 
                      reinterpret_cast<const char*>(&opt), sizeof(opt)) == 0;
#else
    return setsockopt(socket, SOL_SOCKET, SO_BROADCAST, &opt, sizeof(opt)) >= 0;
#endif
}

/**
 * @brief Get last socket error code
 */
inline int getSocketError() {
#ifdef CUAS_PLATFORM_WINDOWS
    return WSAGetLastError();
#else
    return errno;
#endif
}

/**
 * @brief Get socket error message
 */
inline std::string getSocketErrorMessage(int error_code) {
#ifdef CUAS_PLATFORM_WINDOWS
    char* msg = nullptr;
    FormatMessageA(
        FORMAT_MESSAGE_ALLOCATE_BUFFER | FORMAT_MESSAGE_FROM_SYSTEM | FORMAT_MESSAGE_IGNORE_INSERTS,
        nullptr, error_code, MAKELANGID(LANG_NEUTRAL, SUBLANG_DEFAULT),
        reinterpret_cast<LPSTR>(&msg), 0, nullptr);
    
    std::string result = msg ? msg : "Unknown error";
    if (msg) LocalFree(msg);
    return result;
#else
    return strerror(error_code);
#endif
}

/**
 * @brief Check if socket error indicates "would block"
 */
inline bool isWouldBlockError(int error_code) {
#ifdef CUAS_PLATFORM_WINDOWS
    return error_code == WSAEWOULDBLOCK;
#else
    return error_code == EAGAIN || error_code == EWOULDBLOCK;
#endif
}

/**
 * @brief Poll socket for readability
 * @param timeout_ms Timeout in milliseconds (-1 for infinite)
 * @return 1 if readable, 0 if timeout, -1 on error
 */
inline int pollSocketRead(SocketHandle socket, int timeout_ms) {
#ifdef CUAS_PLATFORM_WINDOWS
    fd_set readfds;
    FD_ZERO(&readfds);
    FD_SET(socket, &readfds);
    
    struct timeval tv;
    struct timeval* tv_ptr = nullptr;
    
    if (timeout_ms >= 0) {
        tv.tv_sec = timeout_ms / 1000;
        tv.tv_usec = (timeout_ms % 1000) * 1000;
        tv_ptr = &tv;
    }
    
    return select(0, &readfds, nullptr, nullptr, tv_ptr);
#else
    struct pollfd pfd;
    pfd.fd = socket;
    pfd.events = POLLIN;
    pfd.revents = 0;
    
    int ret = poll(&pfd, 1, timeout_ms);
    if (ret > 0 && (pfd.revents & POLLIN)) {
        return 1;
    }
    return ret;
#endif
}

//=============================================================================
// CONSOLE OUTPUT
//=============================================================================

/**
 * @brief ANSI color codes for console output
 */
struct ConsoleColors {
#ifdef CUAS_PLATFORM_WINDOWS
    // Windows console may or may not support ANSI codes
    // Use empty strings by default, enable ANSI if supported
    static constexpr const char* RESET   = "";
    static constexpr const char* RED     = "";
    static constexpr const char* GREEN   = "";
    static constexpr const char* YELLOW  = "";
    static constexpr const char* BLUE    = "";
    static constexpr const char* MAGENTA = "";
    static constexpr const char* CYAN    = "";
    static constexpr const char* WHITE   = "";
    static constexpr const char* GRAY    = "";
#else
    static constexpr const char* RESET   = "\033[0m";
    static constexpr const char* RED     = "\033[31m";
    static constexpr const char* GREEN   = "\033[32m";
    static constexpr const char* YELLOW  = "\033[33m";
    static constexpr const char* BLUE    = "\033[34m";
    static constexpr const char* MAGENTA = "\033[35m";
    static constexpr const char* CYAN    = "\033[36m";
    static constexpr const char* WHITE   = "\033[37m";
    static constexpr const char* GRAY    = "\033[90m";
#endif
};

/**
 * @brief Enable ANSI color support on Windows 10+
 */
inline bool enableConsoleColors() {
#ifdef CUAS_PLATFORM_WINDOWS
    HANDLE hOut = GetStdHandle(STD_OUTPUT_HANDLE);
    if (hOut == INVALID_HANDLE_VALUE) return false;
    
    DWORD dwMode = 0;
    if (!GetConsoleMode(hOut, &dwMode)) return false;
    
    dwMode |= ENABLE_VIRTUAL_TERMINAL_PROCESSING;
    return SetConsoleMode(hOut, dwMode) != 0;
#else
    return true; // Always supported on POSIX
#endif
}

/**
 * @brief Console colors with runtime detection for Windows
 */
class ConsoleColorManager {
public:
    ConsoleColorManager() {
#ifdef CUAS_PLATFORM_WINDOWS
        colors_enabled_ = enableConsoleColors();
#else
        colors_enabled_ = true;
#endif
    }
    
    const char* reset()   const { return colors_enabled_ ? "\033[0m"  : ""; }
    const char* red()     const { return colors_enabled_ ? "\033[31m" : ""; }
    const char* green()   const { return colors_enabled_ ? "\033[32m" : ""; }
    const char* yellow()  const { return colors_enabled_ ? "\033[33m" : ""; }
    const char* blue()    const { return colors_enabled_ ? "\033[34m" : ""; }
    const char* magenta() const { return colors_enabled_ ? "\033[35m" : ""; }
    const char* cyan()    const { return colors_enabled_ ? "\033[36m" : ""; }
    const char* white()   const { return colors_enabled_ ? "\033[37m" : ""; }
    const char* gray()    const { return colors_enabled_ ? "\033[90m" : ""; }
    
    bool isEnabled() const { return colors_enabled_; }
    
private:
    bool colors_enabled_;
};

//=============================================================================
// SIGNAL HANDLING
//=============================================================================

#ifdef CUAS_PLATFORM_WINDOWS
    // Windows signal types
    #ifndef SIGINT
        #define SIGINT 2
    #endif
    #ifndef SIGTERM
        #define SIGTERM 15
    #endif
#endif

// Signal handler type
#ifdef CUAS_PLATFORM_WINDOWS
    using SignalHandler = void(__cdecl*)(int);
#else
    using SignalHandler = void(*)(int);
#endif

/**
 * @brief Install signal handler
 */
inline void installSignalHandler(int signal, SignalHandler handler) {
#ifdef CUAS_PLATFORM_WINDOWS
    signal(signal, handler);
    if (signal == SIGINT) {
        SetConsoleCtrlHandler([](DWORD dwCtrlType) -> BOOL {
            if (dwCtrlType == CTRL_C_EVENT || dwCtrlType == CTRL_BREAK_EVENT) {
                raise(SIGINT);
                return TRUE;
            }
            return FALSE;
        }, TRUE);
    }
#else
    struct sigaction sa;
    sa.sa_handler = handler;
    sigemptyset(&sa.sa_mask);
    sa.sa_flags = 0;
    sigaction(signal, &sa, nullptr);
#endif
}

//=============================================================================
// TIMING
//=============================================================================

/**
 * @brief Sleep for specified milliseconds
 */
inline void sleepMs(int milliseconds) {
#ifdef CUAS_PLATFORM_WINDOWS
    Sleep(static_cast<DWORD>(milliseconds));
#else
    usleep(static_cast<useconds_t>(milliseconds) * 1000);
#endif
}

//=============================================================================
// FILE PATHS
//=============================================================================

#ifdef CUAS_PLATFORM_WINDOWS
    constexpr char PATH_SEPARATOR = '\\';
    constexpr const char* NULL_DEVICE = "NUL";
#else
    constexpr char PATH_SEPARATOR = '/';
    constexpr const char* NULL_DEVICE = "/dev/null";
#endif

//=============================================================================
// THREAD NAMING (for debugging)
//=============================================================================

/**
 * @brief Set current thread name (for debugging)
 * Note: This is a no-op on platforms where thread naming is not easily available
 */
inline void setThreadName([[maybe_unused]] const char* name) {
#ifdef CUAS_PLATFORM_WINDOWS
    #if defined(CUAS_COMPILER_MSVC) && _MSC_VER >= 1914
        // Use SetThreadDescription on Windows 10 1607+
        wchar_t wname[256];
        MultiByteToWideChar(CP_UTF8, 0, name, -1, wname, 256);
        SetThreadDescription(GetCurrentThread(), wname);
    #endif
#endif
    // On Linux/macOS, thread naming requires pthread.h which may cause include order issues
    // Skip for now - can be enabled if needed with proper include ordering
}

} // namespace platform
} // namespace tracker
} // namespace cuas

#endif // CUAS_TRACKER_CORE_PLATFORM_HPP
