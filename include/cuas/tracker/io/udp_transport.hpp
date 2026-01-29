/**
 * @file udp_transport.hpp
 * @brief UDP transport layer for detection receiving and track publishing
 * 
 * Provides non-blocking UDP sockets for real-time communication with
 * DSP subsystem and C2 system.
 * 
 * Cross-platform support: Windows and Linux/POSIX
 * 
 * @copyright Defense-grade CUAS Radar Tracker System
 */

#ifndef CUAS_TRACKER_IO_UDP_TRANSPORT_HPP
#define CUAS_TRACKER_IO_UDP_TRANSPORT_HPP

#include "../core/platform.hpp"
#include "../core/types.hpp"
#include "../core/interfaces.hpp"
#include "../core/logger.hpp"
#include "../config/config.hpp"

#include <cstring>
#include <atomic>
#include <vector>

namespace cuas {
namespace tracker {
namespace io {

//=============================================================================
// UDP SOCKET WRAPPER
//=============================================================================

/**
 * @brief RAII wrapper for UDP socket (cross-platform)
 */
class UDPSocket {
public:
    UDPSocket() : fd_(platform::INVALID_SOCKET_HANDLE) {}
    
    ~UDPSocket() {
        close();
    }
    
    // Non-copyable
    UDPSocket(const UDPSocket&) = delete;
    UDPSocket& operator=(const UDPSocket&) = delete;
    
    // Movable
    UDPSocket(UDPSocket&& other) noexcept : fd_(other.fd_) {
        other.fd_ = platform::INVALID_SOCKET_HANDLE;
    }
    
    UDPSocket& operator=(UDPSocket&& other) noexcept {
        if (this != &other) {
            close();
            fd_ = other.fd_;
            other.fd_ = platform::INVALID_SOCKET_HANDLE;
        }
        return *this;
    }
    
    /**
     * @brief Create UDP socket
     */
    bool create();
    
    /**
     * @brief Bind socket to address and port
     */
    bool bind(const std::string& ip, int port);
    
    /**
     * @brief Set socket to non-blocking mode
     */
    bool setNonBlocking() {
        if (fd_ == platform::INVALID_SOCKET_HANDLE) return false;
        return platform::setSocketNonBlocking(fd_);
    }
    
    /**
     * @brief Set receive timeout
     */
    bool setReceiveTimeout(int timeout_ms) {
        if (fd_ == platform::INVALID_SOCKET_HANDLE) return false;
        return platform::setSocketReceiveTimeout(fd_, timeout_ms);
    }
    
    /**
     * @brief Set receive buffer size
     */
    bool setReceiveBufferSize(int size) {
        if (fd_ == platform::INVALID_SOCKET_HANDLE) return false;
        return platform::setSocketReceiveBufferSize(fd_, size);
    }
    
    /**
     * @brief Enable address reuse
     */
    bool setReuseAddr() {
        if (fd_ == platform::INVALID_SOCKET_HANDLE) return false;
        return platform::setSocketReuseAddr(fd_);
    }
    
    /**
     * @brief Enable broadcast
     */
    bool setBroadcast() {
        if (fd_ == platform::INVALID_SOCKET_HANDLE) return false;
        return platform::setSocketBroadcast(fd_);
    }
    
    /**
     * @brief Receive data
     * @return Number of bytes received, or -1 on error (0 if would block)
     */
    platform::SocketRecvSize receive(void* buffer, size_t max_size, struct sockaddr_in* from_addr = nullptr);
    
    /**
     * @brief Send data to specific address
     */
    platform::SocketSendSize sendTo(const void* data, size_t size, const std::string& ip, int port);
    
    /**
     * @brief Poll for data availability
     * @return true if data available
     */
    bool poll(int timeout_ms) {
        if (fd_ == platform::INVALID_SOCKET_HANDLE) return false;
        return platform::pollSocketRead(fd_, timeout_ms) > 0;
    }
    
    /**
     * @brief Close socket
     */
    void close() {
        if (fd_ != platform::INVALID_SOCKET_HANDLE) {
            platform::closeSocket(fd_);
            fd_ = platform::INVALID_SOCKET_HANDLE;
        }
    }
    
    bool isOpen() const { return fd_ != platform::INVALID_SOCKET_HANDLE; }
    platform::SocketHandle getFd() const { return fd_; }

private:
    platform::SocketHandle fd_;
};

//=============================================================================
// DETECTION RECEIVER (FROM DSP)
//=============================================================================

/**
 * @brief UDP-based detection receiver
 */
class UDPDetectionReceiver : public IDetectionReceiver {
public:
    UDPDetectionReceiver() {
        // Initialize socket subsystem (required on Windows)
        platform::initializeSockets();
    }
    
    ~UDPDetectionReceiver() override { 
        shutdown(); 
    }
    
    bool initialize(const Topic& topic) override;
    
    bool initializeWithConfig(const std::string& ip, int port, 
                              int timeout_ms, int buffer_size);
    
    size_t receive(std::vector<Detection>& detections, size_t max_count) override;
    
    void shutdown() override;
    
    size_t getReceivedCount() const override {
        return received_count_.load(std::memory_order_relaxed);
    }

private:
    UDPSocket socket_;
    std::vector<uint8_t> receive_buffer_;
    std::atomic<bool> running_{false};
    std::atomic<size_t> received_count_{0};
};

//=============================================================================
// TRACK PUBLISHER (TO C2)
//=============================================================================

/**
 * @brief UDP-based track publisher
 */
class UDPTrackPublisher : public ITrackPublisher {
public:
    UDPTrackPublisher() {
        platform::initializeSockets();
    }
    
    ~UDPTrackPublisher() override { 
        shutdown(); 
    }
    
    bool initialize(const Topic& topic) override;
    
    bool initializeWithConfig(const std::string& ip, int port, bool broadcast = false);
    
    bool publish(const TrackMessage& track) override;
    
    bool publishBatch(const std::vector<TrackMessage>& tracks) override;
    
    void shutdown() override;
    
    size_t getPublishedCount() const override {
        return published_count_.load(std::memory_order_relaxed);
    }

private:
    UDPSocket socket_;
    std::string target_ip_;
    int target_port_ = 0;
    std::atomic<bool> running_{false};
    std::atomic<size_t> published_count_{0};
};

//=============================================================================
// DETECTION SENDER (FOR TESTING)
//=============================================================================

/**
 * @brief UDP-based detection sender for testing
 */
class UDPDetectionSender {
public:
    UDPDetectionSender() {
        platform::initializeSockets();
    }
    
    bool initialize(const std::string& ip, int port);
    
    bool send(const Detection& det, uint32_t frame_number);
    
    bool sendBatch(const std::vector<Detection>& detections, uint32_t frame_number);

private:
    UDPSocket socket_;
    std::string target_ip_;
    int target_port_ = 0;
};

/**
 * @brief UDP-based track receiver for testing/display
 */
class UDPTrackReceiver {
public:
    UDPTrackReceiver() {
        platform::initializeSockets();
    }
    
    bool initialize(const std::string& ip, int port, int timeout_ms = 100);
    
    bool receive(TrackMessage& track);
    
    size_t receiveBatch(std::vector<TrackMessage>& tracks, size_t max_count);

private:
    UDPSocket socket_;
};

} // namespace io
} // namespace tracker
} // namespace cuas

#endif // CUAS_TRACKER_IO_UDP_TRANSPORT_HPP
