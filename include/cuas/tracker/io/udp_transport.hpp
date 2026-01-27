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
    bool create() {
        fd_ = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
        if (fd_ == platform::INVALID_SOCKET_HANDLE) {
            int err = platform::getSocketError();
            LOG_ERROR("Failed to create UDP socket: ", platform::getSocketErrorMessage(err));
            return false;
        }
        return true;
    }
    
    /**
     * @brief Bind socket to address and port
     */
    bool bind(const std::string& ip, int port) {
        if (fd_ == platform::INVALID_SOCKET_HANDLE) return false;
        
        struct sockaddr_in addr{};
        addr.sin_family = AF_INET;
        addr.sin_port = htons(static_cast<uint16_t>(port));
        
        if (ip == "0.0.0.0" || ip.empty()) {
            addr.sin_addr.s_addr = INADDR_ANY;
        } else {
            if (inet_pton(AF_INET, ip.c_str(), &addr.sin_addr) != 1) {
                LOG_ERROR("Invalid IP address: ", ip);
                return false;
            }
        }
        
        if (::bind(fd_, reinterpret_cast<struct sockaddr*>(&addr), sizeof(addr)) == platform::SOCKET_ERROR_CODE) {
            int err = platform::getSocketError();
            LOG_ERROR("Failed to bind UDP socket to ", ip, ":", port, " - ", platform::getSocketErrorMessage(err));
            return false;
        }
        
        LOG_INFO("UDP socket bound to ", ip, ":", port);
        return true;
    }
    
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
    platform::SocketRecvSize receive(void* buffer, size_t max_size, struct sockaddr_in* from_addr = nullptr) {
        if (fd_ == platform::INVALID_SOCKET_HANDLE) return -1;
        
        platform::SocketLength addr_len = sizeof(struct sockaddr_in);
        
#ifdef CUAS_PLATFORM_WINDOWS
        platform::SocketRecvSize received = recvfrom(fd_, 
                                                      static_cast<char*>(buffer), 
                                                      static_cast<int>(max_size), 
                                                      0,
                                                      reinterpret_cast<struct sockaddr*>(from_addr),
                                                      from_addr ? &addr_len : nullptr);
#else
        platform::SocketRecvSize received = recvfrom(fd_, 
                                                      buffer, 
                                                      max_size, 
                                                      0,
                                                      reinterpret_cast<struct sockaddr*>(from_addr),
                                                      from_addr ? &addr_len : nullptr);
#endif
        
        if (received < 0) {
            int err = platform::getSocketError();
            if (platform::isWouldBlockError(err)) {
                return 0;  // No data available
            }
            return -1;  // Error
        }
        
        return received;
    }
    
    /**
     * @brief Send data to specific address
     */
    platform::SocketSendSize sendTo(const void* data, size_t size, const std::string& ip, int port) {
        if (fd_ == platform::INVALID_SOCKET_HANDLE) return -1;
        
        struct sockaddr_in addr{};
        addr.sin_family = AF_INET;
        addr.sin_port = htons(static_cast<uint16_t>(port));
        
        if (inet_pton(AF_INET, ip.c_str(), &addr.sin_addr) != 1) {
            return -1;
        }
        
#ifdef CUAS_PLATFORM_WINDOWS
        return sendto(fd_, 
                      static_cast<const char*>(data), 
                      static_cast<int>(size), 
                      0,
                      reinterpret_cast<struct sockaddr*>(&addr), 
                      sizeof(addr));
#else
        return sendto(fd_, 
                      data, 
                      size, 
                      0,
                      reinterpret_cast<struct sockaddr*>(&addr), 
                      sizeof(addr));
#endif
    }
    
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
    
    bool initialize(const Topic& topic) override {
        // Parse address from topic name (format: "udp://ip:port")
        std::string ip = "0.0.0.0";
        int port = 5000;
        
        // Simple parsing - in production, use proper URI parsing
        if (topic.name.find("udp://") == 0) {
            std::string addr = topic.name.substr(6);
            size_t colon = addr.find(':');
            if (colon != std::string::npos) {
                ip = addr.substr(0, colon);
                port = std::stoi(addr.substr(colon + 1));
            }
        }
        
        return initializeWithConfig(ip, port, 100, 65536);
    }
    
    bool initializeWithConfig(const std::string& ip, int port, 
                              int timeout_ms, int buffer_size) {
        if (!socket_.create()) return false;
        
        socket_.setReuseAddr();
        socket_.setReceiveBufferSize(buffer_size);
        socket_.setReceiveTimeout(timeout_ms);
        socket_.setNonBlocking();
        
        if (!socket_.bind(ip, port)) {
            return false;
        }
        
        receive_buffer_.resize(buffer_size);
        running_ = true;
        
        LOG_INFO("Detection receiver initialized on ", ip, ":", port);
        return true;
    }
    
    size_t receive(std::vector<Detection>& detections, size_t max_count) override {
        if (!running_) return 0;
        
        size_t count = 0;
        
        while (count < max_count) {
            struct sockaddr_in from_addr;
            platform::SocketRecvSize received = socket_.receive(receive_buffer_.data(), 
                                                                receive_buffer_.size(),
                                                                &from_addr);
            
            if (received <= 0) break;
            
            // Validate message
            if (static_cast<size_t>(received) < sizeof(DetectionMessage)) {
                LOG_WARN("Received undersized detection message: ", received, " bytes");
                continue;
            }
            
            const DetectionMessage* msg = 
                reinterpret_cast<const DetectionMessage*>(receive_buffer_.data());
            
            // Verify magic number
            if (msg->magic != 0x44455443) {  // "DETC"
                LOG_WARN("Invalid detection message magic: ", std::hex, msg->magic);
                continue;
            }
            
            // Verify CRC
            uint32_t expected_crc = calculateCRC32(msg, sizeof(*msg) - sizeof(msg->crc32));
            if (msg->crc32 != expected_crc) {
                LOG_WARN("Detection message CRC mismatch");
                continue;
            }
            
            // Convert to Detection struct
            Detection det = msg->toDetection();
            detections.push_back(std::move(det));
            
            ++count;
            received_count_.fetch_add(1, std::memory_order_relaxed);
        }
        
        return count;
    }
    
    void shutdown() override {
        running_ = false;
        socket_.close();
        LOG_INFO("Detection receiver shut down");
    }
    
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
    
    bool initialize(const Topic& topic) override {
        // Parse address from topic name (format: "udp://ip:port")
        std::string ip = "127.0.0.1";
        int port = 5001;
        
        if (topic.name.find("udp://") == 0) {
            std::string addr = topic.name.substr(6);
            size_t colon = addr.find(':');
            if (colon != std::string::npos) {
                ip = addr.substr(0, colon);
                port = std::stoi(addr.substr(colon + 1));
            }
        }
        
        return initializeWithConfig(ip, port);
    }
    
    bool initializeWithConfig(const std::string& ip, int port, bool broadcast = false) {
        if (!socket_.create()) return false;
        
        if (broadcast) {
            socket_.setBroadcast();
        }
        
        target_ip_ = ip;
        target_port_ = port;
        running_ = true;
        
        LOG_INFO("Track publisher initialized, target: ", ip, ":", port);
        return true;
    }
    
    bool publish(const TrackMessage& track) override {
        if (!running_) return false;
        
        platform::SocketSendSize sent = socket_.sendTo(&track, sizeof(track), target_ip_, target_port_);
        
        if (sent == static_cast<platform::SocketSendSize>(sizeof(track))) {
            published_count_.fetch_add(1, std::memory_order_relaxed);
            return true;
        }
        
        LOG_WARN("Failed to publish track, sent ", sent, " of ", sizeof(track), " bytes");
        return false;
    }
    
    bool publishBatch(const std::vector<TrackMessage>& tracks) override {
        bool success = true;
        for (const auto& track : tracks) {
            if (!publish(track)) {
                success = false;
            }
        }
        return success;
    }
    
    void shutdown() override {
        running_ = false;
        socket_.close();
        LOG_INFO("Track publisher shut down");
    }
    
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
    
    bool initialize(const std::string& ip, int port) {
        if (!socket_.create()) return false;
        target_ip_ = ip;
        target_port_ = port;
        return true;
    }
    
    bool send(const Detection& det, uint32_t frame_number) {
        DetectionMessage msg = DetectionMessage::fromDetection(det, frame_number);
        platform::SocketSendSize sent = socket_.sendTo(&msg, sizeof(msg), target_ip_, target_port_);
        return sent == static_cast<platform::SocketSendSize>(sizeof(msg));
    }
    
    bool sendBatch(const std::vector<Detection>& detections, uint32_t frame_number) {
        bool success = true;
        for (const auto& det : detections) {
            if (!send(det, frame_number)) {
                success = false;
            }
        }
        return success;
    }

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
    
    bool initialize(const std::string& ip, int port, int timeout_ms = 100) {
        if (!socket_.create()) return false;
        
        socket_.setReuseAddr();
        socket_.setReceiveTimeout(timeout_ms);
        socket_.setNonBlocking();
        
        return socket_.bind(ip, port);
    }
    
    bool receive(TrackMessage& track) {
        platform::SocketRecvSize received = socket_.receive(&track, sizeof(track));
        
        if (received < static_cast<platform::SocketRecvSize>(sizeof(track))) {
            return false;
        }
        
        // Verify magic
        if (track.magic != 0x54524B4D) {  // "TRKM"
            return false;
        }
        
        // Verify CRC
        uint32_t expected_crc = calculateCRC32(&track, sizeof(track) - sizeof(track.crc32));
        return track.crc32 == expected_crc;
    }
    
    size_t receiveBatch(std::vector<TrackMessage>& tracks, size_t max_count) {
        size_t count = 0;
        TrackMessage track;
        
        while (count < max_count && receive(track)) {
            tracks.push_back(track);
            ++count;
        }
        
        return count;
    }

private:
    UDPSocket socket_;
};

} // namespace io
} // namespace tracker
} // namespace cuas

#endif // CUAS_TRACKER_IO_UDP_TRANSPORT_HPP
