/**
 * @file types.hpp
 * @brief Core data types for CUAS Radar Tracker
 * 
 * Defines fundamental data structures used throughout the tracker pipeline:
 * - Detection messages from DSP
 * - Track state vectors and covariance
 * - Track messages for C2 output
 * 
 * Cross-platform support: Windows and Linux/POSIX
 * 
 * @copyright Defense-grade CUAS Radar Tracker System
 */

#ifndef CUAS_TRACKER_CORE_TYPES_HPP
#define CUAS_TRACKER_CORE_TYPES_HPP

#include <cstdint>
#include <ctime>
#include <array>
#include <vector>
#include <chrono>
#include <string>
#include <atomic>
#include <cmath>
#include <cstring>
#include <algorithm>

// Define M_PI if not available (Windows MSVC)
#ifndef M_PI
    #define M_PI 3.14159265358979323846
#endif

namespace cuas {
namespace tracker {

//=============================================================================
// TIME DEFINITIONS
//=============================================================================

using Timestamp = std::chrono::steady_clock::time_point;
using Duration = std::chrono::steady_clock::duration;

inline double toSeconds(Duration d) {
    return std::chrono::duration<double>(d).count();
}

inline Timestamp now() {
    return std::chrono::steady_clock::now();
}

//=============================================================================
// MATHEMATICAL TYPES
//=============================================================================

/**
 * @brief 3D vector for position and velocity
 */
struct Vec3 {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
    
    Vec3() = default;
    Vec3(double x_, double y_, double z_) : x(x_), y(y_), z(z_) {}
    
    Vec3 operator+(const Vec3& o) const { return {x + o.x, y + o.y, z + o.z}; }
    Vec3 operator-(const Vec3& o) const { return {x - o.x, y - o.y, z - o.z}; }
    Vec3 operator*(double s) const { return {x * s, y * s, z * s}; }
    
    double norm() const { return std::sqrt(x*x + y*y + z*z); }
    double normSq() const { return x*x + y*y + z*z; }
    
    double dot(const Vec3& o) const { return x*o.x + y*o.y + z*o.z; }
};

/**
 * @brief 6D state vector [x, y, z, vx, vy, vz]
 */
struct StateVector {
    Vec3 position;      // meters
    Vec3 velocity;      // m/s
    
    StateVector() = default;
    StateVector(const Vec3& pos, const Vec3& vel) : position(pos), velocity(vel) {}
    
    // Convert to flat array for matrix operations
    std::array<double, 6> toArray() const {
        return {position.x, position.y, position.z, 
                velocity.x, velocity.y, velocity.z};
    }
    
    void fromArray(const std::array<double, 6>& arr) {
        position = {arr[0], arr[1], arr[2]};
        velocity = {arr[3], arr[4], arr[5]};
    }
    
    // Predict state with constant velocity model
    StateVector predictCV(double dt) const {
        return StateVector(
            position + velocity * dt,
            velocity
        );
    }
    
    // Predict state with constant acceleration model
    StateVector predictCA(double dt, const Vec3& acceleration) const {
        return StateVector(
            position + velocity * dt + acceleration * (0.5 * dt * dt),
            velocity + acceleration * dt
        );
    }
};

/**
 * @brief 6x6 covariance matrix stored in row-major order
 */
struct Covariance6x6 {
    std::array<double, 36> data{};
    
    Covariance6x6() { data.fill(0.0); }
    
    // Access element at (row, col)
    double& operator()(size_t row, size_t col) { return data[row * 6 + col]; }
    double operator()(size_t row, size_t col) const { return data[row * 6 + col]; }
    
    // Set diagonal elements
    void setDiagonal(const std::array<double, 6>& diag) {
        for (size_t i = 0; i < 6; ++i) {
            (*this)(i, i) = diag[i];
        }
    }
    
    // Get position covariance (upper-left 3x3)
    std::array<double, 9> positionCovariance() const {
        return {data[0], data[1], data[2],
                data[6], data[7], data[8],
                data[12], data[13], data[14]};
    }
    
    // Get velocity covariance (lower-right 3x3)
    std::array<double, 9> velocityCovariance() const {
        return {data[21], data[22], data[23],
                data[27], data[28], data[29],
                data[33], data[34], data[35]};
    }
    
    // Initialize with default uncertainty
    static Covariance6x6 defaultInit(double posVar = 100.0, double velVar = 25.0) {
        Covariance6x6 cov;
        cov.setDiagonal({posVar, posVar, posVar, velVar, velVar, velVar});
        return cov;
    }
};

//=============================================================================
// DETECTION MESSAGE (FROM DSP)
//=============================================================================

/**
 * @brief Raw detection from DSP subsystem
 * 
 * Contains polar coordinates and radar measurements.
 * This is the primary input to the tracker pipeline.
 */
struct Detection {
    // Timing
    uint64_t timestamp_us;          // Microseconds since epoch
    Timestamp received_time;        // Local reception time
    
    // Polar coordinates (radar frame)
    double range_m;                 // Range in meters
    double azimuth_deg;             // Azimuth in degrees [-180, 180]
    double elevation_deg;           // Elevation in degrees [-90, 90]
    double radial_velocity_mps;     // Radial velocity in m/s (positive = away)
    
    // Measurement quality
    double rcs_dbsm;                // Radar cross-section in dBsm
    double power_db;                // Received power in dB
    double snr_db;                  // Signal-to-noise ratio in dB
    
    // Source identification
    uint32_t sensor_id;             // Radar sensor identifier
    uint32_t detection_id;          // Unique detection ID within frame
    
    // Preprocessed Cartesian coordinates (filled by Preprocessing stage)
    Vec3 cartesian;                 // Cartesian position [x, y, z]
    bool cartesian_valid = false;   // Flag indicating Cartesian coords are computed
    
    // Clustering assignment (filled by Clustering stage)
    int32_t cluster_id = -1;        // -1 = noise/unassigned
    
    Detection() = default;
};

/**
 * @brief Batch of detections from a single radar frame
 */
struct DetectionFrame {
    uint64_t frame_timestamp_us;
    uint32_t sensor_id;
    uint32_t frame_number;
    std::vector<Detection> detections;
    
    DetectionFrame() = default;
};

//=============================================================================
// TRACK STATE
//=============================================================================

/**
 * @brief Track status enumeration
 */
enum class TrackStatus : uint8_t {
    TENTATIVE = 0,      // New track, awaiting confirmation
    CONFIRMED = 1,      // Confirmed track with high confidence
    COASTING = 2,       // No updates, predicting forward
    LOST = 3            // Marked for deletion
};

/**
 * @brief Target classification labels
 */
enum class Classification : uint8_t {
    UNKNOWN = 0,
    DRONE = 1,
    BIRD = 2,
    CLUTTER = 3,
    AIRCRAFT = 4,
    HELICOPTER = 5
};

inline const char* classificationToString(Classification c) {
    switch (c) {
        case Classification::UNKNOWN: return "UNKNOWN";
        case Classification::DRONE: return "DRONE";
        case Classification::BIRD: return "BIRD";
        case Classification::CLUTTER: return "CLUTTER";
        case Classification::AIRCRAFT: return "AIRCRAFT";
        case Classification::HELICOPTER: return "HELICOPTER";
        default: return "INVALID";
    }
}

inline const char* trackStatusToString(TrackStatus s) {
    switch (s) {
        case TrackStatus::TENTATIVE: return "TENTATIVE";
        case TrackStatus::CONFIRMED: return "CONFIRMED";
        case TrackStatus::COASTING: return "COASTING";
        case TrackStatus::LOST: return "LOST";
        default: return "INVALID";
    }
}

/**
 * @brief Classification result with confidence
 */
struct ClassificationResult {
    Classification label = Classification::UNKNOWN;
    double confidence = 0.0;        // [0, 1]
    
    // Per-class probabilities for ML interface
    std::array<double, 6> class_probabilities{};
    
    ClassificationResult() = default;
    ClassificationResult(Classification l, double c) : label(l), confidence(c) {}
};

/**
 * @brief Track history entry for motion analysis
 */
struct TrackHistoryEntry {
    Timestamp time;
    StateVector state;
    double speed;
    double radial_velocity;
};

/**
 * @brief Internal track representation
 * 
 * Contains full track state, covariance, classification, and metadata.
 * Used internally by the tracker for all processing.
 */
struct Track {
    // Identification
    uint64_t track_id;              // Unique track identifier
    
    // State estimation
    StateVector state;              // Current estimated state
    Covariance6x6 covariance;       // State covariance
    
    // For IMM filter
    std::vector<StateVector> model_states;          // State per model
    std::vector<Covariance6x6> model_covariances;   // Covariance per model
    std::vector<double> model_probabilities;        // Model mixing probabilities
    
    // Track management
    TrackStatus status = TrackStatus::TENTATIVE;
    uint32_t age_frames = 0;                // Total frames since initiation
    uint32_t hits = 0;                      // Number of association hits
    uint32_t misses = 0;                    // Consecutive misses (for M/N logic)
    uint32_t consecutive_misses = 0;        // Consecutive misses for coasting
    Timestamp creation_time;
    Timestamp last_update_time;
    
    // Quality metrics
    double confidence = 0.0;        // Track confidence [0, 1]
    double innovation_sq = 0.0;     // Normalized innovation squared (chi-sq)
    
    // Classification
    ClassificationResult classification;
    
    // Source tracking
    std::vector<uint32_t> sensor_sources;   // List of contributing sensors
    
    // History for classification (ring buffer style)
    std::vector<TrackHistoryEntry> history;
    static constexpr size_t MAX_HISTORY_SIZE = 100;
    
    // Threat metadata
    double min_range_m = 1e9;       // Minimum observed range
    double max_speed_mps = 0.0;     // Maximum observed speed
    bool approaching = false;       // Target is approaching
    
    Track() = default;
    
    void addHistoryEntry(const StateVector& s, double radial_vel) {
        TrackHistoryEntry entry;
        entry.time = now();
        entry.state = s;
        entry.speed = s.velocity.norm();
        entry.radial_velocity = radial_vel;
        
        if (history.size() >= MAX_HISTORY_SIZE) {
            history.erase(history.begin());
        }
        history.push_back(entry);
    }
    
    double getSpeedVariance() const {
        if (history.size() < 2) return 0.0;
        
        double mean = 0.0;
        for (const auto& h : history) mean += h.speed;
        mean /= static_cast<double>(history.size());
        
        double var = 0.0;
        for (const auto& h : history) {
            double diff = h.speed - mean;
            var += diff * diff;
        }
        return var / static_cast<double>(history.size() - 1);
    }
    
    bool isHovering(double speed_threshold = 2.0, size_t min_samples = 10) const {
        if (history.size() < min_samples) return false;
        
        double mean_speed = 0.0;
        for (const auto& h : history) mean_speed += h.speed;
        mean_speed /= static_cast<double>(history.size());
        
        return mean_speed < speed_threshold;
    }
};

//=============================================================================
// TRACK OUTPUT MESSAGE (TO C2)
//=============================================================================

/**
 * @brief Track message for C2 output
 * 
 * Serializable structure sent over UDP to the C2 system.
 * Fixed-size for efficient serialization.
 */
#pragma pack(push, 1)
struct TrackMessage {
    // Header
    uint32_t magic = 0x54524B4D;    // "TRKM"
    uint16_t version = 1;
    uint16_t message_length;
    
    // Track identification
    uint64_t track_id;
    uint64_t timestamp_us;
    
    // State vector
    double pos_x, pos_y, pos_z;     // Position [m]
    double vel_x, vel_y, vel_z;     // Velocity [m/s]
    
    // Covariance (packed diagonal + cross terms)
    double cov_pos_x, cov_pos_y, cov_pos_z;
    double cov_vel_x, cov_vel_y, cov_vel_z;
    
    // Track quality
    uint8_t status;                 // TrackStatus
    uint32_t age_frames;
    double confidence;
    
    // Classification
    uint8_t classification_label;   // Classification enum
    double classification_confidence;
    
    // Threat metadata
    double min_range_m;
    double max_speed_mps;
    uint8_t is_approaching;
    
    // Source sensors (up to 8)
    uint8_t num_sensors;
    uint32_t sensor_ids[8];
    
    // Checksum
    uint32_t crc32;
    
    TrackMessage() {
        message_length = sizeof(TrackMessage);
        std::memset(sensor_ids, 0, sizeof(sensor_ids));
    }
    
    static TrackMessage fromTrack(const Track& track);
};
#pragma pack(pop)

/**
 * @brief DSP detection message wire format
 */
#pragma pack(push, 1)
struct DetectionMessage {
    uint32_t magic = 0x44455443;    // "DETC"
    uint16_t version = 1;
    uint16_t message_length;
    
    uint64_t timestamp_us;
    uint32_t sensor_id;
    uint32_t detection_id;
    uint32_t frame_number;
    
    double range_m;
    double azimuth_deg;
    double elevation_deg;
    double radial_velocity_mps;
    double rcs_dbsm;
    double power_db;
    double snr_db;
    
    uint32_t crc32;
    
    DetectionMessage() {
        message_length = sizeof(DetectionMessage);
    }
    
    Detection toDetection() const;
    static DetectionMessage fromDetection(const Detection& det, uint32_t frame_num);
};
#pragma pack(pop)

//=============================================================================
// UTILITY FUNCTIONS
//=============================================================================

/**
 * @brief Simple CRC32 calculation
 */
inline uint32_t calculateCRC32(const void* data, size_t length) {
    const uint8_t* bytes = static_cast<const uint8_t*>(data);
    uint32_t crc = 0xFFFFFFFF;
    
    for (size_t i = 0; i < length; ++i) {
        crc ^= bytes[i];
        for (int j = 0; j < 8; ++j) {
            crc = (crc >> 1) ^ (0xEDB88320 & (~(crc & 1) + 1));
        }
    }
    
    return ~crc;
}

// Implementation of conversion functions
inline Detection DetectionMessage::toDetection() const {
    Detection det;
    det.timestamp_us = timestamp_us;
    det.received_time = now();
    det.range_m = range_m;
    det.azimuth_deg = azimuth_deg;
    det.elevation_deg = elevation_deg;
    det.radial_velocity_mps = radial_velocity_mps;
    det.rcs_dbsm = rcs_dbsm;
    det.power_db = power_db;
    det.snr_db = snr_db;
    det.sensor_id = sensor_id;
    det.detection_id = detection_id;
    return det;
}

inline DetectionMessage DetectionMessage::fromDetection(const Detection& det, uint32_t frame_num) {
    DetectionMessage msg;
    msg.timestamp_us = det.timestamp_us;
    msg.sensor_id = det.sensor_id;
    msg.detection_id = det.detection_id;
    msg.frame_number = frame_num;
    msg.range_m = det.range_m;
    msg.azimuth_deg = det.azimuth_deg;
    msg.elevation_deg = det.elevation_deg;
    msg.radial_velocity_mps = det.radial_velocity_mps;
    msg.rcs_dbsm = det.rcs_dbsm;
    msg.power_db = det.power_db;
    msg.snr_db = det.snr_db;
    
    // Calculate CRC excluding the CRC field itself
    msg.crc32 = calculateCRC32(&msg, sizeof(msg) - sizeof(msg.crc32));
    return msg;
}

inline TrackMessage TrackMessage::fromTrack(const Track& track) {
    TrackMessage msg;
    msg.track_id = track.track_id;
    msg.timestamp_us = std::chrono::duration_cast<std::chrono::microseconds>(
        track.last_update_time.time_since_epoch()).count();
    
    msg.pos_x = track.state.position.x;
    msg.pos_y = track.state.position.y;
    msg.pos_z = track.state.position.z;
    msg.vel_x = track.state.velocity.x;
    msg.vel_y = track.state.velocity.y;
    msg.vel_z = track.state.velocity.z;
    
    msg.cov_pos_x = track.covariance(0, 0);
    msg.cov_pos_y = track.covariance(1, 1);
    msg.cov_pos_z = track.covariance(2, 2);
    msg.cov_vel_x = track.covariance(3, 3);
    msg.cov_vel_y = track.covariance(4, 4);
    msg.cov_vel_z = track.covariance(5, 5);
    
    msg.status = static_cast<uint8_t>(track.status);
    msg.age_frames = track.age_frames;
    msg.confidence = track.confidence;
    
    msg.classification_label = static_cast<uint8_t>(track.classification.label);
    msg.classification_confidence = track.classification.confidence;
    
    msg.min_range_m = track.min_range_m;
    msg.max_speed_mps = track.max_speed_mps;
    msg.is_approaching = track.approaching ? 1 : 0;
    
    msg.num_sensors = static_cast<uint8_t>((std::min)(track.sensor_sources.size(), size_t(8)));
    for (size_t i = 0; i < msg.num_sensors; ++i) {
        msg.sensor_ids[i] = track.sensor_sources[i];
    }
    
    // Calculate CRC
    msg.crc32 = calculateCRC32(&msg, sizeof(msg) - sizeof(msg.crc32));
    return msg;
}

} // namespace tracker
} // namespace cuas

#endif // CUAS_TRACKER_CORE_TYPES_HPP
