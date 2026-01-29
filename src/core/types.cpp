/**
 * @file types.cpp
 * @brief Implementation of core data types functions
 * 
 * @copyright Defense-grade CUAS Radar Tracker System
 */

#include <cuas/tracker/core/types.hpp>

namespace cuas {
namespace tracker {

//=============================================================================
// STRING CONVERSION FUNCTIONS
//=============================================================================

const char* classificationToString(Classification c) {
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

const char* trackStatusToString(TrackStatus s) {
    switch (s) {
        case TrackStatus::TENTATIVE: return "TENTATIVE";
        case TrackStatus::CONFIRMED: return "CONFIRMED";
        case TrackStatus::COASTING: return "COASTING";
        case TrackStatus::LOST: return "LOST";
        default: return "INVALID";
    }
}

//=============================================================================
// CRC32 CALCULATION
//=============================================================================

uint32_t calculateCRC32(const void* data, size_t length) {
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

//=============================================================================
// MESSAGE CONVERSION IMPLEMENTATIONS
//=============================================================================

Detection DetectionMessage::toDetection() const {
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

DetectionMessage DetectionMessage::fromDetection(const Detection& det, uint32_t frame_num) {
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

TrackMessage TrackMessage::fromTrack(const Track& track) {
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
