/**
 * @file preprocessing.cpp
 * @brief Detection preprocessing implementation
 * 
 * @copyright Defense-grade CUAS Radar Tracker System
 */

#include <cuas/tracker/pipeline/preprocessing.hpp>

namespace cuas {
namespace tracker {
namespace pipeline {

//=============================================================================
// PREPROCESSOR IMPLEMENTATION
//=============================================================================

bool Preprocessor::initialize(const TrackerConfig& config) {
    config_ = config.preprocessing;
    LOG_INFO("Preprocessor initialized with SNR threshold: ", config_.min_snr_db, " dB");
    return true;
}

size_t Preprocessor::processDetections(std::vector<Detection>& detections) {
    auto start_time = now();
    
    size_t valid_count = 0;
    
    for (auto& det : detections) {
        // Apply gating
        if (!passesGating(det)) {
            det.cluster_id = -2;  // Mark as gated out
            continue;
        }
        
        // Convert coordinates
        if (config_.enable_coordinate_conversion) {
            convertToCartesian(det);
        }
        
        // Normalize timestamp
        if (config_.normalize_timestamps) {
            normalizeTimestamp(det);
        }
        
        det.cluster_id = -1;  // Mark as valid, unassigned
        ++valid_count;
    }
    
    // Remove gated detections
    detections.erase(
        std::remove_if(detections.begin(), detections.end(),
                      [](const Detection& d) { return d.cluster_id == -2; }),
        detections.end()
    );
    
    auto end_time = now();
    last_processing_time_ms_ = toSeconds(end_time - start_time) * 1000.0;
    
    LOG_DEBUG("Preprocessor: ", valid_count, "/", detections.size(), " detections passed gating");
    
    return valid_count;
}

void Preprocessor::convertToCartesian(Detection& det) {
    // Convert angles to radians
    const double deg2rad = M_PI / 180.0;
    double az_rad = det.azimuth_deg * deg2rad;
    double el_rad = det.elevation_deg * deg2rad;
    double r = det.range_m;
    
    // Spherical to Cartesian conversion
    // In radar coordinates:
    //   x = r * cos(el) * sin(az)  [East]
    //   y = r * cos(el) * cos(az)  [North]
    //   z = r * sin(el)            [Up]
    double cos_el = std::cos(el_rad);
    
    det.cartesian.x = r * cos_el * std::sin(az_rad);
    det.cartesian.y = r * cos_el * std::cos(az_rad);
    det.cartesian.z = r * std::sin(el_rad);
    det.cartesian_valid = true;
}

void Preprocessor::convertToPolar(const Vec3& cartesian, double& range, 
                                  double& azimuth_deg, double& elevation_deg) {
    range = cartesian.norm();
    
    if (range < 1e-6) {
        azimuth_deg = 0.0;
        elevation_deg = 0.0;
        return;
    }
    
    const double rad2deg = 180.0 / M_PI;
    
    // Azimuth: angle from North (Y-axis) in XY plane
    azimuth_deg = std::atan2(cartesian.x, cartesian.y) * rad2deg;
    
    // Elevation: angle from XY plane
    double horizontal_range = std::sqrt(cartesian.x * cartesian.x + 
                                       cartesian.y * cartesian.y);
    elevation_deg = std::atan2(cartesian.z, horizontal_range) * rad2deg;
}

bool Preprocessor::passesGating(const Detection& det) const {
    // SNR gating
    if (det.snr_db < config_.min_snr_db) {
        return false;
    }
    
    // Range gating
    if (det.range_m < config_.min_range_m || det.range_m > config_.max_range_m) {
        return false;
    }
    
    // Elevation gating
    if (det.elevation_deg < config_.min_elevation_deg || 
        det.elevation_deg > config_.max_elevation_deg) {
        return false;
    }
    
    // Timestamp age gating
    if (config_.max_timestamp_age_s > 0) {
        double age_s = toSeconds(now() - det.received_time);
        if (age_s > config_.max_timestamp_age_s) {
            return false;
        }
    }
    
    return true;
}

void Preprocessor::normalizeTimestamp(Detection& det) {
    // Convert to system time if needed
    // For now, just ensure received_time is set
    if (det.received_time == Timestamp{}) {
        det.received_time = now();
    }
}

//=============================================================================
// MEASUREMENT NOISE CALCULATOR IMPLEMENTATION
//=============================================================================

void MeasurementNoiseCalculator::initialize(const FilterConfig& config) {
    sigma_range_ = config.measurement_noise_range;
    sigma_azimuth_rad_ = config.measurement_noise_azimuth * M_PI / 180.0;
    sigma_elevation_rad_ = config.measurement_noise_elevation * M_PI / 180.0;
}

math::Mat3 MeasurementNoiseCalculator::computeNoise(const Detection& det) const {
    double r = det.range_m;
    
    // Variances in spherical coordinates
    double var_r = sigma_range_ * sigma_range_;
    double var_az = (r * sigma_azimuth_rad_) * (r * sigma_azimuth_rad_);
    double var_el = (r * sigma_elevation_rad_) * (r * sigma_elevation_rad_);
    
    // For simplicity, use diagonal approximation in Cartesian
    // More accurate: transform the covariance through the Jacobian
    math::Mat3 R;
    
    // Approximate cross-track and vertical errors
    double cos_el = std::cos(det.elevation_deg * M_PI / 180.0);
    
    // Mix range and angular uncertainties
    // Range error projects mostly along the line of sight
    // Angular errors project perpendicular to LOS
    R(0, 0) = var_r * 0.5 + var_az * cos_el * cos_el;  // X (East)
    R(1, 1) = var_r * 0.5 + var_az * cos_el * cos_el;  // Y (North)
    R(2, 2) = var_r * 0.1 + var_el;                     // Z (Up)
    
    // Ensure minimum noise
    const double min_var = 1.0;  // 1 meter minimum std dev
    R(0, 0) = std::max(R(0, 0), min_var);
    R(1, 1) = std::max(R(1, 1), min_var);
    R(2, 2) = std::max(R(2, 2), min_var);
    
    return R;
}

math::Mat3 MeasurementNoiseCalculator::getFixedNoise() const {
    math::Mat3 R;
    R(0, 0) = sigma_range_ * sigma_range_;
    R(1, 1) = R(0, 0);
    R(2, 2) = R(0, 0);
    return R;
}

} // namespace pipeline
} // namespace tracker
} // namespace cuas
