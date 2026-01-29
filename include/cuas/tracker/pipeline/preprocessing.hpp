/**
 * @file preprocessing.hpp
 * @brief Detection preprocessing: coordinate conversion and gating
 * 
 * Transforms raw radar detections from polar to Cartesian coordinates,
 * applies quality gating, and normalizes timestamps.
 * 
 * @copyright Defense-grade CUAS Radar Tracker System
 */

#ifndef CUAS_TRACKER_PIPELINE_PREPROCESSING_HPP
#define CUAS_TRACKER_PIPELINE_PREPROCESSING_HPP

#include "../core/types.hpp"
#include "../core/interfaces.hpp"
#include "../core/logger.hpp"
#include "../config/config.hpp"

#include <cmath>
#include <vector>
#include <algorithm>

namespace cuas {
namespace tracker {
namespace pipeline {

/**
 * @brief Detection preprocessing stage
 * 
 * Performs:
 * 1. SNR and range gating
 * 2. Polar to Cartesian coordinate conversion
 * 3. Timestamp normalization
 * 4. Sensor-specific calibration (extensible)
 */
class Preprocessor : public IPipelineStage {
public:
    Preprocessor() = default;
    ~Preprocessor() override = default;
    
    std::string getName() const override { return "Preprocessor"; }
    
    bool initialize(const TrackerConfig& config) override;
    
    void process() override {
        // Process is called externally with detection vector
    }
    
    void reset() override {
        last_processing_time_ms_ = 0.0;
    }
    
    double getLastProcessingTimeMs() const override {
        return last_processing_time_ms_;
    }
    
    /**
     * @brief Process a batch of detections
     * 
     * @param detections Input detections (modified in place)
     * @return Number of valid detections after gating
     */
    size_t processDetections(std::vector<Detection>& detections);
    
    /**
     * @brief Convert single detection to Cartesian coordinates
     * 
     * Radar coordinate system (ENU - East-North-Up):
     * - X: East (positive azimuth direction from North)
     * - Y: North (0 azimuth)
     * - Z: Up (positive elevation)
     */
    void convertToCartesian(Detection& det);
    
    /**
     * @brief Convert Cartesian back to polar (for display/debugging)
     */
    static void convertToPolar(const Vec3& cartesian, double& range, 
                               double& azimuth_deg, double& elevation_deg);

private:
    PreprocessingConfig config_;
    double last_processing_time_ms_ = 0.0;
    
    /**
     * @brief Check if detection passes quality gates
     */
    bool passesGating(const Detection& det) const;
    
    /**
     * @brief Normalize detection timestamp
     */
    void normalizeTimestamp(Detection& det);
};

/**
 * @brief Measurement noise calculator based on range
 * 
 * Computes measurement noise covariance based on radar characteristics
 * and current range.
 */
class MeasurementNoiseCalculator {
public:
    MeasurementNoiseCalculator() = default;
    
    void initialize(const FilterConfig& config);
    
    /**
     * @brief Compute measurement noise covariance in Cartesian coordinates
     * 
     * The measurement noise in Cartesian space depends on the detection's
     * position (range-dependent angular uncertainty).
     * 
     * @param det Detection with valid Cartesian coordinates
     * @return 3x3 measurement noise covariance matrix
     */
    math::Mat3 computeNoise(const Detection& det) const;
    
    /**
     * @brief Get fixed measurement noise (for simpler filters)
     */
    math::Mat3 getFixedNoise() const;

private:
    double sigma_range_ = 5.0;
    double sigma_azimuth_rad_ = 0.5 * M_PI / 180.0;
    double sigma_elevation_rad_ = 0.5 * M_PI / 180.0;
};

} // namespace pipeline
} // namespace tracker
} // namespace cuas

#endif // CUAS_TRACKER_PIPELINE_PREPROCESSING_HPP
