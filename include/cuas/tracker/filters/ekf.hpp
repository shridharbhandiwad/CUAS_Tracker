/**
 * @file ekf.hpp
 * @brief Extended Kalman Filter implementation
 * 
 * Standard EKF for linear state dynamics with position measurements.
 * Uses constant velocity (CV) motion model with 6-state vector.
 * 
 * State vector: [x, y, z, vx, vy, vz]
 * Measurement: [x, y, z] (Cartesian position)
 * 
 * @copyright Defense-grade CUAS Radar Tracker System
 */

#ifndef CUAS_TRACKER_FILTERS_EKF_HPP
#define CUAS_TRACKER_FILTERS_EKF_HPP

#include "../core/types.hpp"
#include "../core/interfaces.hpp"
#include "../core/matrix.hpp"
#include "../core/logger.hpp"

#include <cmath>
#include <algorithm>

namespace cuas {
namespace tracker {
namespace filters {

/**
 * @brief Extended Kalman Filter for 6-state tracking
 */
class EKF : public IFilter {
public:
    EKF() = default;
    ~EKF() override = default;
    
    FilterType getType() const override { return FilterType::EKF; }
    
    /**
     * @brief Initialize filter with state and covariance
     */
    void initialize(const StateVector& state, const Covariance6x6& covariance) override;
    
    /**
     * @brief Predict state forward using constant velocity model
     */
    void predict(double dt) override;
    
    /**
     * @brief Update state with position measurement
     * @return Normalized innovation squared (chi-squared statistic)
     */
    double update(const Vec3& measurement, const math::Mat3& measurement_noise) override;
    
    StateVector getState() const override;
    
    Covariance6x6 getCovariance() const override;
    
    std::unique_ptr<IFilter> clone() const override;
    
    std::pair<Vec3, math::Mat3> getPredictedMeasurement() const override;
    
    double mahalanobisDistance(const Vec3& measurement, 
                               const math::Mat3& measurement_noise) const override;
    
    /**
     * @brief Set process noise acceleration (m/s^2)
     */
    void setProcessNoise(double accel_noise);
    
    /**
     * @brief Get internal state vector
     */
    const math::Vec6& getStateVector() const { return x_; }
    
    /**
     * @brief Get internal covariance matrix
     */
    const math::Mat6& getCovarianceMatrix() const { return P_; }

private:
    math::Vec6 x_;              // State vector
    math::Mat6 P_;              // State covariance
    double process_noise_accel_ = 2.0;  // Process noise intensity (m/s^2)
    bool initialized_ = false;
};

} // namespace filters
} // namespace tracker
} // namespace cuas

#endif // CUAS_TRACKER_FILTERS_EKF_HPP
