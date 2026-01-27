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
    void initialize(const StateVector& state, const Covariance6x6& covariance) override {
        // Convert to internal matrix representation
        auto arr = state.toArray();
        for (size_t i = 0; i < 6; ++i) {
            x_(i, 0) = arr[i];
        }
        
        for (size_t i = 0; i < 6; ++i) {
            for (size_t j = 0; j < 6; ++j) {
                P_(i, j) = covariance(i, j);
            }
        }
        
        initialized_ = true;
    }
    
    /**
     * @brief Predict state forward using constant velocity model
     * 
     * State transition:
     *   x(k+1) = F * x(k) + w
     * 
     * Where F is the CV state transition matrix and w is process noise.
     */
    void predict(double dt) override {
        if (!initialized_) return;
        
        // State transition matrix (constant velocity)
        math::Mat6 F = math::createCVTransitionMatrix(dt);
        
        // Process noise covariance
        math::Mat6 Q = math::createCVProcessNoise(dt, process_noise_accel_);
        
        // Predicted state: x_pred = F * x
        x_ = F * x_;
        
        // Predicted covariance: P_pred = F * P * F' + Q
        P_ = F * P_ * F.transpose() + Q;
        
        // Ensure symmetry and positive definiteness
        P_.makeSymmetric();
        P_.ensurePositiveSemiDefinite();
    }
    
    /**
     * @brief Update state with position measurement
     * 
     * Measurement model:
     *   z = H * x + v
     * 
     * Where H is the measurement matrix and v is measurement noise.
     * 
     * @return Normalized innovation squared (chi-squared statistic)
     */
    double update(const Vec3& measurement, const math::Mat3& measurement_noise) override {
        if (!initialized_) return 1e10;
        
        // Measurement matrix (position only)
        math::Mat3x6 H = math::createPositionMeasurementMatrix();
        
        // Measurement vector
        math::Vec3M z;
        z(0, 0) = measurement.x;
        z(1, 0) = measurement.y;
        z(2, 0) = measurement.z;
        
        // Innovation (measurement residual)
        //   y = z - H * x
        math::Vec3M predicted_z = H * x_;
        math::Vec3M y = z - predicted_z;
        
        // Innovation covariance
        //   S = H * P * H' + R
        math::Mat3 S = H * P_ * H.transpose() + measurement_noise;
        
        // Kalman gain
        //   K = P * H' * S^-1
        math::Mat3 S_inv = math::invert3x3(S);
        math::Mat6x3 K = P_ * H.transpose() * S_inv;
        
        // Updated state
        //   x = x + K * y
        x_ = x_ + K * y;
        
        // Updated covariance (Joseph form for numerical stability)
        //   P = (I - K*H) * P * (I - K*H)' + K * R * K'
        math::Mat6 I = math::Mat6::identity();
        math::Mat6 IKH = I - K * H;
        P_ = IKH * P_ * IKH.transpose() + K * measurement_noise * K.transpose();
        
        // Ensure symmetry and positive definiteness
        P_.makeSymmetric();
        P_.ensurePositiveSemiDefinite();
        
        // Compute normalized innovation squared (NIS)
        // NIS = y' * S^-1 * y
        double nis = math::mahalanobisDistanceSq(y, S_inv);
        
        return nis;
    }
    
    StateVector getState() const override {
        StateVector state;
        state.position.x = x_(0, 0);
        state.position.y = x_(1, 0);
        state.position.z = x_(2, 0);
        state.velocity.x = x_(3, 0);
        state.velocity.y = x_(4, 0);
        state.velocity.z = x_(5, 0);
        return state;
    }
    
    Covariance6x6 getCovariance() const override {
        Covariance6x6 cov;
        for (size_t i = 0; i < 6; ++i) {
            for (size_t j = 0; j < 6; ++j) {
                cov(i, j) = P_(i, j);
            }
        }
        return cov;
    }
    
    std::unique_ptr<IFilter> clone() const override {
        auto ekf = std::make_unique<EKF>();
        ekf->x_ = x_;
        ekf->P_ = P_;
        ekf->process_noise_accel_ = process_noise_accel_;
        ekf->initialized_ = initialized_;
        return ekf;
    }
    
    std::pair<Vec3, math::Mat3> getPredictedMeasurement() const override {
        Vec3 pred_z;
        pred_z.x = x_(0, 0);
        pred_z.y = x_(1, 0);
        pred_z.z = x_(2, 0);
        
        // Innovation covariance is position part of state covariance
        math::Mat3 S;
        for (size_t i = 0; i < 3; ++i) {
            for (size_t j = 0; j < 3; ++j) {
                S(i, j) = P_(i, j);
            }
        }
        
        return {pred_z, S};
    }
    
    double mahalanobisDistance(const Vec3& measurement, 
                               const math::Mat3& measurement_noise) const override {
        if (!initialized_) return 1e10;
        
        // Measurement matrix
        math::Mat3x6 H = math::createPositionMeasurementMatrix();
        
        // Innovation
        math::Vec3M y;
        y(0, 0) = measurement.x - x_(0, 0);
        y(1, 0) = measurement.y - x_(1, 0);
        y(2, 0) = measurement.z - x_(2, 0);
        
        // Innovation covariance
        math::Mat3 S = H * P_ * H.transpose() + measurement_noise;
        math::Mat3 S_inv = math::invert3x3(S);
        
        return math::mahalanobisDistanceSq(y, S_inv);
    }
    
    /**
     * @brief Set process noise acceleration (m/s^2)
     */
    void setProcessNoise(double accel_noise) {
        process_noise_accel_ = accel_noise;
    }
    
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
