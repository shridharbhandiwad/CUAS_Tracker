/**
 * @file ekf.cpp
 * @brief Extended Kalman Filter implementation
 * 
 * @copyright Defense-grade CUAS Radar Tracker System
 */

#include <cuas/tracker/filters/ekf.hpp>

namespace cuas {
namespace tracker {
namespace filters {

void EKF::initialize(const StateVector& state, const Covariance6x6& covariance) {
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

void EKF::predict(double dt) {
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

double EKF::update(const Vec3& measurement, const math::Mat3& measurement_noise) {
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

StateVector EKF::getState() const {
    StateVector state;
    state.position.x = x_(0, 0);
    state.position.y = x_(1, 0);
    state.position.z = x_(2, 0);
    state.velocity.x = x_(3, 0);
    state.velocity.y = x_(4, 0);
    state.velocity.z = x_(5, 0);
    return state;
}

Covariance6x6 EKF::getCovariance() const {
    Covariance6x6 cov;
    for (size_t i = 0; i < 6; ++i) {
        for (size_t j = 0; j < 6; ++j) {
            cov(i, j) = P_(i, j);
        }
    }
    return cov;
}

std::unique_ptr<IFilter> EKF::clone() const {
    auto ekf = std::make_unique<EKF>();
    ekf->x_ = x_;
    ekf->P_ = P_;
    ekf->process_noise_accel_ = process_noise_accel_;
    ekf->initialized_ = initialized_;
    return ekf;
}

std::pair<Vec3, math::Mat3> EKF::getPredictedMeasurement() const {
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

double EKF::mahalanobisDistance(const Vec3& measurement, 
                                const math::Mat3& measurement_noise) const {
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

void EKF::setProcessNoise(double accel_noise) {
    process_noise_accel_ = accel_noise;
}

} // namespace filters
} // namespace tracker
} // namespace cuas
