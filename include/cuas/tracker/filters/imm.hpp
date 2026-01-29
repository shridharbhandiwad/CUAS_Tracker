/**
 * @file imm.hpp
 * @brief Interacting Multiple Model (IMM) filter implementation
 * 
 * IMM filter combining Constant Velocity (CV) and Constant Acceleration (CA)
 * motion models for maneuvering target tracking.
 * 
 * The IMM algorithm:
 * 1. Mixing: Combine model states based on transition probabilities
 * 2. Filtering: Run individual filters (CV, CA)
 * 3. Update: Compute model likelihoods and update model probabilities
 * 4. Combination: Merge model outputs for final state estimate
 * 
 * @copyright Defense-grade CUAS Radar Tracker System
 */

#ifndef CUAS_TRACKER_FILTERS_IMM_HPP
#define CUAS_TRACKER_FILTERS_IMM_HPP

#include "../core/types.hpp"
#include "../core/interfaces.hpp"
#include "../core/matrix.hpp"
#include "../core/logger.hpp"
#include "ekf.hpp"

#include <cmath>
#include <array>
#include <algorithm>
#include <numeric>

namespace cuas {
namespace tracker {
namespace filters {

/**
 * @brief Motion model types for IMM
 */
enum class MotionModel {
    CV = 0,     // Constant Velocity
    CA = 1      // Constant Acceleration
};

/**
 * @brief Constant Acceleration EKF variant
 * 
 * Uses a 9-state vector: [x, y, z, vx, vy, vz, ax, ay, az]
 * For simplicity, we use 6-state with higher process noise
 */
class CAEKF : public EKF {
public:
    CAEKF() {
        setProcessNoise(10.0);  // Higher process noise for maneuvering
    }
};

/**
 * @brief Interacting Multiple Model Filter
 * 
 * Combines CV and CA models for robust maneuvering target tracking.
 */
class IMMFilter : public IFilter {
public:
    static constexpr int NUM_MODELS = 2;
    
    IMMFilter();
    ~IMMFilter() override = default;
    
    FilterType getType() const override { return FilterType::IMM; }
    
    void initialize(const StateVector& state, const Covariance6x6& covariance) override;
    void predict(double dt) override;
    double update(const Vec3& measurement, const math::Mat3& measurement_noise) override;
    StateVector getState() const override;
    Covariance6x6 getCovariance() const override;
    std::unique_ptr<IFilter> clone() const override;
    std::pair<Vec3, math::Mat3> getPredictedMeasurement() const override;
    double mahalanobisDistance(const Vec3& measurement, 
                               const math::Mat3& measurement_noise) const override;
    
    /**
     * @brief Get current model probabilities
     */
    const std::array<double, NUM_MODELS>& getModelProbabilities() const {
        return mu_;
    }
    
    /**
     * @brief Get probability of maneuvering (CA model)
     */
    double getManeuveringProbability() const {
        return mu_[1];
    }
    
    /**
     * @brief Set transition probability matrix
     */
    void setTransitionMatrix(const std::array<std::array<double, NUM_MODELS>, NUM_MODELS>& tpm);

private:
    std::array<std::unique_ptr<EKF>, NUM_MODELS> models_;
    std::array<double, NUM_MODELS> mu_;     // Model probabilities
    std::array<std::array<double, NUM_MODELS>, NUM_MODELS> tpm_;  // Transition probabilities
    bool initialized_ = false;
    
    void mixing();
    void updateModelProbabilities(const std::array<double, NUM_MODELS>& likelihoods);
};

} // namespace filters
} // namespace tracker
} // namespace cuas

#endif // CUAS_TRACKER_FILTERS_IMM_HPP
