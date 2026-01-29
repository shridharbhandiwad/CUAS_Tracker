/**
 * @file particle_filter.hpp
 * @brief Particle Filter (Sequential Monte Carlo) implementation
 * 
 * Particle filter for non-linear/non-Gaussian state estimation.
 * Uses systematic resampling and roughening to prevent degeneracy.
 * 
 * State vector: [x, y, z, vx, vy, vz]
 * 
 * @copyright Defense-grade CUAS Radar Tracker System
 */

#ifndef CUAS_TRACKER_FILTERS_PARTICLE_FILTER_HPP
#define CUAS_TRACKER_FILTERS_PARTICLE_FILTER_HPP

#include "../core/types.hpp"
#include "../core/interfaces.hpp"
#include "../core/matrix.hpp"
#include "../core/logger.hpp"

#include <vector>
#include <random>
#include <algorithm>
#include <numeric>
#include <cmath>

namespace cuas {
namespace tracker {
namespace filters {

/**
 * @brief Single particle representation
 */
struct Particle {
    std::array<double, 6> state{};  // [x, y, z, vx, vy, vz]
    double weight = 0.0;
    
    Particle() = default;
    Particle(const StateVector& s, double w = 1.0) {
        state = s.toArray();
        weight = w;
    }
    
    StateVector toStateVector() const {
        StateVector sv;
        sv.fromArray(state);
        return sv;
    }
};

/**
 * @brief Particle Filter implementation
 */
class ParticleFilter : public IFilter {
public:
    explicit ParticleFilter(int num_particles = 100);
    ~ParticleFilter() override = default;
    
    FilterType getType() const override { return FilterType::PF; }
    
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
     * @brief Set number of particles
     */
    void setNumParticles(int n);
    
    /**
     * @brief Set process noise
     */
    void setProcessNoise(double accel_noise);
    
    /**
     * @brief Set resampling threshold (ESS ratio)
     */
    void setResamplingThreshold(double threshold);
    
    /**
     * @brief Compute effective sample size
     */
    double computeESS() const;
    
    /**
     * @brief Get particle weights for likelihood computation
     */
    const std::vector<Particle>& getParticles() const { return particles_; }

private:
    int num_particles_;
    std::vector<Particle> particles_;
    std::mt19937 gen_;
    double process_noise_accel_ = 2.0;
    double resampling_threshold_ = 0.5;
    bool initialized_ = false;
    
    void systematicResample();
    void roughen();
};

} // namespace filters
} // namespace tracker
} // namespace cuas

#endif // CUAS_TRACKER_FILTERS_PARTICLE_FILTER_HPP
