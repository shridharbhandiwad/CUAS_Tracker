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
    explicit ParticleFilter(int num_particles = 100)
        : num_particles_(num_particles)
        , gen_(std::random_device{}()) {
        particles_.reserve(num_particles);
    }
    
    ~ParticleFilter() override = default;
    
    FilterType getType() const override { return FilterType::PF; }
    
    void initialize(const StateVector& state, const Covariance6x6& covariance) override {
        particles_.clear();
        particles_.reserve(num_particles_);
        
        // Extract standard deviations from covariance diagonal
        std::array<double, 6> sigmas;
        for (int i = 0; i < 6; ++i) {
            sigmas[i] = std::sqrt(std::max(covariance(i, i), 1e-6));
        }
        
        auto state_arr = state.toArray();
        
        // Initialize particles from Gaussian around initial state
        std::array<std::normal_distribution<double>, 6> dists;
        for (int i = 0; i < 6; ++i) {
            dists[i] = std::normal_distribution<double>(state_arr[i], sigmas[i]);
        }
        
        for (int p = 0; p < num_particles_; ++p) {
            Particle particle;
            for (int i = 0; i < 6; ++i) {
                particle.state[i] = dists[i](gen_);
            }
            particle.weight = 1.0 / num_particles_;
            particles_.push_back(particle);
        }
        
        initialized_ = true;
        
        LOG_DEBUG("Particle filter initialized with ", num_particles_, " particles");
    }
    
    void predict(double dt) override {
        if (!initialized_) return;
        
        // Process noise (acceleration)
        std::normal_distribution<double> noise_dist(0.0, process_noise_accel_ * dt);
        
        for (auto& p : particles_) {
            // Constant velocity prediction with noise
            // x = x + vx * dt + noise
            // vx = vx + noise
            
            // Position update
            p.state[0] += p.state[3] * dt + noise_dist(gen_) * dt * 0.5;
            p.state[1] += p.state[4] * dt + noise_dist(gen_) * dt * 0.5;
            p.state[2] += p.state[5] * dt + noise_dist(gen_) * dt * 0.5;
            
            // Velocity update
            p.state[3] += noise_dist(gen_);
            p.state[4] += noise_dist(gen_);
            p.state[5] += noise_dist(gen_);
        }
    }
    
    double update(const Vec3& measurement, const math::Mat3& measurement_noise) override {
        if (!initialized_) return 1e10;
        
        // Extract measurement noise standard deviations
        double sigma_x = std::sqrt(measurement_noise(0, 0));
        double sigma_y = std::sqrt(measurement_noise(1, 1));
        double sigma_z = std::sqrt(measurement_noise(2, 2));
        
        // Update particle weights based on likelihood
        double max_log_weight = -1e10;
        std::vector<double> log_weights(num_particles_);
        
        for (int i = 0; i < num_particles_; ++i) {
            const auto& p = particles_[i];
            
            // Measurement residuals
            double dx = measurement.x - p.state[0];
            double dy = measurement.y - p.state[1];
            double dz = measurement.z - p.state[2];
            
            // Log-likelihood (Gaussian measurement model)
            double log_likelihood = -0.5 * (
                (dx * dx) / (sigma_x * sigma_x) +
                (dy * dy) / (sigma_y * sigma_y) +
                (dz * dz) / (sigma_z * sigma_z)
            );
            
            log_weights[i] = std::log(p.weight + 1e-300) + log_likelihood;
            max_log_weight = std::max(max_log_weight, log_weights[i]);
        }
        
        // Convert to normalized weights (with numerical stability)
        double sum_weights = 0.0;
        for (int i = 0; i < num_particles_; ++i) {
            particles_[i].weight = std::exp(log_weights[i] - max_log_weight);
            sum_weights += particles_[i].weight;
        }
        
        // Normalize weights
        for (auto& p : particles_) {
            p.weight /= sum_weights;
        }
        
        // Compute effective sample size
        double ess = computeESS();
        
        // Resample if ESS is too low
        if (ess < resampling_threshold_ * num_particles_) {
            systematicResample();
            roughen();
        }
        
        // Return NIS approximation (average weighted residual)
        StateVector mean_state = getState();
        double dx = measurement.x - mean_state.position.x;
        double dy = measurement.y - mean_state.position.y;
        double dz = measurement.z - mean_state.position.z;
        
        double nis = (dx * dx) / (sigma_x * sigma_x) +
                     (dy * dy) / (sigma_y * sigma_y) +
                     (dz * dz) / (sigma_z * sigma_z);
        
        return nis;
    }
    
    StateVector getState() const override {
        // Weighted mean of particles
        StateVector mean;
        
        for (const auto& p : particles_) {
            mean.position.x += p.weight * p.state[0];
            mean.position.y += p.weight * p.state[1];
            mean.position.z += p.weight * p.state[2];
            mean.velocity.x += p.weight * p.state[3];
            mean.velocity.y += p.weight * p.state[4];
            mean.velocity.z += p.weight * p.state[5];
        }
        
        return mean;
    }
    
    Covariance6x6 getCovariance() const override {
        StateVector mean = getState();
        auto mean_arr = mean.toArray();
        
        Covariance6x6 cov;
        
        for (const auto& p : particles_) {
            for (int i = 0; i < 6; ++i) {
                for (int j = 0; j < 6; ++j) {
                    double di = p.state[i] - mean_arr[i];
                    double dj = p.state[j] - mean_arr[j];
                    cov(i, j) += p.weight * di * dj;
                }
            }
        }
        
        // Ensure minimum variance
        for (int i = 0; i < 6; ++i) {
            cov(i, i) = std::max(cov(i, i), 1.0);
        }
        
        return cov;
    }
    
    std::unique_ptr<IFilter> clone() const override {
        auto pf = std::make_unique<ParticleFilter>(num_particles_);
        pf->particles_ = particles_;
        pf->process_noise_accel_ = process_noise_accel_;
        pf->resampling_threshold_ = resampling_threshold_;
        pf->initialized_ = initialized_;
        return pf;
    }
    
    std::pair<Vec3, math::Mat3> getPredictedMeasurement() const override {
        StateVector state = getState();
        Covariance6x6 cov = getCovariance();
        
        Vec3 pred_z = state.position;
        
        math::Mat3 S;
        for (int i = 0; i < 3; ++i) {
            for (int j = 0; j < 3; ++j) {
                S(i, j) = cov(i, j);
            }
        }
        
        return {pred_z, S};
    }
    
    double mahalanobisDistance(const Vec3& measurement, 
                               const math::Mat3& measurement_noise) const override {
        auto [pred_z, S] = getPredictedMeasurement();
        
        math::Vec3M y;
        y(0, 0) = measurement.x - pred_z.x;
        y(1, 0) = measurement.y - pred_z.y;
        y(2, 0) = measurement.z - pred_z.z;
        
        math::Mat3 S_total = S + measurement_noise;
        math::Mat3 S_inv = math::invert3x3(S_total);
        
        return math::mahalanobisDistanceSq(y, S_inv);
    }
    
    /**
     * @brief Set number of particles
     */
    void setNumParticles(int n) { num_particles_ = n; }
    
    /**
     * @brief Set process noise
     */
    void setProcessNoise(double accel_noise) { process_noise_accel_ = accel_noise; }
    
    /**
     * @brief Set resampling threshold (ESS ratio)
     */
    void setResamplingThreshold(double threshold) { resampling_threshold_ = threshold; }
    
    /**
     * @brief Compute effective sample size
     */
    double computeESS() const {
        double sum_sq = 0.0;
        for (const auto& p : particles_) {
            sum_sq += p.weight * p.weight;
        }
        return 1.0 / (sum_sq + 1e-10);
    }
    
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
    
    /**
     * @brief Systematic resampling algorithm
     */
    void systematicResample() {
        std::vector<Particle> new_particles;
        new_particles.reserve(num_particles_);
        
        // Build cumulative distribution
        std::vector<double> cumsum(num_particles_);
        cumsum[0] = particles_[0].weight;
        for (int i = 1; i < num_particles_; ++i) {
            cumsum[i] = cumsum[i-1] + particles_[i].weight;
        }
        
        // Systematic resampling
        std::uniform_real_distribution<double> dist(0.0, 1.0 / num_particles_);
        double u0 = dist(gen_);
        
        int j = 0;
        for (int i = 0; i < num_particles_; ++i) {
            double u = u0 + static_cast<double>(i) / num_particles_;
            
            while (j < num_particles_ - 1 && cumsum[j] < u) {
                ++j;
            }
            
            new_particles.push_back(particles_[j]);
            new_particles.back().weight = 1.0 / num_particles_;
        }
        
        particles_ = std::move(new_particles);
    }
    
    /**
     * @brief Roughening to prevent particle degeneracy
     */
    void roughen() {
        // Compute spread of particles
        StateVector mean = getState();
        auto mean_arr = mean.toArray();
        
        std::array<double, 6> spread{};
        for (const auto& p : particles_) {
            for (int i = 0; i < 6; ++i) {
                double d = std::abs(p.state[i] - mean_arr[i]);
                spread[i] = std::max(spread[i], d);
            }
        }
        
        // Add small noise proportional to spread
        double K = 0.1;  // Roughening factor
        double d_inv = 1.0 / 6.0;
        double n_pow = std::pow(num_particles_, -d_inv);
        
        for (auto& p : particles_) {
            for (int i = 0; i < 6; ++i) {
                double sigma = K * spread[i] * n_pow;
                std::normal_distribution<double> noise(0.0, std::max(sigma, 0.01));
                p.state[i] += noise(gen_);
            }
        }
    }
};

} // namespace filters
} // namespace tracker
} // namespace cuas

#endif // CUAS_TRACKER_FILTERS_PARTICLE_FILTER_HPP
