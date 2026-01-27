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
    
    IMMFilter() {
        // Initialize model filters
        models_[0] = std::make_unique<EKF>();      // CV model
        models_[1] = std::make_unique<CAEKF>();    // CA model
        
        // Model probabilities (start with higher CV probability)
        mu_ = {0.8, 0.2};
        
        // Markov transition probability matrix
        // TPM[i][j] = P(model j at k+1 | model i at k)
        // Diagonal dominant = models tend to persist
        tpm_[0][0] = 0.98;  tpm_[0][1] = 0.02;  // CV -> CV/CA
        tpm_[1][0] = 0.05;  tpm_[1][1] = 0.95;  // CA -> CV/CA
    }
    
    ~IMMFilter() override = default;
    
    FilterType getType() const override { return FilterType::IMM; }
    
    void initialize(const StateVector& state, const Covariance6x6& covariance) override {
        // Initialize all models with same initial state
        for (auto& model : models_) {
            model->initialize(state, covariance);
        }
        
        // Reset model probabilities
        mu_ = {0.8, 0.2};
        
        initialized_ = true;
    }
    
    void predict(double dt) override {
        if (!initialized_) return;
        
        // Step 1: Interaction (Mixing)
        mixing();
        
        // Step 2: Model-conditioned prediction
        for (auto& model : models_) {
            model->predict(dt);
        }
    }
    
    double update(const Vec3& measurement, const math::Mat3& measurement_noise) override {
        if (!initialized_) return 1e10;
        
        // Step 3: Model-conditioned update
        std::array<double, NUM_MODELS> likelihoods;
        std::array<double, NUM_MODELS> nis_values;
        
        for (int i = 0; i < NUM_MODELS; ++i) {
            nis_values[i] = models_[i]->update(measurement, measurement_noise);
            
            // Compute likelihood from NIS (chi-squared with 3 DOF)
            // L = exp(-0.5 * NIS) / sqrt(det(S)) -- simplified
            likelihoods[i] = std::exp(-0.5 * nis_values[i]);
            
            // Prevent numerical issues
            likelihoods[i] = std::max(likelihoods[i], 1e-100);
        }
        
        // Step 4: Model probability update
        updateModelProbabilities(likelihoods);
        
        // Return weighted NIS
        double combined_nis = 0.0;
        for (int i = 0; i < NUM_MODELS; ++i) {
            combined_nis += mu_[i] * nis_values[i];
        }
        
        return combined_nis;
    }
    
    StateVector getState() const override {
        // Combine model states weighted by probabilities
        StateVector combined;
        
        for (int i = 0; i < NUM_MODELS; ++i) {
            StateVector model_state = models_[i]->getState();
            
            combined.position.x += mu_[i] * model_state.position.x;
            combined.position.y += mu_[i] * model_state.position.y;
            combined.position.z += mu_[i] * model_state.position.z;
            combined.velocity.x += mu_[i] * model_state.velocity.x;
            combined.velocity.y += mu_[i] * model_state.velocity.y;
            combined.velocity.z += mu_[i] * model_state.velocity.z;
        }
        
        return combined;
    }
    
    Covariance6x6 getCovariance() const override {
        // Combined covariance includes within-model and between-model uncertainty
        StateVector combined_state = getState();
        Covariance6x6 combined_cov;
        
        for (int m = 0; m < NUM_MODELS; ++m) {
            Covariance6x6 model_cov = models_[m]->getCovariance();
            StateVector model_state = models_[m]->getState();
            
            // Within-model covariance contribution
            for (size_t i = 0; i < 6; ++i) {
                for (size_t j = 0; j < 6; ++j) {
                    combined_cov(i, j) += mu_[m] * model_cov(i, j);
                }
            }
            
            // Between-model spread contribution
            std::array<double, 6> state_diff = {
                model_state.position.x - combined_state.position.x,
                model_state.position.y - combined_state.position.y,
                model_state.position.z - combined_state.position.z,
                model_state.velocity.x - combined_state.velocity.x,
                model_state.velocity.y - combined_state.velocity.y,
                model_state.velocity.z - combined_state.velocity.z
            };
            
            for (size_t i = 0; i < 6; ++i) {
                for (size_t j = 0; j < 6; ++j) {
                    combined_cov(i, j) += mu_[m] * state_diff[i] * state_diff[j];
                }
            }
        }
        
        return combined_cov;
    }
    
    std::unique_ptr<IFilter> clone() const override {
        auto imm = std::make_unique<IMMFilter>();
        
        for (int i = 0; i < NUM_MODELS; ++i) {
            imm->models_[i] = std::unique_ptr<EKF>(
                static_cast<EKF*>(models_[i]->clone().release()));
            imm->mu_[i] = mu_[i];
        }
        
        for (int i = 0; i < NUM_MODELS; ++i) {
            for (int j = 0; j < NUM_MODELS; ++j) {
                imm->tpm_[i][j] = tpm_[i][j];
            }
        }
        
        imm->initialized_ = initialized_;
        return imm;
    }
    
    std::pair<Vec3, math::Mat3> getPredictedMeasurement() const override {
        // Use combined state for prediction
        StateVector state = getState();
        Vec3 pred_z = state.position;
        
        // Combined innovation covariance
        Covariance6x6 cov = getCovariance();
        math::Mat3 S;
        for (size_t i = 0; i < 3; ++i) {
            for (size_t j = 0; j < 3; ++j) {
                S(i, j) = cov(i, j);
            }
        }
        
        return {pred_z, S};
    }
    
    double mahalanobisDistance(const Vec3& measurement, 
                               const math::Mat3& measurement_noise) const override {
        // Use combined state and covariance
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
    void setTransitionMatrix(const std::array<std::array<double, NUM_MODELS>, NUM_MODELS>& tpm) {
        tpm_ = tpm;
    }

private:
    std::array<std::unique_ptr<EKF>, NUM_MODELS> models_;
    std::array<double, NUM_MODELS> mu_;     // Model probabilities
    std::array<std::array<double, NUM_MODELS>, NUM_MODELS> tpm_;  // Transition probabilities
    bool initialized_ = false;
    
    /**
     * @brief Mixing step - combine model states
     */
    void mixing() {
        // Compute mixing probabilities
        // mu_ij = P(M_i at k-1 | M_j at k, Z^k-1)
        std::array<double, NUM_MODELS> c_bar;  // Normalization factors
        std::array<std::array<double, NUM_MODELS>, NUM_MODELS> mixing_prob;
        
        // c_bar[j] = sum_i(TPM[i][j] * mu[i])
        for (int j = 0; j < NUM_MODELS; ++j) {
            c_bar[j] = 0.0;
            for (int i = 0; i < NUM_MODELS; ++i) {
                c_bar[j] += tpm_[i][j] * mu_[i];
            }
            c_bar[j] = std::max(c_bar[j], 1e-10);
        }
        
        // mixing_prob[i][j] = TPM[i][j] * mu[i] / c_bar[j]
        for (int j = 0; j < NUM_MODELS; ++j) {
            for (int i = 0; i < NUM_MODELS; ++i) {
                mixing_prob[i][j] = tpm_[i][j] * mu_[i] / c_bar[j];
            }
        }
        
        // Compute mixed initial states for each model
        std::array<StateVector, NUM_MODELS> mixed_states;
        std::array<Covariance6x6, NUM_MODELS> mixed_covs;
        
        for (int j = 0; j < NUM_MODELS; ++j) {
            // Mixed state: x0j = sum_i(mixing_prob[i][j] * x_i)
            StateVector mixed_state;
            
            for (int i = 0; i < NUM_MODELS; ++i) {
                StateVector state_i = models_[i]->getState();
                double w = mixing_prob[i][j];
                
                mixed_state.position.x += w * state_i.position.x;
                mixed_state.position.y += w * state_i.position.y;
                mixed_state.position.z += w * state_i.position.z;
                mixed_state.velocity.x += w * state_i.velocity.x;
                mixed_state.velocity.y += w * state_i.velocity.y;
                mixed_state.velocity.z += w * state_i.velocity.z;
            }
            
            mixed_states[j] = mixed_state;
            
            // Mixed covariance: P0j = sum_i(mixing_prob[i][j] * (P_i + spread))
            Covariance6x6 mixed_cov;
            
            for (int i = 0; i < NUM_MODELS; ++i) {
                Covariance6x6 cov_i = models_[i]->getCovariance();
                StateVector state_i = models_[i]->getState();
                double w = mixing_prob[i][j];
                
                std::array<double, 6> diff = {
                    state_i.position.x - mixed_state.position.x,
                    state_i.position.y - mixed_state.position.y,
                    state_i.position.z - mixed_state.position.z,
                    state_i.velocity.x - mixed_state.velocity.x,
                    state_i.velocity.y - mixed_state.velocity.y,
                    state_i.velocity.z - mixed_state.velocity.z
                };
                
                for (size_t r = 0; r < 6; ++r) {
                    for (size_t c = 0; c < 6; ++c) {
                        mixed_cov(r, c) += w * (cov_i(r, c) + diff[r] * diff[c]);
                    }
                }
            }
            
            mixed_covs[j] = mixed_cov;
        }
        
        // Reinitialize models with mixed states
        for (int j = 0; j < NUM_MODELS; ++j) {
            models_[j]->initialize(mixed_states[j], mixed_covs[j]);
        }
    }
    
    /**
     * @brief Update model probabilities based on likelihoods
     */
    void updateModelProbabilities(const std::array<double, NUM_MODELS>& likelihoods) {
        // mu[j] = L[j] * c_bar[j] / sum(L[k] * c_bar[k])
        std::array<double, NUM_MODELS> c_bar;
        
        for (int j = 0; j < NUM_MODELS; ++j) {
            c_bar[j] = 0.0;
            for (int i = 0; i < NUM_MODELS; ++i) {
                c_bar[j] += tpm_[i][j] * mu_[i];
            }
        }
        
        double sum = 0.0;
        for (int j = 0; j < NUM_MODELS; ++j) {
            mu_[j] = likelihoods[j] * c_bar[j];
            sum += mu_[j];
        }
        
        // Normalize
        if (sum > 1e-10) {
            for (int j = 0; j < NUM_MODELS; ++j) {
                mu_[j] /= sum;
            }
        } else {
            // Reset to uniform if all likelihoods are very small
            for (int j = 0; j < NUM_MODELS; ++j) {
                mu_[j] = 1.0 / NUM_MODELS;
            }
        }
    }
};

} // namespace filters
} // namespace tracker
} // namespace cuas

#endif // CUAS_TRACKER_FILTERS_IMM_HPP
