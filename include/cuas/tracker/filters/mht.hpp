/**
 * @file mht.hpp
 * @brief Multiple Hypothesis Tracker (MHT) skeleton
 * 
 * Provides extensible framework for MHT implementation.
 * MHT maintains multiple hypotheses about target-measurement associations
 * and prunes unlikely hypotheses over time.
 * 
 * This is a skeleton implementation with hooks for full MHT.
 * 
 * @copyright Defense-grade CUAS Radar Tracker System
 */

#ifndef CUAS_TRACKER_FILTERS_MHT_HPP
#define CUAS_TRACKER_FILTERS_MHT_HPP

#include "../core/types.hpp"
#include "../core/interfaces.hpp"
#include "../core/matrix.hpp"
#include "../core/logger.hpp"
#include "ekf.hpp"

#include <vector>
#include <memory>
#include <queue>
#include <functional>
#include <algorithm>

namespace cuas {
namespace tracker {
namespace filters {

/**
 * @brief Association hypothesis
 */
struct Hypothesis {
    uint64_t id;                            // Hypothesis ID
    double log_likelihood;                  // Log-likelihood score
    std::vector<int> associations;          // Measurement-to-track associations
    std::vector<std::unique_ptr<IFilter>> track_filters;  // Filter per track
    
    Hypothesis() : id(0), log_likelihood(0.0) {}
    
    // For priority queue (max-heap by likelihood)
    bool operator<(const Hypothesis& other) const {
        return log_likelihood < other.log_likelihood;
    }
};

/**
 * @brief MHT configuration
 */
struct MHTConfig {
    int max_hypotheses = 100;
    int n_scan_depth = 3;           // N-scan pruning depth
    double pruning_threshold = 0.01; // Minimum hypothesis probability
    double new_track_prob = 0.1;    // Probability of new track from detection
    double false_alarm_density = 1e-6;
    double detection_probability = 0.9;
};

/**
 * @brief Multiple Hypothesis Tracker
 * 
 * Maintains multiple hypotheses about track-measurement associations.
 * Uses N-scan pruning to manage hypothesis tree complexity.
 */
class MHTFilter : public IFilter {
public:
    MHTFilter();
    ~MHTFilter() override = default;
    
    FilterType getType() const override { return FilterType::MHT; }
    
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
     * @brief Set MHT configuration
     */
    void setConfig(const MHTConfig& config);
    
    /**
     * @brief Get number of active hypotheses
     */
    size_t getNumHypotheses() const { return hypotheses_.size(); }
    
    /**
     * @brief Get best hypothesis score
     */
    double getBestHypothesisScore() const {
        if (hypotheses_.empty()) return 0.0;
        return hypotheses_[0].log_likelihood;
    }
    
    //=========================================================================
    // MHT EXTENSION HOOKS
    //=========================================================================
    
    virtual void generateHypotheses(const std::vector<Detection>& measurements,
                                    const math::Mat3& measurement_noise);
    virtual double scoreHypothesis(const Hypothesis& h) const;
    virtual void mergeHypotheses();
    virtual void nScanPrune();

private:
    MHTConfig config_;
    std::vector<Hypothesis> hypotheses_;
    std::unique_ptr<EKF> best_filter_;
    uint64_t next_hypothesis_id_ = 1;
    bool initialized_ = false;
    
    void pruneHypotheses();
};

} // namespace filters
} // namespace tracker
} // namespace cuas

#endif // CUAS_TRACKER_FILTERS_MHT_HPP
