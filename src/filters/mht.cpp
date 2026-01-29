/**
 * @file mht.cpp
 * @brief Multiple Hypothesis Tracker implementation
 * 
 * @copyright Defense-grade CUAS Radar Tracker System
 */

#include <cuas/tracker/filters/mht.hpp>

namespace cuas {
namespace tracker {
namespace filters {

MHTFilter::MHTFilter() {
    // Initialize with single hypothesis containing single EKF
    best_filter_ = std::make_unique<EKF>();
}

void MHTFilter::initialize(const StateVector& state, const Covariance6x6& covariance) {
    best_filter_->initialize(state, covariance);
    
    // Initialize hypotheses
    hypotheses_.clear();
    Hypothesis h;
    h.id = next_hypothesis_id_++;
    h.log_likelihood = 0.0;
    h.track_filters.push_back(best_filter_->clone());
    hypotheses_.push_back(std::move(h));
    
    initialized_ = true;
}

void MHTFilter::predict(double dt) {
    if (!initialized_) return;
    
    // Predict all filters in all hypotheses
    for (auto& h : hypotheses_) {
        for (auto& filter : h.track_filters) {
            filter->predict(dt);
        }
    }
    
    best_filter_->predict(dt);
}

double MHTFilter::update(const Vec3& measurement, const math::Mat3& measurement_noise) {
    if (!initialized_) return 1e10;
    
    // For skeleton: just update the best filter
    // Full MHT would:
    // 1. Generate new hypotheses for each possible association
    // 2. Compute hypothesis likelihoods
    // 3. Prune low-probability hypotheses
    // 4. Merge similar hypotheses
    
    double nis = best_filter_->update(measurement, measurement_noise);
    
    // Update hypothesis likelihoods
    for (auto& h : hypotheses_) {
        if (!h.track_filters.empty()) {
            double h_nis = h.track_filters[0]->update(measurement, measurement_noise);
            h.log_likelihood += -0.5 * h_nis;
        }
    }
    
    // Prune hypotheses (keep top N)
    pruneHypotheses();
    
    return nis;
}

StateVector MHTFilter::getState() const {
    return best_filter_->getState();
}

Covariance6x6 MHTFilter::getCovariance() const {
    return best_filter_->getCovariance();
}

std::unique_ptr<IFilter> MHTFilter::clone() const {
    auto mht = std::make_unique<MHTFilter>();
    mht->best_filter_ = std::unique_ptr<EKF>(
        static_cast<EKF*>(best_filter_->clone().release()));
    mht->config_ = config_;
    mht->initialized_ = initialized_;
    return mht;
}

std::pair<Vec3, math::Mat3> MHTFilter::getPredictedMeasurement() const {
    return best_filter_->getPredictedMeasurement();
}

double MHTFilter::mahalanobisDistance(const Vec3& measurement, 
                                      const math::Mat3& measurement_noise) const {
    return best_filter_->mahalanobisDistance(measurement, measurement_noise);
}

void MHTFilter::setConfig(const MHTConfig& config) { 
    config_ = config; 
}

void MHTFilter::generateHypotheses(
    const std::vector<Detection>& measurements,
    const math::Mat3& measurement_noise) {
    
    // Skeleton: just update best hypothesis
    // Full implementation would enumerate possible associations
    (void)measurements;
    (void)measurement_noise;
}

double MHTFilter::scoreHypothesis(const Hypothesis& h) const {
    return h.log_likelihood;
}

void MHTFilter::mergeHypotheses() {
    // Skeleton: no merging
    // Full implementation would merge similar hypotheses
}

void MHTFilter::nScanPrune() {
    // Skeleton: no N-scan pruning
    // Full implementation would prune hypothesis tree
}

void MHTFilter::pruneHypotheses() {
    if (hypotheses_.empty()) return;
    
    // Sort by likelihood (descending)
    std::sort(hypotheses_.begin(), hypotheses_.end(),
             [](const Hypothesis& a, const Hypothesis& b) {
                 return a.log_likelihood > b.log_likelihood;
             });
    
    // Compute total likelihood
    double max_ll = hypotheses_[0].log_likelihood;
    double sum_prob = 0.0;
    
    for (auto& h : hypotheses_) {
        double prob = std::exp(h.log_likelihood - max_ll);
        sum_prob += prob;
    }
    
    // Prune hypotheses below threshold
    std::vector<Hypothesis> kept;
    for (auto& h : hypotheses_) {
        double prob = std::exp(h.log_likelihood - max_ll) / sum_prob;
        if (prob >= config_.pruning_threshold && 
            kept.size() < static_cast<size_t>(config_.max_hypotheses)) {
            kept.push_back(std::move(h));
        }
    }
    
    hypotheses_ = std::move(kept);
    
    // Update best filter from best hypothesis
    if (!hypotheses_.empty() && !hypotheses_[0].track_filters.empty()) {
        auto cloned = hypotheses_[0].track_filters[0]->clone();
        best_filter_.reset(static_cast<EKF*>(cloned.release()));
    }
}

} // namespace filters
} // namespace tracker
} // namespace cuas
