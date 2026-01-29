/**
 * @file associator.hpp
 * @brief Track-measurement association algorithms
 * 
 * Implements multiple association strategies:
 * - Nearest Neighbor (baseline)
 * - Global Nearest Neighbor (GNN) with Hungarian algorithm
 * - Mahalanobis gating
 * 
 * @copyright Defense-grade CUAS Radar Tracker System
 */

#ifndef CUAS_TRACKER_ASSOCIATION_ASSOCIATOR_HPP
#define CUAS_TRACKER_ASSOCIATION_ASSOCIATOR_HPP

#include "../core/types.hpp"
#include "../core/interfaces.hpp"
#include "../core/matrix.hpp"
#include "../core/logger.hpp"
#include "../config/config.hpp"
#include "../pipeline/preprocessing.hpp"

#include <vector>
#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>

namespace cuas {
namespace tracker {
namespace association {

/**
 * @brief Base associator with common functionality
 */
class BaseAssociator : public IAssociator {
public:
    BaseAssociator() = default;
    ~BaseAssociator() override = default;
    
    void setFilters(const std::vector<std::unique_ptr<IFilter>>& filters) override {
        filters_ = &filters;
    }
    
    void setMeasurementNoiseCalculator(pipeline::MeasurementNoiseCalculator* calc) {
        noise_calc_ = calc;
    }

protected:
    const std::vector<std::unique_ptr<IFilter>>* filters_ = nullptr;
    pipeline::MeasurementNoiseCalculator* noise_calc_ = nullptr;
    
    double computeDistance(size_t track_idx, const Detection& measurement,
                          double& mahal_dist) const;
    
    double euclideanDistance(const Vec3& a, const Vec3& b) const {
        return (a - b).norm();
    }
};

/**
 * @brief Nearest Neighbor associator
 * 
 * Simple greedy association: each track is associated with its closest
 * measurement within the gating threshold.
 */
class NearestNeighborAssociator : public BaseAssociator {
public:
    NearestNeighborAssociator() = default;
    
    AssociationType getType() const override { 
        return AssociationType::NEAREST_NEIGHBOR; 
    }
    
    AssociationBatch associate(
        const std::vector<Track>& tracks,
        const std::vector<Detection>& measurements,
        double gating_threshold) override;
};

/**
 * @brief Global Nearest Neighbor with Hungarian algorithm
 * 
 * Optimal assignment using Hungarian (Kuhn-Munkres) algorithm.
 */
class GNNAssociator : public BaseAssociator {
public:
    GNNAssociator() = default;
    
    AssociationType getType() const override { 
        return AssociationType::GNN; 
    }
    
    AssociationBatch associate(
        const std::vector<Track>& tracks,
        const std::vector<Detection>& measurements,
        double gating_threshold) override;

private:
    std::vector<int> hungarianAlgorithm(
        const std::vector<std::vector<double>>& cost,
        double threshold);
};

/**
 * @brief Factory function to create associators
 */
std::unique_ptr<IAssociator> createAssociator(AssociationType type);

} // namespace association
} // namespace tracker
} // namespace cuas

#endif // CUAS_TRACKER_ASSOCIATION_ASSOCIATOR_HPP
