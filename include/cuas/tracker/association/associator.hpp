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
    
    /**
     * @brief Compute distance between track and measurement
     */
    double computeDistance(size_t track_idx, const Detection& measurement,
                          double& mahal_dist) const {
        
        if (!filters_ || track_idx >= filters_->size()) {
            mahal_dist = 1e10;
            return 1e10;
        }
        
        const auto& filter = (*filters_)[track_idx];
        if (!filter) {
            mahal_dist = 1e10;
            return 1e10;
        }
        
        // Get measurement noise
        math::Mat3 R;
        if (noise_calc_) {
            R = noise_calc_->computeNoise(measurement);
        } else {
            // Default noise
            R = math::Mat3::diagonal({25.0, 25.0, 25.0});
        }
        
        // Compute Mahalanobis distance
        mahal_dist = filter->mahalanobisDistance(measurement.cartesian, R);
        
        return mahal_dist;
    }
    
    /**
     * @brief Compute Euclidean distance
     */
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
        double gating_threshold) override {
        
        AssociationBatch result;
        result.track_to_measurement.resize(tracks.size());
        result.measurement_to_track.resize(measurements.size());
        
        // Initialize all as unassociated
        for (auto& assoc : result.track_to_measurement) {
            assoc.measurement_idx = -1;
            assoc.track_id = 0;
            assoc.distance = std::numeric_limits<double>::max();
        }
        
        for (auto& assoc : result.measurement_to_track) {
            assoc.measurement_idx = -1;
            assoc.track_id = 0;
            assoc.distance = std::numeric_limits<double>::max();
        }
        
        std::vector<bool> measurement_used(measurements.size(), false);
        
        // For each track, find nearest measurement within gate
        for (size_t t = 0; t < tracks.size(); ++t) {
            const auto& track = tracks[t];
            
            // Skip non-trackable states
            if (track.status == TrackStatus::LOST) continue;
            
            double best_dist = gating_threshold;
            int best_meas = -1;
            
            for (size_t m = 0; m < measurements.size(); ++m) {
                if (measurement_used[m]) continue;
                
                double mahal_dist;
                double dist = computeDistance(t, measurements[m], mahal_dist);
                
                if (mahal_dist < best_dist) {
                    best_dist = mahal_dist;
                    best_meas = static_cast<int>(m);
                }
            }
            
            if (best_meas >= 0) {
                // Association found
                result.track_to_measurement[t].measurement_idx = best_meas;
                result.track_to_measurement[t].track_id = track.track_id;
                result.track_to_measurement[t].distance = best_dist;
                
                result.measurement_to_track[best_meas].measurement_idx = best_meas;
                result.measurement_to_track[best_meas].track_id = track.track_id;
                result.measurement_to_track[best_meas].distance = best_dist;
                
                measurement_used[best_meas] = true;
            } else {
                // Track missed
                result.unassociated_tracks.push_back(track.track_id);
            }
        }
        
        // Find unassociated measurements (new track candidates)
        for (size_t m = 0; m < measurements.size(); ++m) {
            if (!measurement_used[m]) {
                result.unassociated_measurements.push_back(static_cast<int>(m));
            }
        }
        
        LOG_DEBUG("NN Association: ", 
                  tracks.size() - result.unassociated_tracks.size(), " associated, ",
                  result.unassociated_tracks.size(), " tracks missed, ",
                  result.unassociated_measurements.size(), " new measurements");
        
        return result;
    }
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
        double gating_threshold) override {
        
        AssociationBatch result;
        
        const size_t num_tracks = tracks.size();
        const size_t num_meas = measurements.size();
        
        if (num_tracks == 0 || num_meas == 0) {
            // Handle empty cases
            for (size_t t = 0; t < num_tracks; ++t) {
                result.unassociated_tracks.push_back(tracks[t].track_id);
            }
            for (size_t m = 0; m < num_meas; ++m) {
                result.unassociated_measurements.push_back(static_cast<int>(m));
            }
            return result;
        }
        
        // Build cost matrix
        const double INF = 1e9;
        std::vector<std::vector<double>> cost(num_tracks, 
                                              std::vector<double>(num_meas, INF));
        
        for (size_t t = 0; t < num_tracks; ++t) {
            if (tracks[t].status == TrackStatus::LOST) continue;
            
            for (size_t m = 0; m < num_meas; ++m) {
                double mahal_dist;
                computeDistance(t, measurements[m], mahal_dist);
                
                if (mahal_dist < gating_threshold) {
                    cost[t][m] = mahal_dist;
                }
            }
        }
        
        // Run Hungarian algorithm
        std::vector<int> assignment = hungarianAlgorithm(cost, gating_threshold);
        
        // Build result
        result.track_to_measurement.resize(num_tracks);
        result.measurement_to_track.resize(num_meas);
        
        std::vector<bool> measurement_used(num_meas, false);
        
        for (size_t t = 0; t < num_tracks; ++t) {
            result.track_to_measurement[t].measurement_idx = -1;
            result.track_to_measurement[t].track_id = tracks[t].track_id;
            
            if (assignment[t] >= 0) {
                int m = assignment[t];
                
                result.track_to_measurement[t].measurement_idx = m;
                result.track_to_measurement[t].distance = cost[t][m];
                
                result.measurement_to_track[m].measurement_idx = m;
                result.measurement_to_track[m].track_id = tracks[t].track_id;
                result.measurement_to_track[m].distance = cost[t][m];
                
                measurement_used[m] = true;
            } else {
                result.unassociated_tracks.push_back(tracks[t].track_id);
            }
        }
        
        for (size_t m = 0; m < num_meas; ++m) {
            if (!measurement_used[m]) {
                result.unassociated_measurements.push_back(static_cast<int>(m));
            }
        }
        
        return result;
    }

private:
    /**
     * @brief Hungarian algorithm for optimal assignment
     * 
     * Simple implementation for rectangular cost matrices.
     * Returns assignment[track] = measurement index, or -1 if unassigned.
     */
    std::vector<int> hungarianAlgorithm(
        const std::vector<std::vector<double>>& cost,
        double threshold) {
        
        const size_t n = cost.size();
        const size_t m = cost[0].size();
        const size_t dim = std::max(n, m);
        
        // Pad to square matrix
        const double INF = 1e9;
        std::vector<std::vector<double>> mat(dim, std::vector<double>(dim, INF));
        
        for (size_t i = 0; i < n; ++i) {
            for (size_t j = 0; j < m; ++j) {
                mat[i][j] = cost[i][j];
            }
        }
        
        // Hungarian algorithm (simplified Kuhn-Munkres)
        std::vector<double> u(dim + 1, 0), v(dim + 1, 0);
        std::vector<int> p(dim + 1, 0), way(dim + 1, 0);
        
        for (size_t i = 1; i <= dim; ++i) {
            p[0] = static_cast<int>(i);
            int j0 = 0;
            std::vector<double> minv(dim + 1, INF);
            std::vector<bool> used(dim + 1, false);
            
            do {
                used[j0] = true;
                int i0 = p[j0], j1 = 0;
                double delta = INF;
                
                for (size_t j = 1; j <= dim; ++j) {
                    if (!used[j]) {
                        double cur = mat[i0 - 1][j - 1] - u[i0] - v[j];
                        if (cur < minv[j]) {
                            minv[j] = cur;
                            way[j] = j0;
                        }
                        if (minv[j] < delta) {
                            delta = minv[j];
                            j1 = static_cast<int>(j);
                        }
                    }
                }
                
                for (size_t j = 0; j <= dim; ++j) {
                    if (used[j]) {
                        u[p[j]] += delta;
                        v[j] -= delta;
                    } else {
                        minv[j] -= delta;
                    }
                }
                
                j0 = j1;
            } while (p[j0] != 0);
            
            do {
                int j1 = way[j0];
                p[j0] = p[j1];
                j0 = j1;
            } while (j0);
        }
        
        // Extract assignment
        std::vector<int> assignment(n, -1);
        
        for (size_t j = 1; j <= dim; ++j) {
            if (p[j] > 0 && static_cast<size_t>(p[j]) <= n && j <= m) {
                size_t track = p[j] - 1;
                size_t meas = j - 1;
                
                if (cost[track][meas] < threshold) {
                    assignment[track] = static_cast<int>(meas);
                }
            }
        }
        
        return assignment;
    }
};

/**
 * @brief Factory function to create associators
 */
inline std::unique_ptr<IAssociator> createAssociator(AssociationType type) {
    switch (type) {
        case AssociationType::NEAREST_NEIGHBOR:
            return std::make_unique<NearestNeighborAssociator>();
        case AssociationType::GNN:
            return std::make_unique<GNNAssociator>();
        default:
            LOG_WARN("Unknown associator type, defaulting to Nearest Neighbor");
            return std::make_unique<NearestNeighborAssociator>();
    }
}

} // namespace association
} // namespace tracker
} // namespace cuas

#endif // CUAS_TRACKER_ASSOCIATION_ASSOCIATOR_HPP
