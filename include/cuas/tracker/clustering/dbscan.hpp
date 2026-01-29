/**
 * @file dbscan.hpp
 * @brief DBSCAN clustering for dense detection grouping
 * 
 * Implements Density-Based Spatial Clustering of Applications with Noise (DBSCAN)
 * for grouping radar detections that likely belong to the same target.
 * 
 * Features:
 * - Configurable epsilon (neighborhood radius) and minPoints
 * - Optional velocity-based clustering
 * - Efficient spatial indexing using grid partitioning
 * 
 * @copyright Defense-grade CUAS Radar Tracker System
 */

#ifndef CUAS_TRACKER_CLUSTERING_DBSCAN_HPP
#define CUAS_TRACKER_CLUSTERING_DBSCAN_HPP

#include "../core/types.hpp"
#include "../core/interfaces.hpp"
#include "../core/logger.hpp"
#include "../config/config.hpp"

#include <vector>
#include <queue>
#include <unordered_map>
#include <unordered_set>
#include <cmath>
#include <algorithm>

namespace cuas {
namespace tracker {
namespace clustering {

/**
 * @brief Result of clustering operation
 */
struct ClusteringResult {
    int num_clusters = 0;
    int num_noise_points = 0;
    std::vector<std::vector<size_t>> clusters;  // Indices into detection array
    std::vector<Detection> centroids;           // Cluster centroids
};

/**
 * @brief DBSCAN clustering algorithm
 */
class DBSCANClusterer : public IPipelineStage {
public:
    DBSCANClusterer() = default;
    ~DBSCANClusterer() override = default;
    
    std::string getName() const override { return "DBSCAN"; }
    
    bool initialize(const TrackerConfig& config) override;
    
    void process() override {
        // Process is called externally with detection vector
    }
    
    void reset() override {
        last_processing_time_ms_ = 0.0;
    }
    
    double getLastProcessingTimeMs() const override {
        return last_processing_time_ms_;
    }
    
    /**
     * @brief Cluster detections using DBSCAN
     */
    ClusteringResult cluster(std::vector<Detection>& detections);
    
    /**
     * @brief Get merged measurements from clusters
     */
    std::vector<Detection> getMergedMeasurements(
        const std::vector<Detection>& detections,
        const ClusteringResult& result);

private:
    ClusteringConfig config_;
    double last_processing_time_ms_ = 0.0;
    
    // Spatial index for efficient neighbor queries
    struct GridCell {
        std::vector<size_t> indices;
    };
    std::unordered_map<int64_t, GridCell> spatial_index_;
    double grid_size_ = 0.0;
    
    void buildSpatialIndex(const std::vector<Detection>& detections);
    int64_t computeGridKey(double x, double y, double z) const;
    std::vector<int64_t> getNeighborCells(double x, double y, double z) const;
    std::vector<size_t> regionQuery(const std::vector<Detection>& detections, size_t point_idx);
    void expandCluster(const std::vector<Detection>& detections,
                      size_t point_idx,
                      std::vector<size_t>& neighbors,
                      int cluster_id,
                      std::vector<int>& cluster_assignment,
                      std::vector<bool>& visited);
    void computeCentroids(const std::vector<Detection>& detections, ClusteringResult& result);
};

} // namespace clustering
} // namespace tracker
} // namespace cuas

#endif // CUAS_TRACKER_CLUSTERING_DBSCAN_HPP
