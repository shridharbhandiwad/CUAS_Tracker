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
    
    bool initialize(const TrackerConfig& config) override {
        config_ = config.clustering;
        LOG_INFO("DBSCAN initialized: epsilon=", config_.epsilon_m, 
                 "m, minPoints=", config_.min_points);
        return true;
    }
    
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
     * 
     * @param detections Input detections (cluster_id will be modified)
     * @return Clustering result with cluster assignments
     */
    ClusteringResult cluster(std::vector<Detection>& detections) {
        auto start_time = now();
        
        ClusteringResult result;
        
        if (detections.empty()) {
            last_processing_time_ms_ = 0.0;
            return result;
        }
        
        if (!config_.enabled) {
            // No clustering, each detection is its own "cluster"
            result.num_clusters = static_cast<int>(detections.size());
            for (size_t i = 0; i < detections.size(); ++i) {
                detections[i].cluster_id = static_cast<int32_t>(i);
                result.clusters.push_back({i});
                result.centroids.push_back(detections[i]);
            }
            return result;
        }
        
        const size_t n = detections.size();
        
        // Initialize all points as unvisited
        std::vector<bool> visited(n, false);
        std::vector<int> cluster_assignment(n, -1);  // -1 = noise
        
        int cluster_id = 0;
        
        // Build spatial index for efficient neighbor queries
        buildSpatialIndex(detections);
        
        for (size_t i = 0; i < n; ++i) {
            if (visited[i]) continue;
            
            visited[i] = true;
            
            // Find neighbors
            std::vector<size_t> neighbors = regionQuery(detections, i);
            
            if (neighbors.size() < static_cast<size_t>(config_.min_points)) {
                // Mark as noise (for now)
                cluster_assignment[i] = -1;
            } else {
                // Expand cluster
                expandCluster(detections, i, neighbors, cluster_id, 
                             cluster_assignment, visited);
                ++cluster_id;
            }
        }
        
        // Update detection cluster IDs and build result
        result.num_clusters = cluster_id;
        result.clusters.resize(cluster_id);
        
        for (size_t i = 0; i < n; ++i) {
            detections[i].cluster_id = cluster_assignment[i];
            
            if (cluster_assignment[i] >= 0) {
                result.clusters[cluster_assignment[i]].push_back(i);
            } else {
                ++result.num_noise_points;
            }
        }
        
        // Compute cluster centroids
        computeCentroids(detections, result);
        
        auto end_time = now();
        last_processing_time_ms_ = toSeconds(end_time - start_time) * 1000.0;
        
        LOG_DEBUG("DBSCAN: ", result.num_clusters, " clusters, ", 
                  result.num_noise_points, " noise points from ", n, " detections");
        
        return result;
    }
    
    /**
     * @brief Get merged measurements from clusters
     * 
     * Returns one measurement per cluster (the centroid) plus noise points.
     */
    std::vector<Detection> getMergedMeasurements(
        const std::vector<Detection>& detections,
        const ClusteringResult& result) {
        
        std::vector<Detection> merged;
        merged.reserve(result.num_clusters + result.num_noise_points);
        
        // Add cluster centroids
        for (const auto& centroid : result.centroids) {
            merged.push_back(centroid);
        }
        
        // Add noise points as individual measurements
        for (size_t i = 0; i < detections.size(); ++i) {
            if (detections[i].cluster_id < 0) {
                merged.push_back(detections[i]);
            }
        }
        
        return merged;
    }

private:
    ClusteringConfig config_;
    double last_processing_time_ms_ = 0.0;
    
    // Spatial index for efficient neighbor queries
    struct GridCell {
        std::vector<size_t> indices;
    };
    std::unordered_map<int64_t, GridCell> spatial_index_;
    double grid_size_ = 0.0;
    
    /**
     * @brief Build spatial index using grid partitioning
     */
    void buildSpatialIndex(const std::vector<Detection>& detections) {
        spatial_index_.clear();
        grid_size_ = config_.epsilon_m;  // Grid cell size matches epsilon
        
        for (size_t i = 0; i < detections.size(); ++i) {
            const auto& det = detections[i];
            if (!det.cartesian_valid) continue;
            
            int64_t key = computeGridKey(det.cartesian.x, det.cartesian.y, det.cartesian.z);
            spatial_index_[key].indices.push_back(i);
        }
    }
    
    /**
     * @brief Compute grid cell key for a position
     */
    int64_t computeGridKey(double x, double y, double z) const {
        int32_t ix = static_cast<int32_t>(std::floor(x / grid_size_));
        int32_t iy = static_cast<int32_t>(std::floor(y / grid_size_));
        int32_t iz = static_cast<int32_t>(std::floor(z / grid_size_));
        
        // Pack into 64-bit key (20 bits each, sufficient for +/- 500km at 1m resolution)
        return (static_cast<int64_t>(ix & 0xFFFFF) << 40) |
               (static_cast<int64_t>(iy & 0xFFFFF) << 20) |
               (static_cast<int64_t>(iz & 0xFFFFF));
    }
    
    /**
     * @brief Get neighboring grid cells
     */
    std::vector<int64_t> getNeighborCells(double x, double y, double z) const {
        std::vector<int64_t> cells;
        cells.reserve(27);  // 3x3x3 neighborhood
        
        int32_t cx = static_cast<int32_t>(std::floor(x / grid_size_));
        int32_t cy = static_cast<int32_t>(std::floor(y / grid_size_));
        int32_t cz = static_cast<int32_t>(std::floor(z / grid_size_));
        
        for (int dx = -1; dx <= 1; ++dx) {
            for (int dy = -1; dy <= 1; ++dy) {
                for (int dz = -1; dz <= 1; ++dz) {
                    int32_t ix = cx + dx;
                    int32_t iy = cy + dy;
                    int32_t iz = cz + dz;
                    
                    int64_t key = (static_cast<int64_t>(ix & 0xFFFFF) << 40) |
                                  (static_cast<int64_t>(iy & 0xFFFFF) << 20) |
                                  (static_cast<int64_t>(iz & 0xFFFFF));
                    cells.push_back(key);
                }
            }
        }
        
        return cells;
    }
    
    /**
     * @brief Find all neighbors within epsilon distance
     */
    std::vector<size_t> regionQuery(const std::vector<Detection>& detections, 
                                    size_t point_idx) {
        std::vector<size_t> neighbors;
        
        const Detection& point = detections[point_idx];
        if (!point.cartesian_valid) return neighbors;
        
        double eps_sq = config_.epsilon_m * config_.epsilon_m;
        
        // Query neighboring grid cells
        auto cells = getNeighborCells(point.cartesian.x, point.cartesian.y, 
                                      point.cartesian.z);
        
        for (int64_t cell_key : cells) {
            auto it = spatial_index_.find(cell_key);
            if (it == spatial_index_.end()) continue;
            
            for (size_t idx : it->second.indices) {
                if (idx == point_idx) continue;
                
                const Detection& other = detections[idx];
                if (!other.cartesian_valid) continue;
                
                // Compute distance
                double dx = point.cartesian.x - other.cartesian.x;
                double dy = point.cartesian.y - other.cartesian.y;
                double dz = point.cartesian.z - other.cartesian.z;
                double dist_sq = dx*dx + dy*dy + dz*dz;
                
                if (dist_sq <= eps_sq) {
                    // Optional velocity check
                    if (config_.use_velocity) {
                        double vel_diff = std::abs(point.radial_velocity_mps - 
                                                  other.radial_velocity_mps);
                        if (vel_diff > config_.max_velocity_diff_mps) {
                            continue;
                        }
                    }
                    
                    neighbors.push_back(idx);
                }
            }
        }
        
        // Include the point itself
        neighbors.push_back(point_idx);
        
        return neighbors;
    }
    
    /**
     * @brief Expand cluster from a core point
     */
    void expandCluster(const std::vector<Detection>& detections,
                      size_t point_idx,
                      std::vector<size_t>& neighbors,
                      int cluster_id,
                      std::vector<int>& cluster_assignment,
                      std::vector<bool>& visited) {
        
        cluster_assignment[point_idx] = cluster_id;
        
        // Use queue for BFS expansion
        std::queue<size_t> to_process;
        for (size_t n : neighbors) {
            to_process.push(n);
        }
        
        while (!to_process.empty()) {
            size_t current = to_process.front();
            to_process.pop();
            
            if (!visited[current]) {
                visited[current] = true;
                
                std::vector<size_t> current_neighbors = regionQuery(detections, current);
                
                if (current_neighbors.size() >= static_cast<size_t>(config_.min_points)) {
                    // Core point, add its neighbors to queue
                    for (size_t n : current_neighbors) {
                        if (!visited[n]) {
                            to_process.push(n);
                        }
                    }
                }
            }
            
            // Add to cluster if not already assigned
            if (cluster_assignment[current] < 0) {
                cluster_assignment[current] = cluster_id;
            }
        }
    }
    
    /**
     * @brief Compute cluster centroids
     */
    void computeCentroids(const std::vector<Detection>& detections,
                          ClusteringResult& result) {
        
        result.centroids.clear();
        result.centroids.reserve(result.clusters.size());
        
        for (const auto& cluster : result.clusters) {
            if (cluster.empty()) continue;
            
            Detection centroid;
            centroid.timestamp_us = detections[cluster[0]].timestamp_us;
            centroid.received_time = detections[cluster[0]].received_time;
            centroid.sensor_id = detections[cluster[0]].sensor_id;
            
            // Average position
            Vec3 sum_pos;
            double sum_range = 0.0;
            double sum_azimuth = 0.0;
            double sum_elevation = 0.0;
            double sum_velocity = 0.0;
            double sum_snr = 0.0;
            double sum_rcs = 0.0;
            double max_snr = -1000.0;
            
            for (size_t idx : cluster) {
                const auto& det = detections[idx];
                
                sum_pos = sum_pos + det.cartesian;
                sum_range += det.range_m;
                sum_azimuth += det.azimuth_deg;
                sum_elevation += det.elevation_deg;
                sum_velocity += det.radial_velocity_mps;
                sum_snr += det.snr_db;
                sum_rcs += det.rcs_dbsm;
                max_snr = std::max(max_snr, det.snr_db);
            }
            
            double n = static_cast<double>(cluster.size());
            
            centroid.cartesian = sum_pos * (1.0 / n);
            centroid.cartesian_valid = true;
            centroid.range_m = sum_range / n;
            centroid.azimuth_deg = sum_azimuth / n;
            centroid.elevation_deg = sum_elevation / n;
            centroid.radial_velocity_mps = sum_velocity / n;
            centroid.snr_db = max_snr;  // Use max SNR for quality
            centroid.rcs_dbsm = sum_rcs / n;
            centroid.cluster_id = static_cast<int32_t>(result.centroids.size());
            
            result.centroids.push_back(centroid);
        }
    }
};

} // namespace clustering
} // namespace tracker
} // namespace cuas

#endif // CUAS_TRACKER_CLUSTERING_DBSCAN_HPP
