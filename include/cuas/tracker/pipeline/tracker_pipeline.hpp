/**
 * @file tracker_pipeline.hpp
 * @brief Main tracker pipeline orchestration
 * 
 * Coordinates all pipeline stages:
 * 1. Detection receiving
 * 2. Preprocessing
 * 3. Clustering
 * 4. Prediction
 * 5. Association
 * 6. Update
 * 7. Track management
 * 8. Classification
 * 9. Track publishing
 * 
 * @copyright Defense-grade CUAS Radar Tracker System
 */

#ifndef CUAS_TRACKER_PIPELINE_TRACKER_PIPELINE_HPP
#define CUAS_TRACKER_PIPELINE_TRACKER_PIPELINE_HPP

#include "../core/platform.hpp"
#include "../core/types.hpp"
#include "../core/interfaces.hpp"
#include "../core/logger.hpp"
#include "../core/memory_pool.hpp"
#include "../config/config.hpp"

#include "../io/udp_transport.hpp"
#include "preprocessing.hpp"
#include "../clustering/dbscan.hpp"
#include "track_manager.hpp"
#include "../association/associator.hpp"
#include "../classification/classifier.hpp"

#include <vector>
#include <memory>
#include <chrono>
#include <atomic>
#include <thread>

namespace cuas {
namespace tracker {
namespace pipeline {

/**
 * @brief Pipeline statistics
 */
struct PipelineStats {
    uint64_t frames_processed = 0;
    uint64_t detections_received = 0;
    uint64_t tracks_initiated = 0;
    uint64_t tracks_confirmed = 0;
    uint64_t tracks_deleted = 0;
    uint64_t tracks_published = 0;
    
    double avg_cycle_time_ms = 0.0;
    double max_cycle_time_ms = 0.0;
    double avg_detections_per_frame = 0.0;
    
    Timestamp last_update_time;
};

/**
 * @brief Main tracker pipeline
 */
class TrackerPipeline {
public:
    TrackerPipeline() = default;
    ~TrackerPipeline() { stop(); }
    
    /**
     * @brief Initialize pipeline with configuration
     */
    bool initialize(const TrackerConfig& config);
    
    /**
     * @brief Run single processing cycle
     */
    void processCycle();
    
    /**
     * @brief Start continuous processing thread
     */
    void start();
    
    /**
     * @brief Stop processing thread
     */
    void stop();
    
    /**
     * @brief Check if pipeline is running
     */
    bool isRunning() const { return running_; }
    
    /**
     * @brief Get pipeline statistics
     */
    const PipelineStats& getStats() const { return stats_; }
    
    /**
     * @brief Get current tracks
     */
    const std::vector<Track>& getTracks() const {
        return track_manager_.getTracks();
    }
    
    /**
     * @brief Get confirmed tracks
     */
    std::vector<Track> getConfirmedTracks() const {
        return track_manager_.getConfirmedTracks();
    }
    
    /**
     * @brief Get configuration
     */
    const TrackerConfig& getConfig() const { return config_; }

private:
    TrackerConfig config_;
    bool initialized_ = false;
    std::atomic<bool> running_{false};
    std::thread processing_thread_;
    
    // I/O
    std::unique_ptr<io::UDPDetectionReceiver> receiver_;
    std::unique_ptr<io::UDPTrackPublisher> publisher_;
    
    // Processing stages
    Preprocessor preprocessor_;
    clustering::DBSCANClusterer clusterer_;
    TrackManager track_manager_;
    std::unique_ptr<IAssociator> associator_;
    std::unique_ptr<IClassifier> classifier_;
    MeasurementNoiseCalculator noise_calculator_;
    
    // Buffers
    std::vector<Detection> detections_;
    std::vector<Detection> measurements_;
    
    // Timing
    Timestamp last_cycle_time_;
    uint64_t cycle_period_us_ = 50000;  // 20 Hz default
    
    // Statistics
    PipelineStats stats_;
    
    /**
     * @brief Initialize I/O components
     */
    bool initializeIO();
    
    /**
     * @brief Initialize processing components
     */
    bool initializeProcessing();
    
    /**
     * @brief Publish tracks to C2
     */
    void publishTracks();
    
    /**
     * @brief Parse log level string
     */
    LogLevel parseLogLevel(const std::string& level);
};

} // namespace pipeline
} // namespace tracker
} // namespace cuas

#endif // CUAS_TRACKER_PIPELINE_TRACKER_PIPELINE_HPP
