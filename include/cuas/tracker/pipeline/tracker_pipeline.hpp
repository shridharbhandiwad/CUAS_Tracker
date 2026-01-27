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
    bool initialize(const TrackerConfig& config) {
        config_ = config;
        
        // Configure logging
        Logger::instance().setLevel(parseLogLevel(config.system.log_level));
        if (!config.system.log_file.empty()) {
            Logger::instance().setFileOutput(config.system.log_file);
        }
        Logger::instance().setConsoleOutput(config.system.log_to_console);
        Logger::instance().setModule("Tracker");
        
        LOG_INFO("Initializing CUAS Radar Tracker Pipeline");
        
        // Initialize components
        if (!initializeIO()) return false;
        if (!initializeProcessing()) return false;
        
        cycle_period_us_ = static_cast<uint64_t>(
            1000000.0 / config.system.tracker_cycle_rate_hz);
        
        initialized_ = true;
        LOG_INFO("Pipeline initialized successfully");
        return true;
    }
    
    /**
     * @brief Run single processing cycle
     */
    void processCycle() {
        if (!initialized_) return;
        
        auto cycle_start = now();
        
        // 1. Receive detections
        detections_.clear();
        size_t received = receiver_->receive(detections_, 
            config_.system.max_detections_per_frame);
        
        stats_.detections_received += received;
        
        // 2. Preprocess detections
        if (!detections_.empty()) {
            preprocessor_.processDetections(detections_);
        }
        
        // 3. Clustering
        clustering::ClusteringResult cluster_result;
        if (!detections_.empty() && config_.clustering.enabled) {
            cluster_result = clusterer_.cluster(detections_);
            // Use centroids as measurements
            measurements_ = clusterer_.getMergedMeasurements(detections_, cluster_result);
        } else {
            measurements_ = detections_;
        }
        
        // 4. Compute prediction time step
        auto current_time = now();
        double dt = last_cycle_time_.time_since_epoch().count() > 0 ?
            toSeconds(current_time - last_cycle_time_) : 0.05;  // Default 50ms
        dt = std::min(dt, 1.0);  // Cap at 1 second
        last_cycle_time_ = current_time;
        
        // 5. Predict all tracks
        track_manager_.predictAll(dt);
        
        // 6. Association
        auto& tracks = track_manager_.getTracks();
        auto& filters = track_manager_.getFilters();
        
        associator_->setFilters(filters);
        
        AssociationBatch assoc_result;
        if (!measurements_.empty()) {
            assoc_result = associator_->associate(tracks, measurements_, 
                config_.association.gating_threshold_chi2);
        } else {
            // No measurements - all tracks missed
            for (const auto& track : tracks) {
                assoc_result.unassociated_tracks.push_back(track.track_id);
            }
        }
        
        // 7. Update associated tracks
        for (size_t t = 0; t < tracks.size(); ++t) {
            const auto& assoc = assoc_result.track_to_measurement[t];
            
            if (assoc.measurement_idx >= 0) {
                // Track has measurement - update filter
                const auto& meas = measurements_[assoc.measurement_idx];
                math::Mat3 R = noise_calculator_.computeNoise(meas);
                
                double nis = filters[t]->update(meas.cartesian, R);
                track_manager_.updateTrack(t, meas, nis);
            }
        }
        
        // 8. Mark missed tracks
        for (uint64_t track_id : assoc_result.unassociated_tracks) {
            size_t idx = track_manager_.getTrackIndex(track_id);
            if (idx < tracks.size()) {
                track_manager_.markTrackMissed(idx);
            }
        }
        
        // 9. Initiate new tracks from unassociated measurements
        for (int meas_idx : assoc_result.unassociated_measurements) {
            track_manager_.initiateTrack(measurements_[meas_idx]);
            stats_.tracks_initiated++;
        }
        
        // 10. Age and prune tracks
        track_manager_.ageAndPrune();
        
        // 11. Classification
        if (config_.classification.enabled) {
            for (auto& track : track_manager_.getTracks()) {
                track.classification = classifier_->classify(track);
            }
        }
        
        // 12. Publish confirmed tracks
        publishTracks();
        
        // Update statistics
        stats_.frames_processed++;
        
        auto cycle_end = now();
        double cycle_time_ms = toSeconds(cycle_end - cycle_start) * 1000.0;
        stats_.avg_cycle_time_ms = (stats_.avg_cycle_time_ms * (stats_.frames_processed - 1) 
            + cycle_time_ms) / stats_.frames_processed;
        stats_.max_cycle_time_ms = std::max(stats_.max_cycle_time_ms, cycle_time_ms);
        stats_.avg_detections_per_frame = 
            static_cast<double>(stats_.detections_received) / stats_.frames_processed;
        stats_.last_update_time = now();
        
        if (stats_.frames_processed % 100 == 0) {
            LOG_INFO("Frame ", stats_.frames_processed, 
                    ": ", tracks.size(), " tracks, ",
                    track_manager_.countByStatus(TrackStatus::CONFIRMED), " confirmed, ",
                    cycle_time_ms, "ms");
        }
    }
    
    /**
     * @brief Start continuous processing thread
     */
    void start() {
        if (!initialized_ || running_) return;
        
        running_ = true;
        processing_thread_ = std::thread([this]() {
            LOG_INFO("Tracker processing thread started");
            
            while (running_) {
                auto cycle_start = std::chrono::steady_clock::now();
                
                processCycle();
                
                // Rate limiting
                auto cycle_end = std::chrono::steady_clock::now();
                auto elapsed = std::chrono::duration_cast<std::chrono::microseconds>(
                    cycle_end - cycle_start).count();
                
                if (elapsed < static_cast<long>(cycle_period_us_)) {
                    std::this_thread::sleep_for(
                        std::chrono::microseconds(cycle_period_us_ - elapsed));
                }
            }
            
            LOG_INFO("Tracker processing thread stopped");
        });
    }
    
    /**
     * @brief Stop processing thread
     */
    void stop() {
        if (!running_) return;
        
        running_ = false;
        
        if (processing_thread_.joinable()) {
            processing_thread_.join();
        }
        
        if (publisher_) publisher_->shutdown();
        if (receiver_) receiver_->shutdown();
    }
    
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
    bool initializeIO() {
        // Detection receiver
        receiver_ = std::make_unique<io::UDPDetectionReceiver>();
        if (!receiver_->initializeWithConfig(
                config_.network.detection_ip,
                config_.network.detection_port,
                config_.network.receive_timeout_ms,
                config_.network.detection_buffer_size)) {
            LOG_ERROR("Failed to initialize detection receiver");
            return false;
        }
        
        // Track publisher
        publisher_ = std::make_unique<io::UDPTrackPublisher>();
        if (!publisher_->initializeWithConfig(
                config_.network.track_ip,
                config_.network.track_port,
                config_.network.track_broadcast)) {
            LOG_ERROR("Failed to initialize track publisher");
            return false;
        }
        
        return true;
    }
    
    /**
     * @brief Initialize processing components
     */
    bool initializeProcessing() {
        // Preprocessor
        if (!preprocessor_.initialize(config_)) {
            LOG_ERROR("Failed to initialize preprocessor");
            return false;
        }
        
        // Clustering
        if (!clusterer_.initialize(config_)) {
            LOG_ERROR("Failed to initialize clusterer");
            return false;
        }
        
        // Track manager
        if (!track_manager_.initialize(config_)) {
            LOG_ERROR("Failed to initialize track manager");
            return false;
        }
        
        // Associator
        associator_ = association::createAssociator(config_.association.type);
        dynamic_cast<association::BaseAssociator*>(associator_.get())
            ->setMeasurementNoiseCalculator(&noise_calculator_);
        
        // Classifier
        classifier_ = classification::createClassifier(config_.classification);
        
        // Noise calculator
        noise_calculator_.initialize(config_.filter);
        
        return true;
    }
    
    /**
     * @brief Publish tracks to C2
     */
    void publishTracks() {
        auto confirmed = track_manager_.getConfirmedTracks();
        
        for (const auto& track : confirmed) {
            TrackMessage msg = TrackMessage::fromTrack(track);
            
            if (publisher_->publish(msg)) {
                stats_.tracks_published++;
            }
        }
    }
    
    /**
     * @brief Parse log level string
     */
    LogLevel parseLogLevel(const std::string& level) {
        std::string lower = level;
        std::transform(lower.begin(), lower.end(), lower.begin(), ::tolower);
        
        if (lower == "trace") return LogLevel::TRACE;
        if (lower == "debug") return LogLevel::DEBUG;
        if (lower == "info") return LogLevel::INFO;
        if (lower == "warn" || lower == "warning") return LogLevel::WARN;
        if (lower == "error") return LogLevel::ERROR;
        if (lower == "fatal") return LogLevel::FATAL;
        if (lower == "off") return LogLevel::OFF;
        
        return LogLevel::INFO;
    }
};

} // namespace pipeline
} // namespace tracker
} // namespace cuas

#endif // CUAS_TRACKER_PIPELINE_TRACKER_PIPELINE_HPP
