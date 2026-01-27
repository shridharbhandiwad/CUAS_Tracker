/**
 * @file track_manager.hpp
 * @brief Track lifecycle management
 * 
 * Handles:
 * - Track initiation (M-out-of-N logic)
 * - Track confirmation
 * - Track coasting
 * - Track deletion
 * - Track ID management
 * 
 * @copyright Defense-grade CUAS Radar Tracker System
 */

#ifndef CUAS_TRACKER_PIPELINE_TRACK_MANAGER_HPP
#define CUAS_TRACKER_PIPELINE_TRACK_MANAGER_HPP

#include "../core/types.hpp"
#include "../core/interfaces.hpp"
#include "../core/logger.hpp"
#include "../config/config.hpp"
#include "../filters/ekf.hpp"
#include "../filters/imm.hpp"
#include "../filters/particle_filter.hpp"
#include "../filters/mht.hpp"

#include <vector>
#include <memory>
#include <unordered_map>
#include <queue>
#include <algorithm>

namespace cuas {
namespace tracker {
namespace pipeline {

/**
 * @brief Track Manager
 * 
 * Manages the full lifecycle of tracks from initiation to deletion.
 */
class TrackManager : public IPipelineStage {
public:
    TrackManager() = default;
    ~TrackManager() override = default;
    
    std::string getName() const override { return "TrackManager"; }
    
    bool initialize(const TrackerConfig& config) override {
        config_ = config.track_management;
        filter_config_ = config.filter;
        
        next_track_id_ = config_.initial_track_id;
        
        // Pre-allocate track storage
        tracks_.reserve(config.system.max_tracks);
        filters_.reserve(config.system.max_tracks);
        
        LOG_INFO("Track Manager initialized: M=", config_.confirmation_m, 
                 ", N=", config_.confirmation_n);
        return true;
    }
    
    void process() override {
        // Process is called externally
    }
    
    void reset() override {
        tracks_.clear();
        filters_.clear();
        next_track_id_ = config_.initial_track_id;
        // Clear queue by swapping with empty
        std::queue<uint64_t> empty_queue;
        std::swap(recycled_ids_, empty_queue);
        last_processing_time_ms_ = 0.0;
    }
    
    double getLastProcessingTimeMs() const override {
        return last_processing_time_ms_;
    }
    
    /**
     * @brief Get all active tracks
     */
    std::vector<Track>& getTracks() { return tracks_; }
    const std::vector<Track>& getTracks() const { return tracks_; }
    
    /**
     * @brief Get filters for all tracks
     */
    std::vector<std::unique_ptr<IFilter>>& getFilters() { return filters_; }
    const std::vector<std::unique_ptr<IFilter>>& getFilters() const { return filters_; }
    
    /**
     * @brief Initiate new track from measurement
     */
    void initiateTrack(const Detection& measurement) {
        Track track;
        track.track_id = allocateTrackId();
        
        // Initial state from measurement
        StateVector state;
        state.position = measurement.cartesian;
        state.velocity = Vec3(0, 0, 0);  // Unknown initial velocity
        
        // Add radial velocity component if available
        if (std::abs(measurement.radial_velocity_mps) > 0.1) {
            // Estimate velocity direction from position (radial component)
            double range = measurement.range_m;
            if (range > 1.0) {
                double vr = measurement.radial_velocity_mps;
                // Radial velocity projects onto position vector direction
                state.velocity.x = vr * measurement.cartesian.x / range;
                state.velocity.y = vr * measurement.cartesian.y / range;
                state.velocity.z = vr * measurement.cartesian.z / range;
            }
        }
        
        track.state = state;
        track.covariance = Covariance6x6::defaultInit(
            filter_config_.initial_position_variance,
            filter_config_.initial_velocity_variance
        );
        
        // Track management
        track.status = TrackStatus::TENTATIVE;
        track.age_frames = 0;
        track.hits = 1;
        track.misses = 0;
        track.consecutive_misses = 0;
        track.creation_time = now();
        track.last_update_time = now();
        track.confidence = 0.3;  // Initial low confidence
        
        // Classification
        track.classification.label = Classification::UNKNOWN;
        track.classification.confidence = 0.0;
        
        // Sensor source
        track.sensor_sources.push_back(measurement.sensor_id);
        
        // Threat metadata
        track.min_range_m = measurement.range_m;
        track.max_speed_mps = state.velocity.norm();
        track.approaching = (measurement.radial_velocity_mps < 0);
        
        // Add history entry
        track.addHistoryEntry(state, measurement.radial_velocity_mps);
        
        // Create filter
        auto filter = createFilter();
        filter->initialize(state, track.covariance);
        
        tracks_.push_back(std::move(track));
        filters_.push_back(std::move(filter));
        
        LOG_DEBUG("Initiated track ", tracks_.back().track_id, 
                  " at (", state.position.x, ", ", state.position.y, ", ", state.position.z, ")");
    }
    
    /**
     * @brief Update track with measurement
     */
    void updateTrack(size_t track_idx, const Detection& measurement, double nis) {
        if (track_idx >= tracks_.size()) return;
        
        Track& track = tracks_[track_idx];
        
        // Get updated state from filter
        if (track_idx < filters_.size() && filters_[track_idx]) {
            track.state = filters_[track_idx]->getState();
            track.covariance = filters_[track_idx]->getCovariance();
        }
        
        // Update management counters
        track.hits++;
        track.consecutive_misses = 0;
        track.last_update_time = now();
        track.innovation_sq = nis;
        
        // Update confidence
        track.confidence = std::min(1.0, track.confidence + config_.confidence_hit_boost);
        
        // Update status based on M-out-of-N logic
        updateTrackStatus(track);
        
        // Update sensor sources
        if (std::find(track.sensor_sources.begin(), track.sensor_sources.end(), 
                     measurement.sensor_id) == track.sensor_sources.end()) {
            track.sensor_sources.push_back(measurement.sensor_id);
        }
        
        // Update threat metadata
        track.min_range_m = std::min(track.min_range_m, measurement.range_m);
        track.max_speed_mps = std::max(track.max_speed_mps, track.state.velocity.norm());
        track.approaching = (measurement.radial_velocity_mps < 0);
        
        // Add history entry
        track.addHistoryEntry(track.state, measurement.radial_velocity_mps);
    }
    
    /**
     * @brief Handle track miss (no measurement associated)
     */
    void markTrackMissed(size_t track_idx) {
        if (track_idx >= tracks_.size()) return;
        
        Track& track = tracks_[track_idx];
        
        track.misses++;
        track.consecutive_misses++;
        
        // Decay confidence
        track.confidence *= config_.confidence_decay_rate;
        
        // Update status
        if (track.consecutive_misses >= config_.max_coasting_frames) {
            track.status = TrackStatus::COASTING;
        }
        
        if (track.consecutive_misses >= config_.deletion_frames) {
            track.status = TrackStatus::LOST;
        }
    }
    
    /**
     * @brief Predict all tracks forward
     */
    void predictAll(double dt) {
        for (size_t i = 0; i < tracks_.size(); ++i) {
            if (tracks_[i].status != TrackStatus::LOST && i < filters_.size()) {
                filters_[i]->predict(dt);
                
                // Update track state from filter prediction
                tracks_[i].state = filters_[i]->getState();
                tracks_[i].covariance = filters_[i]->getCovariance();
            }
        }
    }
    
    /**
     * @brief Age all tracks and delete lost ones
     */
    void ageAndPrune() {
        auto start_time = now();
        
        // Age all tracks
        for (auto& track : tracks_) {
            track.age_frames++;
            
            // Check for deletion based on low confidence
            if (track.confidence < config_.min_confidence_threshold &&
                track.status == TrackStatus::TENTATIVE) {
                track.status = TrackStatus::LOST;
            }
        }
        
        // Remove lost tracks
        size_t original_count = tracks_.size();
        
        for (size_t i = 0; i < tracks_.size(); ) {
            if (tracks_[i].status == TrackStatus::LOST) {
                // Recycle track ID if configured
                if (config_.recycle_track_ids) {
                    recycled_ids_.push(tracks_[i].track_id);
                }
                
                LOG_DEBUG("Deleted track ", tracks_[i].track_id, 
                         " (age=", tracks_[i].age_frames, 
                         ", hits=", tracks_[i].hits, ")");
                
                // Remove track and filter (swap with last for O(1))
                tracks_[i] = std::move(tracks_.back());
                tracks_.pop_back();
                
                if (i < filters_.size()) {
                    filters_[i] = std::move(filters_.back());
                    filters_.pop_back();
                }
            } else {
                ++i;
            }
        }
        
        if (tracks_.size() < original_count) {
            LOG_DEBUG("Pruned ", original_count - tracks_.size(), " tracks");
        }
        
        auto end_time = now();
        last_processing_time_ms_ = toSeconds(end_time - start_time) * 1000.0;
    }
    
    /**
     * @brief Get confirmed tracks only
     */
    std::vector<Track> getConfirmedTracks() const {
        std::vector<Track> confirmed;
        for (const auto& track : tracks_) {
            if (track.status == TrackStatus::CONFIRMED ||
                track.status == TrackStatus::COASTING) {
                confirmed.push_back(track);
            }
        }
        return confirmed;
    }
    
    /**
     * @brief Get track count by status
     */
    size_t countByStatus(TrackStatus status) const {
        return std::count_if(tracks_.begin(), tracks_.end(),
                            [status](const Track& t) { return t.status == status; });
    }
    
    /**
     * @brief Find track by ID
     */
    Track* findTrack(uint64_t track_id) {
        for (auto& track : tracks_) {
            if (track.track_id == track_id) {
                return &track;
            }
        }
        return nullptr;
    }
    
    size_t getTrackIndex(uint64_t track_id) const {
        for (size_t i = 0; i < tracks_.size(); ++i) {
            if (tracks_[i].track_id == track_id) {
                return i;
            }
        }
        return tracks_.size();  // Invalid index
    }

private:
    TrackManagementConfig config_;
    FilterConfig filter_config_;
    std::vector<Track> tracks_;
    std::vector<std::unique_ptr<IFilter>> filters_;
    uint64_t next_track_id_ = 1;
    std::queue<uint64_t> recycled_ids_;
    double last_processing_time_ms_ = 0.0;
    
    /**
     * @brief Allocate a new track ID
     */
    uint64_t allocateTrackId() {
        if (config_.recycle_track_ids && !recycled_ids_.empty()) {
            uint64_t id = recycled_ids_.front();
            recycled_ids_.pop();
            return id;
        }
        return next_track_id_++;
    }
    
    /**
     * @brief Create filter based on configuration
     */
    std::unique_ptr<IFilter> createFilter() {
        switch (filter_config_.type) {
            case FilterType::EKF: {
                auto ekf = std::make_unique<filters::EKF>();
                ekf->setProcessNoise(std::sqrt(filter_config_.process_noise_velocity));
                return ekf;
            }
            case FilterType::IMM:
                return std::make_unique<filters::IMMFilter>();
            case FilterType::PF: {
                auto pf = std::make_unique<filters::ParticleFilter>(filter_config_.num_particles);
                pf->setProcessNoise(std::sqrt(filter_config_.process_noise_velocity));
                return pf;
            }
            case FilterType::MHT:
                return std::make_unique<filters::MHTFilter>();
            default:
                return std::make_unique<filters::EKF>();
        }
    }
    
    /**
     * @brief Update track status based on M-out-of-N logic
     */
    void updateTrackStatus(Track& track) {
        if (track.status == TrackStatus::TENTATIVE) {
            // Check M-out-of-N confirmation
            // We check if we've had M hits within the last N frames
            // Simplified: check if hits >= M and age >= N-M (enough frames have passed)
            
            if (track.hits >= static_cast<uint32_t>(config_.confirmation_m) &&
                track.age_frames >= static_cast<uint32_t>(config_.confirmation_n - config_.confirmation_m)) {
                track.status = TrackStatus::CONFIRMED;
                track.confidence = std::max(track.confidence, 0.7);
                LOG_INFO("Track ", track.track_id, " confirmed (", 
                        track.hits, " hits in ", track.age_frames, " frames)");
            }
        }
        
        // Upgrade from coasting to confirmed on new measurement
        if (track.status == TrackStatus::COASTING && track.consecutive_misses == 0) {
            track.status = TrackStatus::CONFIRMED;
        }
    }
};

} // namespace pipeline
} // namespace tracker
} // namespace cuas

#endif // CUAS_TRACKER_PIPELINE_TRACK_MANAGER_HPP
