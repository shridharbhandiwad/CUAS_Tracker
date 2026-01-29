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
    
    bool initialize(const TrackerConfig& config) override;
    
    void process() override {
        // Process is called externally
    }
    
    void reset() override;
    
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
    void initiateTrack(const Detection& measurement);
    
    /**
     * @brief Update track with measurement
     */
    void updateTrack(size_t track_idx, const Detection& measurement, double nis);
    
    /**
     * @brief Handle track miss (no measurement associated)
     */
    void markTrackMissed(size_t track_idx);
    
    /**
     * @brief Predict all tracks forward
     */
    void predictAll(double dt);
    
    /**
     * @brief Age all tracks and delete lost ones
     */
    void ageAndPrune();
    
    /**
     * @brief Get confirmed tracks only
     */
    std::vector<Track> getConfirmedTracks() const;
    
    /**
     * @brief Get track count by status
     */
    size_t countByStatus(TrackStatus status) const;
    
    /**
     * @brief Find track by ID
     */
    Track* findTrack(uint64_t track_id);
    
    size_t getTrackIndex(uint64_t track_id) const;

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
    uint64_t allocateTrackId();
    
    /**
     * @brief Create filter based on configuration
     */
    std::unique_ptr<IFilter> createFilter();
    
    /**
     * @brief Update track status based on M-out-of-N logic
     */
    void updateTrackStatus(Track& track);
};

} // namespace pipeline
} // namespace tracker
} // namespace cuas

#endif // CUAS_TRACKER_PIPELINE_TRACK_MANAGER_HPP
