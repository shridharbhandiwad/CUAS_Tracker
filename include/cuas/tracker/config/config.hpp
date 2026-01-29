/**
 * @file config.hpp
 * @brief Configuration structures and YAML/JSON parser
 * 
 * Defines all configuration parameters for the tracker system.
 * Supports both YAML and JSON configuration files.
 * 
 * @copyright Defense-grade CUAS Radar Tracker System
 */

#ifndef CUAS_TRACKER_CONFIG_CONFIG_HPP
#define CUAS_TRACKER_CONFIG_CONFIG_HPP

#include "../core/interfaces.hpp"
#include <string>
#include <vector>
#include <map>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <algorithm>
#include <cctype>

namespace cuas {
namespace tracker {

//=============================================================================
// CONFIGURATION STRUCTURES
//=============================================================================

/**
 * @brief Preprocessing configuration
 */
struct PreprocessingConfig {
    // Coordinate conversion
    bool enable_coordinate_conversion = true;
    
    // Gating thresholds
    double min_snr_db = 10.0;           // Minimum SNR for valid detection
    double max_range_m = 10000.0;       // Maximum range
    double min_range_m = 10.0;          // Minimum range
    double max_elevation_deg = 89.0;    // Maximum elevation
    double min_elevation_deg = -10.0;   // Minimum elevation
    
    // Timestamp handling
    bool normalize_timestamps = true;
    double max_timestamp_age_s = 0.5;   // Maximum age of detection
};

/**
 * @brief Clustering configuration (DBSCAN)
 */
struct ClusteringConfig {
    bool enabled = true;
    double epsilon_m = 5.0;             // DBSCAN neighborhood radius (meters)
    int min_points = 2;                 // Minimum points for cluster
    double max_velocity_diff_mps = 5.0; // Max velocity difference in cluster
    bool use_velocity = true;           // Include velocity in clustering
};

/**
 * @brief Filter configuration
 */
struct FilterConfig {
    // Filter selection
    FilterType type = FilterType::EKF;
    
    // EKF parameters
    double process_noise_position = 1.0;    // Position process noise (m^2)
    double process_noise_velocity = 5.0;    // Velocity process noise ((m/s)^2)
    double measurement_noise_range = 5.0;   // Range measurement noise (m)
    double measurement_noise_azimuth = 0.5; // Azimuth noise (deg)
    double measurement_noise_elevation = 0.5; // Elevation noise (deg)
    
    // IMM parameters (if enabled)
    int num_models = 2;                     // Number of models (CV, CA)
    std::vector<double> model_transition_prob = {0.98, 0.02}; // Transition matrix diagonal
    double ca_process_noise = 2.0;          // CA model process noise
    
    // Particle filter parameters
    int num_particles = 100;
    double resampling_threshold = 0.5;      // ESS threshold for resampling
    
    // Initial covariance
    double initial_position_variance = 100.0;
    double initial_velocity_variance = 25.0;
};

/**
 * @brief Association configuration
 */
struct AssociationConfig {
    AssociationType type = AssociationType::NEAREST_NEIGHBOR;
    
    // Gating
    double gating_threshold_chi2 = 9.21;    // Chi-squared threshold (3 DOF, 99%)
    double max_distance_m = 100.0;          // Maximum Euclidean distance
    
    // GNN parameters
    bool use_hungarian = true;              // Use Hungarian algorithm for GNN
    
    // JPDA parameters
    double clutter_density = 1e-6;          // Clutter spatial density
    double detection_probability = 0.9;     // Detection probability
    
    // MHT parameters
    int max_hypotheses = 100;
    int n_scan_pruning = 3;                 // N-scan pruning depth
    double hypothesis_pruning_threshold = 0.01;
};

/**
 * @brief Track management configuration
 */
struct TrackManagementConfig {
    // M-out-of-N logic
    int confirmation_m = 3;             // Hits required for confirmation
    int confirmation_n = 5;             // Window for confirmation
    
    // Coasting/deletion
    int max_coasting_frames = 10;       // Max frames without update
    int deletion_frames = 15;           // Frames to mark as lost
    
    // Track quality
    double min_confidence_threshold = 0.3;  // Minimum confidence to maintain
    double confidence_decay_rate = 0.95;    // Per-frame confidence decay
    double confidence_hit_boost = 0.2;      // Confidence increase on hit
    
    // ID management
    uint64_t initial_track_id = 1;
    bool recycle_track_ids = false;     // Recycle IDs of deleted tracks
};

/**
 * @brief Classification configuration
 */
struct ClassificationConfig {
    bool enabled = true;
    std::string type = "rule_based";    // "rule_based" or "ml"
    
    // Rule-based thresholds
    double drone_min_speed_mps = 1.0;
    double drone_max_speed_mps = 50.0;
    double drone_hover_threshold_mps = 2.0;
    double drone_speed_variance_threshold = 10.0;
    
    double bird_min_speed_mps = 5.0;
    double bird_max_speed_mps = 25.0;
    double bird_erratic_threshold = 20.0;  // Speed variance for erratic motion
    
    // Micro-Doppler features (placeholder)
    bool use_micro_doppler = false;
    
    // ML model path (for future use)
    std::string ml_model_path = "";
    
    // History requirements
    int min_history_samples = 10;
};

/**
 * @brief Network configuration
 */
struct NetworkConfig {
    // Detection input
    std::string detection_ip = "0.0.0.0";
    int detection_port = 5000;
    int detection_buffer_size = 65536;
    
    // Track output
    std::string track_ip = "127.0.0.1";
    int track_port = 5001;
    bool track_broadcast = false;
    
    // Socket options
    int receive_timeout_ms = 100;
    bool enable_reuse_addr = true;
};

/**
 * @brief System configuration
 */
struct SystemConfig {
    // Threading
    int num_worker_threads = 4;
    bool pin_threads_to_cores = false;
    
    // Memory
    int max_tracks = 1000;
    int max_detections_per_frame = 500;
    int detection_queue_size = 1024;
    int track_queue_size = 256;
    
    // Timing
    double tracker_cycle_rate_hz = 20.0;
    
    // Logging
    std::string log_level = "INFO";
    std::string log_file = "";
    bool log_to_console = true;
    
    // Sensor configuration
    std::vector<uint32_t> enabled_sensors = {1};
    
    // Radar position (for coordinate transforms)
    double radar_latitude_deg = 0.0;
    double radar_longitude_deg = 0.0;
    double radar_altitude_m = 0.0;
};

/**
 * @brief Master tracker configuration
 */
struct TrackerConfig {
    PreprocessingConfig preprocessing;
    ClusteringConfig clustering;
    FilterConfig filter;
    AssociationConfig association;
    TrackManagementConfig track_management;
    ClassificationConfig classification;
    NetworkConfig network;
    SystemConfig system;
    
    // Load from file
    static TrackerConfig loadFromFile(const std::string& filename);
    
    // Save to file
    void saveToFile(const std::string& filename) const;
    
    // Validate configuration
    bool validate() const;
};

//=============================================================================
// SIMPLE CONFIG PARSER (YAML-LIKE)
//=============================================================================

/**
 * @brief Simple configuration file parser
 * 
 * Supports a YAML-like syntax:
 *   key: value
 *   section:
 *     nested_key: nested_value
 */
class ConfigParser {
public:
    using ValueMap = std::map<std::string, std::string>;
    using SectionMap = std::map<std::string, ValueMap>;
    
    /**
     * @brief Parse configuration file
     */
    bool parse(const std::string& filename);
    
    /**
     * @brief Get string value
     */
    std::string getString(const std::string& section, const std::string& key, 
                          const std::string& default_value = "") const;
    
    /**
     * @brief Get integer value
     */
    int getInt(const std::string& section, const std::string& key, int default_value = 0) const;
    
    /**
     * @brief Get double value
     */
    double getDouble(const std::string& section, const std::string& key, 
                     double default_value = 0.0) const;
    
    /**
     * @brief Get boolean value
     */
    bool getBool(const std::string& section, const std::string& key, 
                 bool default_value = false) const;
    
    /**
     * @brief Check if section exists
     */
    bool hasSection(const std::string& section) const;
    
    /**
     * @brief Check if key exists
     */
    bool hasKey(const std::string& section, const std::string& key) const;
    
    /**
     * @brief Get parse error
     */
    const std::string& getError() const { return error_; }
    
    /**
     * @brief Get all sections
     */
    const SectionMap& getSections() const { return sections_; }

private:
    SectionMap sections_;
    std::string error_;
    
    static std::string trim(const std::string& s);
    static std::string buildSectionPath(const std::vector<std::string>& stack);
};


} // namespace tracker
} // namespace cuas

#endif // CUAS_TRACKER_CONFIG_CONFIG_HPP
