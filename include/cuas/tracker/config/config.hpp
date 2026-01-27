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
    bool parse(const std::string& filename) {
        std::ifstream file(filename);
        if (!file.is_open()) {
            error_ = "Failed to open file: " + filename;
            return false;
        }
        
        std::string line;
        std::string current_section = "global";
        int indent_level = 0;
        std::vector<std::string> section_stack;
        section_stack.push_back("global");
        
        while (std::getline(file, line)) {
            // Skip empty lines and comments
            std::string trimmed = trim(line);
            if (trimmed.empty() || trimmed[0] == '#') {
                continue;
            }
            
            // Calculate indentation
            int new_indent = 0;
            for (char c : line) {
                if (c == ' ') new_indent++;
                else if (c == '\t') new_indent += 2;
                else break;
            }
            
            // Handle section changes based on indentation
            while (new_indent < indent_level && section_stack.size() > 1) {
                section_stack.pop_back();
                indent_level -= 2;
            }
            
            // Parse key: value
            size_t colon_pos = trimmed.find(':');
            if (colon_pos == std::string::npos) {
                continue;  // Skip malformed lines
            }
            
            std::string key = trim(trimmed.substr(0, colon_pos));
            std::string value = trim(trimmed.substr(colon_pos + 1));
            
            if (value.empty()) {
                // New section
                section_stack.push_back(key);
                current_section = buildSectionPath(section_stack);
                indent_level = new_indent + 2;
            } else {
                // Key-value pair
                current_section = buildSectionPath(section_stack);
                sections_[current_section][key] = value;
            }
        }
        
        return true;
    }
    
    /**
     * @brief Get string value
     */
    std::string getString(const std::string& section, const std::string& key, 
                          const std::string& default_value = "") const {
        auto sit = sections_.find(section);
        if (sit == sections_.end()) return default_value;
        
        auto kit = sit->second.find(key);
        if (kit == sit->second.end()) return default_value;
        
        return kit->second;
    }
    
    /**
     * @brief Get integer value
     */
    int getInt(const std::string& section, const std::string& key, int default_value = 0) const {
        std::string val = getString(section, key, "");
        if (val.empty()) return default_value;
        try {
            return std::stoi(val);
        } catch (...) {
            return default_value;
        }
    }
    
    /**
     * @brief Get double value
     */
    double getDouble(const std::string& section, const std::string& key, 
                     double default_value = 0.0) const {
        std::string val = getString(section, key, "");
        if (val.empty()) return default_value;
        try {
            return std::stod(val);
        } catch (...) {
            return default_value;
        }
    }
    
    /**
     * @brief Get boolean value
     */
    bool getBool(const std::string& section, const std::string& key, 
                 bool default_value = false) const {
        std::string val = getString(section, key, "");
        if (val.empty()) return default_value;
        
        std::string lower = val;
        std::transform(lower.begin(), lower.end(), lower.begin(), ::tolower);
        return lower == "true" || lower == "yes" || lower == "1" || lower == "on";
    }
    
    /**
     * @brief Check if section exists
     */
    bool hasSection(const std::string& section) const {
        return sections_.find(section) != sections_.end();
    }
    
    /**
     * @brief Check if key exists
     */
    bool hasKey(const std::string& section, const std::string& key) const {
        auto sit = sections_.find(section);
        if (sit == sections_.end()) return false;
        return sit->second.find(key) != sit->second.end();
    }
    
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
    
    static std::string trim(const std::string& s) {
        size_t start = s.find_first_not_of(" \t\r\n");
        if (start == std::string::npos) return "";
        size_t end = s.find_last_not_of(" \t\r\n");
        return s.substr(start, end - start + 1);
    }
    
    static std::string buildSectionPath(const std::vector<std::string>& stack) {
        if (stack.empty()) return "global";
        if (stack.size() == 1) return stack[0];
        
        std::string path;
        for (size_t i = 1; i < stack.size(); ++i) {
            if (!path.empty()) path += ".";
            path += stack[i];
        }
        return path;
    }
};

//=============================================================================
// CONFIGURATION LOADING IMPLEMENTATION
//=============================================================================

inline TrackerConfig TrackerConfig::loadFromFile(const std::string& filename) {
    TrackerConfig config;
    ConfigParser parser;
    
    if (!parser.parse(filename)) {
        throw std::runtime_error("Failed to parse config: " + parser.getError());
    }
    
    // Preprocessing
    config.preprocessing.enable_coordinate_conversion = 
        parser.getBool("preprocessing", "enable_coordinate_conversion", true);
    config.preprocessing.min_snr_db = 
        parser.getDouble("preprocessing", "min_snr_db", 10.0);
    config.preprocessing.max_range_m = 
        parser.getDouble("preprocessing", "max_range_m", 10000.0);
    config.preprocessing.min_range_m = 
        parser.getDouble("preprocessing", "min_range_m", 10.0);
    config.preprocessing.max_elevation_deg = 
        parser.getDouble("preprocessing", "max_elevation_deg", 89.0);
    config.preprocessing.min_elevation_deg = 
        parser.getDouble("preprocessing", "min_elevation_deg", -10.0);
    config.preprocessing.max_timestamp_age_s = 
        parser.getDouble("preprocessing", "max_timestamp_age_s", 0.5);
    
    // Clustering
    config.clustering.enabled = parser.getBool("clustering", "enabled", true);
    config.clustering.epsilon_m = parser.getDouble("clustering", "epsilon_m", 5.0);
    config.clustering.min_points = parser.getInt("clustering", "min_points", 2);
    config.clustering.max_velocity_diff_mps = 
        parser.getDouble("clustering", "max_velocity_diff_mps", 5.0);
    config.clustering.use_velocity = parser.getBool("clustering", "use_velocity", true);
    
    // Filter
    std::string filter_type = parser.getString("filter", "type", "EKF");
    if (filter_type == "EKF" || filter_type == "ekf") {
        config.filter.type = FilterType::EKF;
    } else if (filter_type == "IMM" || filter_type == "imm") {
        config.filter.type = FilterType::IMM;
    } else if (filter_type == "PF" || filter_type == "pf") {
        config.filter.type = FilterType::PF;
    } else if (filter_type == "MHT" || filter_type == "mht") {
        config.filter.type = FilterType::MHT;
    }
    
    config.filter.process_noise_position = 
        parser.getDouble("filter", "process_noise_position", 1.0);
    config.filter.process_noise_velocity = 
        parser.getDouble("filter", "process_noise_velocity", 5.0);
    config.filter.measurement_noise_range = 
        parser.getDouble("filter", "measurement_noise_range", 5.0);
    config.filter.measurement_noise_azimuth = 
        parser.getDouble("filter", "measurement_noise_azimuth", 0.5);
    config.filter.measurement_noise_elevation = 
        parser.getDouble("filter", "measurement_noise_elevation", 0.5);
    config.filter.num_particles = parser.getInt("filter", "num_particles", 100);
    config.filter.initial_position_variance = 
        parser.getDouble("filter", "initial_position_variance", 100.0);
    config.filter.initial_velocity_variance = 
        parser.getDouble("filter", "initial_velocity_variance", 25.0);
    
    // Association
    std::string assoc_type = parser.getString("association", "type", "nearest_neighbor");
    if (assoc_type == "nearest_neighbor" || assoc_type == "NN") {
        config.association.type = AssociationType::NEAREST_NEIGHBOR;
    } else if (assoc_type == "gnn" || assoc_type == "GNN") {
        config.association.type = AssociationType::GNN;
    } else if (assoc_type == "jpda" || assoc_type == "JPDA") {
        config.association.type = AssociationType::JPDA;
    } else if (assoc_type == "mht" || assoc_type == "MHT") {
        config.association.type = AssociationType::MHT;
    }
    
    config.association.gating_threshold_chi2 = 
        parser.getDouble("association", "gating_threshold_chi2", 9.21);
    config.association.max_distance_m = 
        parser.getDouble("association", "max_distance_m", 100.0);
    config.association.detection_probability = 
        parser.getDouble("association", "detection_probability", 0.9);
    config.association.clutter_density = 
        parser.getDouble("association", "clutter_density", 1e-6);
    
    // Track management
    config.track_management.confirmation_m = 
        parser.getInt("track_management", "confirmation_m", 3);
    config.track_management.confirmation_n = 
        parser.getInt("track_management", "confirmation_n", 5);
    config.track_management.max_coasting_frames = 
        parser.getInt("track_management", "max_coasting_frames", 10);
    config.track_management.deletion_frames = 
        parser.getInt("track_management", "deletion_frames", 15);
    config.track_management.min_confidence_threshold = 
        parser.getDouble("track_management", "min_confidence_threshold", 0.3);
    config.track_management.confidence_decay_rate = 
        parser.getDouble("track_management", "confidence_decay_rate", 0.95);
    config.track_management.confidence_hit_boost = 
        parser.getDouble("track_management", "confidence_hit_boost", 0.2);
    
    // Classification
    config.classification.enabled = parser.getBool("classification", "enabled", true);
    config.classification.type = parser.getString("classification", "type", "rule_based");
    config.classification.drone_min_speed_mps = 
        parser.getDouble("classification", "drone_min_speed_mps", 1.0);
    config.classification.drone_max_speed_mps = 
        parser.getDouble("classification", "drone_max_speed_mps", 50.0);
    config.classification.drone_hover_threshold_mps = 
        parser.getDouble("classification", "drone_hover_threshold_mps", 2.0);
    config.classification.bird_min_speed_mps = 
        parser.getDouble("classification", "bird_min_speed_mps", 5.0);
    config.classification.bird_max_speed_mps = 
        parser.getDouble("classification", "bird_max_speed_mps", 25.0);
    config.classification.min_history_samples = 
        parser.getInt("classification", "min_history_samples", 10);
    
    // Network
    config.network.detection_ip = parser.getString("network", "detection_ip", "0.0.0.0");
    config.network.detection_port = parser.getInt("network", "detection_port", 5000);
    config.network.track_ip = parser.getString("network", "track_ip", "127.0.0.1");
    config.network.track_port = parser.getInt("network", "track_port", 5001);
    config.network.receive_timeout_ms = parser.getInt("network", "receive_timeout_ms", 100);
    
    // System
    config.system.num_worker_threads = parser.getInt("system", "num_worker_threads", 4);
    config.system.max_tracks = parser.getInt("system", "max_tracks", 1000);
    config.system.max_detections_per_frame = 
        parser.getInt("system", "max_detections_per_frame", 500);
    config.system.tracker_cycle_rate_hz = 
        parser.getDouble("system", "tracker_cycle_rate_hz", 20.0);
    config.system.log_level = parser.getString("system", "log_level", "INFO");
    config.system.log_file = parser.getString("system", "log_file", "");
    config.system.log_to_console = parser.getBool("system", "log_to_console", true);
    
    return config;
}

inline void TrackerConfig::saveToFile(const std::string& filename) const {
    std::ofstream file(filename);
    if (!file.is_open()) {
        throw std::runtime_error("Failed to open file for writing: " + filename);
    }
    
    auto boolStr = [](bool v) { return v ? "true" : "false"; };
    
    file << "# CUAS Radar Tracker Configuration\n";
    file << "# Generated configuration file\n\n";
    
    file << "preprocessing:\n";
    file << "  enable_coordinate_conversion: " << boolStr(preprocessing.enable_coordinate_conversion) << "\n";
    file << "  min_snr_db: " << preprocessing.min_snr_db << "\n";
    file << "  max_range_m: " << preprocessing.max_range_m << "\n";
    file << "  min_range_m: " << preprocessing.min_range_m << "\n";
    file << "  max_elevation_deg: " << preprocessing.max_elevation_deg << "\n";
    file << "  min_elevation_deg: " << preprocessing.min_elevation_deg << "\n";
    file << "  max_timestamp_age_s: " << preprocessing.max_timestamp_age_s << "\n\n";
    
    file << "clustering:\n";
    file << "  enabled: " << boolStr(clustering.enabled) << "\n";
    file << "  epsilon_m: " << clustering.epsilon_m << "\n";
    file << "  min_points: " << clustering.min_points << "\n";
    file << "  max_velocity_diff_mps: " << clustering.max_velocity_diff_mps << "\n";
    file << "  use_velocity: " << boolStr(clustering.use_velocity) << "\n\n";
    
    file << "filter:\n";
    file << "  type: " << filterTypeToString(filter.type) << "\n";
    file << "  process_noise_position: " << filter.process_noise_position << "\n";
    file << "  process_noise_velocity: " << filter.process_noise_velocity << "\n";
    file << "  measurement_noise_range: " << filter.measurement_noise_range << "\n";
    file << "  measurement_noise_azimuth: " << filter.measurement_noise_azimuth << "\n";
    file << "  measurement_noise_elevation: " << filter.measurement_noise_elevation << "\n";
    file << "  num_particles: " << filter.num_particles << "\n";
    file << "  initial_position_variance: " << filter.initial_position_variance << "\n";
    file << "  initial_velocity_variance: " << filter.initial_velocity_variance << "\n\n";
    
    file << "association:\n";
    file << "  type: nearest_neighbor\n";
    file << "  gating_threshold_chi2: " << association.gating_threshold_chi2 << "\n";
    file << "  max_distance_m: " << association.max_distance_m << "\n";
    file << "  detection_probability: " << association.detection_probability << "\n";
    file << "  clutter_density: " << association.clutter_density << "\n\n";
    
    file << "track_management:\n";
    file << "  confirmation_m: " << track_management.confirmation_m << "\n";
    file << "  confirmation_n: " << track_management.confirmation_n << "\n";
    file << "  max_coasting_frames: " << track_management.max_coasting_frames << "\n";
    file << "  deletion_frames: " << track_management.deletion_frames << "\n";
    file << "  min_confidence_threshold: " << track_management.min_confidence_threshold << "\n";
    file << "  confidence_decay_rate: " << track_management.confidence_decay_rate << "\n";
    file << "  confidence_hit_boost: " << track_management.confidence_hit_boost << "\n\n";
    
    file << "classification:\n";
    file << "  enabled: " << boolStr(classification.enabled) << "\n";
    file << "  type: " << classification.type << "\n";
    file << "  drone_min_speed_mps: " << classification.drone_min_speed_mps << "\n";
    file << "  drone_max_speed_mps: " << classification.drone_max_speed_mps << "\n";
    file << "  drone_hover_threshold_mps: " << classification.drone_hover_threshold_mps << "\n";
    file << "  bird_min_speed_mps: " << classification.bird_min_speed_mps << "\n";
    file << "  bird_max_speed_mps: " << classification.bird_max_speed_mps << "\n";
    file << "  min_history_samples: " << classification.min_history_samples << "\n\n";
    
    file << "network:\n";
    file << "  detection_ip: " << network.detection_ip << "\n";
    file << "  detection_port: " << network.detection_port << "\n";
    file << "  track_ip: " << network.track_ip << "\n";
    file << "  track_port: " << network.track_port << "\n";
    file << "  receive_timeout_ms: " << network.receive_timeout_ms << "\n\n";
    
    file << "system:\n";
    file << "  num_worker_threads: " << system.num_worker_threads << "\n";
    file << "  max_tracks: " << system.max_tracks << "\n";
    file << "  max_detections_per_frame: " << system.max_detections_per_frame << "\n";
    file << "  tracker_cycle_rate_hz: " << system.tracker_cycle_rate_hz << "\n";
    file << "  log_level: " << system.log_level << "\n";
    file << "  log_file: " << system.log_file << "\n";
    file << "  log_to_console: " << boolStr(system.log_to_console) << "\n";
}

inline bool TrackerConfig::validate() const {
    // Validate preprocessing
    if (preprocessing.min_range_m >= preprocessing.max_range_m) return false;
    if (preprocessing.min_snr_db < 0) return false;
    
    // Validate clustering
    if (clustering.epsilon_m <= 0) return false;
    if (clustering.min_points < 1) return false;
    
    // Validate track management
    if (track_management.confirmation_m > track_management.confirmation_n) return false;
    if (track_management.confirmation_m < 1) return false;
    
    // Validate filter
    if (filter.num_particles < 10) return false;
    
    // Validate network
    if (network.detection_port <= 0 || network.detection_port > 65535) return false;
    if (network.track_port <= 0 || network.track_port > 65535) return false;
    
    return true;
}

} // namespace tracker
} // namespace cuas

#endif // CUAS_TRACKER_CONFIG_CONFIG_HPP
