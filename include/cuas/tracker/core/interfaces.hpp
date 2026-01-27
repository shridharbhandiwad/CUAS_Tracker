/**
 * @file interfaces.hpp
 * @brief Abstract interfaces for tracker pipeline components
 * 
 * Defines the interface contracts for all pluggable components:
 * - Filters (EKF, IMM, PF, MHT)
 * - Associators
 * - Classifiers
 * - Publishers
 * 
 * @copyright Defense-grade CUAS Radar Tracker System
 */

#ifndef CUAS_TRACKER_CORE_INTERFACES_HPP
#define CUAS_TRACKER_CORE_INTERFACES_HPP

#include "types.hpp"
#include "matrix.hpp"
#include <memory>
#include <vector>
#include <string>

namespace cuas {
namespace tracker {

// Forward declarations
struct TrackerConfig;

//=============================================================================
// FILTER INTERFACE
//=============================================================================

/**
 * @brief Filter type enumeration
 */
enum class FilterType {
    EKF,        // Extended Kalman Filter
    IMM,        // Interacting Multiple Model
    PF,         // Particle Filter
    MHT         // Multiple Hypothesis Tracker (skeleton)
};

inline const char* filterTypeToString(FilterType type) {
    switch (type) {
        case FilterType::EKF: return "EKF";
        case FilterType::IMM: return "IMM";
        case FilterType::PF:  return "PF";
        case FilterType::MHT: return "MHT";
        default: return "UNKNOWN";
    }
}

/**
 * @brief Abstract interface for state estimation filters
 * 
 * All filter implementations (EKF, IMM, PF) must implement this interface.
 */
class IFilter {
public:
    virtual ~IFilter() = default;
    
    /**
     * @brief Get filter type
     */
    virtual FilterType getType() const = 0;
    
    /**
     * @brief Initialize filter with initial state
     * 
     * @param state Initial state vector
     * @param covariance Initial state covariance
     */
    virtual void initialize(const StateVector& state, const Covariance6x6& covariance) = 0;
    
    /**
     * @brief Predict state forward in time
     * 
     * @param dt Time step in seconds
     */
    virtual void predict(double dt) = 0;
    
    /**
     * @brief Update state with measurement
     * 
     * @param measurement 3D position measurement [x, y, z]
     * @param measurement_noise Measurement noise covariance (3x3)
     * @return Innovation squared (normalized, for gating)
     */
    virtual double update(const Vec3& measurement, const math::Mat3& measurement_noise) = 0;
    
    /**
     * @brief Get current state estimate
     */
    virtual StateVector getState() const = 0;
    
    /**
     * @brief Get current state covariance
     */
    virtual Covariance6x6 getCovariance() const = 0;
    
    /**
     * @brief Clone the filter (for track branching in MHT)
     */
    virtual std::unique_ptr<IFilter> clone() const = 0;
    
    /**
     * @brief Get predicted measurement for gating
     * 
     * @param position Candidate measurement position
     * @return Predicted measurement and innovation covariance
     */
    virtual std::pair<Vec3, math::Mat3> getPredictedMeasurement() const = 0;
    
    /**
     * @brief Compute Mahalanobis distance for gating
     * 
     * @param measurement Candidate measurement
     * @param measurement_noise Measurement noise
     * @return Squared Mahalanobis distance
     */
    virtual double mahalanobisDistance(const Vec3& measurement, 
                                       const math::Mat3& measurement_noise) const = 0;
};

//=============================================================================
// ASSOCIATION INTERFACE
//=============================================================================

/**
 * @brief Association type enumeration
 */
enum class AssociationType {
    NEAREST_NEIGHBOR,
    GNN,                // Global Nearest Neighbor
    JPDA,               // Joint Probabilistic Data Association
    MHT                 // Multiple Hypothesis Tracking
};

/**
 * @brief Association result for a single measurement
 */
struct AssociationResult {
    int measurement_idx;    // Index of measurement (-1 if unassociated)
    uint64_t track_id;      // Track ID (0 if new track candidate)
    double distance;        // Association distance/score
    double probability;     // Association probability (for JPDA/MHT)
    
    AssociationResult() : measurement_idx(-1), track_id(0), distance(0.0), probability(0.0) {}
};

/**
 * @brief Batch association result
 */
struct AssociationBatch {
    std::vector<AssociationResult> track_to_measurement;    // For each track
    std::vector<AssociationResult> measurement_to_track;    // For each measurement
    std::vector<int> unassociated_measurements;             // Indices of new track candidates
    std::vector<uint64_t> unassociated_tracks;              // Track IDs with no measurement
};

/**
 * @brief Abstract interface for track-measurement association
 */
class IAssociator {
public:
    virtual ~IAssociator() = default;
    
    /**
     * @brief Get associator type
     */
    virtual AssociationType getType() const = 0;
    
    /**
     * @brief Associate measurements to tracks
     * 
     * @param tracks Current track list
     * @param measurements Preprocessed measurements (Cartesian positions)
     * @param gating_threshold Maximum association distance (chi-squared)
     * @return Association results
     */
    virtual AssociationBatch associate(
        const std::vector<Track>& tracks,
        const std::vector<Detection>& measurements,
        double gating_threshold) = 0;
    
    /**
     * @brief Set reference to filters for computing distances
     * 
     * Allows associator to use filter's Mahalanobis distance computation.
     */
    virtual void setFilters(const std::vector<std::unique_ptr<IFilter>>& filters) = 0;
};

//=============================================================================
// CLASSIFIER INTERFACE
//=============================================================================

/**
 * @brief Abstract interface for target classification
 */
class IClassifier {
public:
    virtual ~IClassifier() = default;
    
    /**
     * @brief Classify a track
     * 
     * @param track Track to classify
     * @return Classification result with confidence
     */
    virtual ClassificationResult classify(const Track& track) = 0;
    
    /**
     * @brief Update classifier with new track state
     * 
     * For stateful classifiers that accumulate features.
     */
    virtual void updateFeatures(Track& track) {}
    
    /**
     * @brief Get classifier name
     */
    virtual std::string getName() const = 0;
};

//=============================================================================
// PUBLISHER INTERFACE (DDS-READY)
//=============================================================================

/**
 * @brief Quality of Service settings for publishers
 */
struct QoSSettings {
    bool reliable = true;           // Reliable vs best-effort
    int history_depth = 10;         // Number of samples to keep
    int deadline_ms = 100;          // Deadline for delivery
    int lifespan_ms = 1000;         // Data lifespan
    
    QoSSettings() = default;
};

/**
 * @brief Topic abstraction for DDS-like publishing
 */
struct Topic {
    std::string name;
    std::string type_name;
    QoSSettings qos;
    
    Topic() = default;
    Topic(const std::string& n, const std::string& t) : name(n), type_name(t) {}
};

/**
 * @brief Abstract interface for track publishing
 */
class ITrackPublisher {
public:
    virtual ~ITrackPublisher() = default;
    
    /**
     * @brief Initialize publisher
     * 
     * @param topic Topic configuration
     * @return true if initialization successful
     */
    virtual bool initialize(const Topic& topic) = 0;
    
    /**
     * @brief Publish a single track
     */
    virtual bool publish(const TrackMessage& track) = 0;
    
    /**
     * @brief Publish multiple tracks
     */
    virtual bool publishBatch(const std::vector<TrackMessage>& tracks) = 0;
    
    /**
     * @brief Shutdown publisher
     */
    virtual void shutdown() = 0;
    
    /**
     * @brief Get publisher statistics
     */
    virtual size_t getPublishedCount() const = 0;
};

/**
 * @brief Abstract interface for detection receiving
 */
class IDetectionReceiver {
public:
    virtual ~IDetectionReceiver() = default;
    
    /**
     * @brief Initialize receiver
     * 
     * @param topic Topic configuration
     * @return true if initialization successful
     */
    virtual bool initialize(const Topic& topic) = 0;
    
    /**
     * @brief Receive detections (non-blocking)
     * 
     * @param detections Output vector for received detections
     * @param max_count Maximum number to receive
     * @return Number of detections received
     */
    virtual size_t receive(std::vector<Detection>& detections, size_t max_count) = 0;
    
    /**
     * @brief Shutdown receiver
     */
    virtual void shutdown() = 0;
    
    /**
     * @brief Get receiver statistics
     */
    virtual size_t getReceivedCount() const = 0;
};

//=============================================================================
// PIPELINE STAGE INTERFACE
//=============================================================================

/**
 * @brief Abstract interface for pipeline stages
 */
class IPipelineStage {
public:
    virtual ~IPipelineStage() = default;
    
    /**
     * @brief Get stage name
     */
    virtual std::string getName() const = 0;
    
    /**
     * @brief Initialize stage with configuration
     */
    virtual bool initialize(const TrackerConfig& config) = 0;
    
    /**
     * @brief Process one cycle
     */
    virtual void process() = 0;
    
    /**
     * @brief Reset stage state
     */
    virtual void reset() = 0;
    
    /**
     * @brief Get processing statistics
     */
    virtual double getLastProcessingTimeMs() const = 0;
};

//=============================================================================
// FACTORY INTERFACE
//=============================================================================

/**
 * @brief Factory for creating tracker components
 */
class ITrackerFactory {
public:
    virtual ~ITrackerFactory() = default;
    
    virtual std::unique_ptr<IFilter> createFilter(FilterType type) = 0;
    virtual std::unique_ptr<IAssociator> createAssociator(AssociationType type) = 0;
    virtual std::unique_ptr<IClassifier> createClassifier(const std::string& type) = 0;
    virtual std::unique_ptr<ITrackPublisher> createPublisher(const std::string& type) = 0;
    virtual std::unique_ptr<IDetectionReceiver> createReceiver(const std::string& type) = 0;
};

} // namespace tracker
} // namespace cuas

#endif // CUAS_TRACKER_CORE_INTERFACES_HPP
