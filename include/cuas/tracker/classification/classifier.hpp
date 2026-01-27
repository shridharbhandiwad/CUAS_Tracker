/**
 * @file classifier.hpp
 * @brief Target classification module
 * 
 * Implements rule-based classification using radar features:
 * - Speed characteristics
 * - Hovering behavior
 * - Motion patterns
 * - Micro-Doppler placeholder
 * 
 * Also provides ML-ready interface for future CNN/LSTM integration.
 * 
 * @copyright Defense-grade CUAS Radar Tracker System
 */

#ifndef CUAS_TRACKER_CLASSIFICATION_CLASSIFIER_HPP
#define CUAS_TRACKER_CLASSIFICATION_CLASSIFIER_HPP

#include "../core/types.hpp"
#include "../core/interfaces.hpp"
#include "../core/logger.hpp"
#include "../config/config.hpp"

#include <cmath>
#include <algorithm>
#include <numeric>
#include <vector>

namespace cuas {
namespace tracker {
namespace classification {

/**
 * @brief Feature vector for classification
 */
struct ClassificationFeatures {
    double mean_speed = 0.0;
    double speed_variance = 0.0;
    double max_speed = 0.0;
    double min_speed = 1e9;
    double speed_range = 0.0;
    
    double mean_radial_velocity = 0.0;
    double radial_velocity_variance = 0.0;
    
    double hover_ratio = 0.0;           // Fraction of time hovering
    double erratic_motion_score = 0.0;  // Measure of motion irregularity
    
    double track_age_s = 0.0;
    double current_range_m = 0.0;
    double min_range_m = 1e9;
    
    bool is_approaching = false;
    int num_samples = 0;
    
    // Micro-Doppler features (placeholder)
    double micro_doppler_bandwidth = 0.0;
    double micro_doppler_period = 0.0;
};

/**
 * @brief Rule-based classifier
 */
class RuleBasedClassifier : public IClassifier {
public:
    RuleBasedClassifier() = default;
    ~RuleBasedClassifier() override = default;
    
    std::string getName() const override { return "RuleBased"; }
    
    void initialize(const ClassificationConfig& config) {
        config_ = config;
    }
    
    ClassificationResult classify(const Track& track) override {
        ClassificationResult result;
        result.label = Classification::UNKNOWN;
        result.confidence = 0.0;
        result.class_probabilities.fill(0.0);
        
        // Extract features from track history
        ClassificationFeatures features = extractFeatures(track);
        
        if (features.num_samples < config_.min_history_samples) {
            result.label = Classification::UNKNOWN;
            result.confidence = 0.1;
            result.class_probabilities[static_cast<int>(Classification::UNKNOWN)] = 1.0;
            return result;
        }
        
        // Compute class scores
        double drone_score = computeDroneScore(features);
        double bird_score = computeBirdScore(features);
        double clutter_score = computeClutterScore(features);
        
        // Normalize to probabilities
        double sum = drone_score + bird_score + clutter_score + 0.1;  // 0.1 for UNKNOWN
        
        result.class_probabilities[static_cast<int>(Classification::UNKNOWN)] = 0.1 / sum;
        result.class_probabilities[static_cast<int>(Classification::DRONE)] = drone_score / sum;
        result.class_probabilities[static_cast<int>(Classification::BIRD)] = bird_score / sum;
        result.class_probabilities[static_cast<int>(Classification::CLUTTER)] = clutter_score / sum;
        
        // Select highest probability class
        double max_prob = 0.0;
        for (int i = 0; i < 4; ++i) {
            if (result.class_probabilities[i] > max_prob) {
                max_prob = result.class_probabilities[i];
                result.label = static_cast<Classification>(i);
            }
        }
        
        result.confidence = max_prob;
        
        LOG_DEBUG("Classification: ", classificationToString(result.label),
                 " (", result.confidence * 100.0, "%) - ",
                 "Speed: ", features.mean_speed, " m/s, ",
                 "Hover: ", features.hover_ratio * 100.0, "%");
        
        return result;
    }
    
    void updateFeatures(Track& track) override {
        // Features are automatically updated via track history
    }

private:
    ClassificationConfig config_;
    
    /**
     * @brief Extract classification features from track
     */
    ClassificationFeatures extractFeatures(const Track& track) {
        ClassificationFeatures features;
        
        const auto& history = track.history;
        features.num_samples = static_cast<int>(history.size());
        
        if (history.empty()) return features;
        
        // Speed statistics
        std::vector<double> speeds;
        std::vector<double> radial_vels;
        int hover_count = 0;
        
        for (const auto& entry : history) {
            speeds.push_back(entry.speed);
            radial_vels.push_back(entry.radial_velocity);
            
            if (entry.speed < config_.drone_hover_threshold_mps) {
                hover_count++;
            }
            
            features.max_speed = std::max(features.max_speed, entry.speed);
            features.min_speed = std::min(features.min_speed, entry.speed);
        }
        
        features.speed_range = features.max_speed - features.min_speed;
        
        // Mean and variance
        features.mean_speed = std::accumulate(speeds.begin(), speeds.end(), 0.0) / speeds.size();
        
        double var = 0.0;
        for (double s : speeds) {
            double diff = s - features.mean_speed;
            var += diff * diff;
        }
        features.speed_variance = var / speeds.size();
        
        // Radial velocity
        features.mean_radial_velocity = 
            std::accumulate(radial_vels.begin(), radial_vels.end(), 0.0) / radial_vels.size();
        
        var = 0.0;
        for (double v : radial_vels) {
            double diff = v - features.mean_radial_velocity;
            var += diff * diff;
        }
        features.radial_velocity_variance = var / radial_vels.size();
        
        // Hover ratio
        features.hover_ratio = static_cast<double>(hover_count) / history.size();
        
        // Erratic motion score (speed variance relative to mean)
        if (features.mean_speed > 1.0) {
            features.erratic_motion_score = std::sqrt(features.speed_variance) / features.mean_speed;
        }
        
        // Track metadata
        features.track_age_s = toSeconds(now() - track.creation_time);
        features.current_range_m = track.state.position.norm();
        features.min_range_m = track.min_range_m;
        features.is_approaching = track.approaching;
        
        return features;
    }
    
    /**
     * @brief Compute drone classification score
     * 
     * Drone characteristics:
     * - Can hover (low speed periods)
     * - Moderate speed range (1-50 m/s typical)
     * - Relatively consistent motion (low speed variance when moving)
     */
    double computeDroneScore(const ClassificationFeatures& features) {
        double score = 0.0;
        
        // Speed in drone range
        if (features.mean_speed >= config_.drone_min_speed_mps &&
            features.mean_speed <= config_.drone_max_speed_mps) {
            score += 0.3;
        }
        
        // Hovering capability (unique to drones vs birds)
        if (features.hover_ratio > 0.1) {
            score += 0.4 * std::min(features.hover_ratio / 0.5, 1.0);
        }
        
        // Low speed variance when moving (controlled flight)
        if (features.speed_variance < config_.drone_speed_variance_threshold &&
            features.mean_speed > config_.drone_hover_threshold_mps) {
            score += 0.2;
        }
        
        // Approaching behavior (potential threat)
        if (features.is_approaching && features.min_range_m < 1000.0) {
            score += 0.1;
        }
        
        return score;
    }
    
    /**
     * @brief Compute bird classification score
     * 
     * Bird characteristics:
     * - Cannot hover (always moving)
     * - Moderate speed (5-25 m/s typical)
     * - Erratic motion patterns
     */
    double computeBirdScore(const ClassificationFeatures& features) {
        double score = 0.0;
        
        // Speed in bird range
        if (features.mean_speed >= config_.bird_min_speed_mps &&
            features.mean_speed <= config_.bird_max_speed_mps) {
            score += 0.3;
        }
        
        // No hovering (birds don't hover like drones)
        if (features.hover_ratio < 0.05) {
            score += 0.2;
        }
        
        // Erratic motion (characteristic of birds)
        if (features.erratic_motion_score > 0.2) {
            score += 0.3 * std::min(features.erratic_motion_score / config_.bird_erratic_threshold, 1.0);
        }
        
        // High speed variance (changing speed frequently)
        if (features.speed_variance > 5.0) {
            score += 0.2;
        }
        
        return score;
    }
    
    /**
     * @brief Compute clutter classification score
     * 
     * Clutter characteristics:
     * - Very low speed (stationary or near-stationary)
     * - No consistent motion pattern
     */
    double computeClutterScore(const ClassificationFeatures& features) {
        double score = 0.0;
        
        // Very low speed
        if (features.mean_speed < 1.0) {
            score += 0.5;
        } else if (features.mean_speed < 2.0) {
            score += 0.3;
        }
        
        // High hover ratio (essentially stationary)
        if (features.hover_ratio > 0.9) {
            score += 0.3;
        }
        
        // Very low speed variance (stationary)
        if (features.speed_variance < 0.5) {
            score += 0.2;
        }
        
        return score;
    }
};

/**
 * @brief ML-ready classifier interface
 * 
 * Placeholder for future CNN/LSTM integration.
 * Uses same feature extraction but applies neural network for classification.
 */
class MLClassifier : public IClassifier {
public:
    MLClassifier() = default;
    ~MLClassifier() override = default;
    
    std::string getName() const override { return "ML"; }
    
    bool loadModel(const std::string& model_path) {
        // Placeholder for model loading
        LOG_INFO("ML Classifier: Model loading not implemented (placeholder)");
        LOG_INFO("Would load model from: ", model_path);
        model_loaded_ = false;  // Would be true on successful load
        return false;
    }
    
    ClassificationResult classify(const Track& track) override {
        ClassificationResult result;
        
        if (!model_loaded_) {
            // Fall back to UNKNOWN
            result.label = Classification::UNKNOWN;
            result.confidence = 0.0;
            return result;
        }
        
        // Placeholder: Extract features and run inference
        // auto features = extractFeatures(track);
        // result = runInference(features);
        
        result.label = Classification::UNKNOWN;
        result.confidence = 0.0;
        return result;
    }

private:
    bool model_loaded_ = false;
    // Model weights would be stored here
};

/**
 * @brief Classifier factory
 */
inline std::unique_ptr<IClassifier> createClassifier(const ClassificationConfig& config) {
    if (config.type == "ml" || config.type == "ML") {
        auto ml_classifier = std::make_unique<MLClassifier>();
        if (!config.ml_model_path.empty()) {
            ml_classifier->loadModel(config.ml_model_path);
        }
        return ml_classifier;
    }
    
    // Default to rule-based
    auto classifier = std::make_unique<RuleBasedClassifier>();
    classifier->initialize(config);
    return classifier;
}

} // namespace classification
} // namespace tracker
} // namespace cuas

#endif // CUAS_TRACKER_CLASSIFICATION_CLASSIFIER_HPP
