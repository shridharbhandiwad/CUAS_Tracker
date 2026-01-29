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
    
    void initialize(const ClassificationConfig& config);
    ClassificationResult classify(const Track& track) override;
    
    void updateFeatures(Track& track) override {
        // Features are automatically updated via track history
    }

private:
    ClassificationConfig config_;
    
    ClassificationFeatures extractFeatures(const Track& track);
    double computeDroneScore(const ClassificationFeatures& features);
    double computeBirdScore(const ClassificationFeatures& features);
    double computeClutterScore(const ClassificationFeatures& features);
};

/**
 * @brief ML-ready classifier interface
 * 
 * Placeholder for future CNN/LSTM integration.
 */
class MLClassifier : public IClassifier {
public:
    MLClassifier() = default;
    ~MLClassifier() override = default;
    
    std::string getName() const override { return "ML"; }
    
    bool loadModel(const std::string& model_path);
    ClassificationResult classify(const Track& track) override;

private:
    bool model_loaded_ = false;
};

/**
 * @brief Classifier factory
 */
std::unique_ptr<IClassifier> createClassifier(const ClassificationConfig& config);

} // namespace classification
} // namespace tracker
} // namespace cuas

#endif // CUAS_TRACKER_CLASSIFICATION_CLASSIFIER_HPP
