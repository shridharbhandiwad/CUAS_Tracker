/**
 * @file main.cpp
 * @brief CUAS Radar Tracker main entry point
 * 
 * Usage: cuas_tracker [config_file]
 * 
 * Cross-platform support: Windows and Linux/POSIX
 * 
 * @copyright Defense-grade CUAS Radar Tracker System
 */

#include <cuas/tracker/core/platform.hpp>
#include <cuas/tracker/pipeline/tracker_pipeline.hpp>
#include <cuas/tracker/config/config.hpp>
#include <cuas/tracker/core/logger.hpp>

#include <iostream>
#include <atomic>
#include <csignal>

// Global running flag
std::atomic<bool> g_running{true};

// Signal handler (cross-platform)
void signalHandler(int signal) {
    if (signal == SIGINT || signal == SIGTERM) {
        std::cout << "\nShutdown signal received..." << std::endl;
        g_running = false;
    }
}

void printUsage(const char* program) {
    std::cout << "CUAS Radar Multi-Target Tracker\n"
              << "================================\n\n"
              << "Usage: " << program << " [options] [config_file]\n\n"
              << "Options:\n"
              << "  -h, --help     Show this help message\n"
              << "  -v, --version  Show version information\n"
              << "  -g, --generate Generate sample configuration file\n\n"
              << "Arguments:\n"
              << "  config_file    Path to YAML configuration file\n"
              << "                 (default: tracker_config.yaml)\n\n"
              << "Examples:\n"
              << "  " << program << " config/tracker.yaml\n"
              << "  " << program << " --generate > my_config.yaml\n"
              << std::endl;
}

void printVersion() {
    std::cout << "CUAS Radar Multi-Target Tracker v1.0.0\n"
              << "Defense-grade tracking system\n"
              << "Built with C++17\n"
              << "Platform: " << CUAS_PLATFORM_NAME << "\n"
              << std::endl;
}

int main(int argc, char* argv[]) {
    using namespace cuas::tracker;
    
    // Initialize platform-specific subsystems
    platform::SocketInitializer socket_init;
    if (!socket_init.isInitialized()) {
        std::cerr << "Failed to initialize socket subsystem" << std::endl;
        return 1;
    }
    
    // Enable console colors (Windows 10+)
    platform::enableConsoleColors();
    
    // Parse command line arguments
    std::string config_file = "tracker_config.yaml";
    
    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        
        if (arg == "-h" || arg == "--help") {
            printUsage(argv[0]);
            return 0;
        }
        
        if (arg == "-v" || arg == "--version") {
            printVersion();
            return 0;
        }
        
        if (arg == "-g" || arg == "--generate") {
            // Generate sample configuration
            TrackerConfig config;
            // Use platform-appropriate null device or stdout
#ifdef CUAS_PLATFORM_WINDOWS
            config.saveToFile("CON");  // Windows console output
#else
            config.saveToFile("/dev/stdout");
#endif
            return 0;
        }
        
        // Assume it's the config file
        config_file = arg;
    }
    
    // Setup signal handlers (cross-platform)
    platform::installSignalHandler(SIGINT, signalHandler);
    platform::installSignalHandler(SIGTERM, signalHandler);
    
    // Load configuration
    TrackerConfig config;
    try {
        config = TrackerConfig::loadFromFile(config_file);
        
        if (!config.validate()) {
            std::cerr << "Error: Invalid configuration" << std::endl;
            return 1;
        }
    } catch (const std::exception& e) {
        std::cerr << "Error loading configuration: " << e.what() << std::endl;
        std::cerr << "Using default configuration..." << std::endl;
        // Use default config
    }
    
    // Initialize and run tracker
    pipeline::TrackerPipeline tracker;
    
    if (!tracker.initialize(config)) {
        LOG_FATAL("Failed to initialize tracker pipeline");
        return 1;
    }
    
    LOG_INFO("========================================");
    LOG_INFO("  CUAS Radar Multi-Target Tracker");
    LOG_INFO("========================================");
    LOG_INFO("Configuration:");
    LOG_INFO("  Filter: ", filterTypeToString(config.filter.type));
    LOG_INFO("  Association: ", 
             config.association.type == AssociationType::NEAREST_NEIGHBOR ? "NN" : "GNN");
    LOG_INFO("  Clustering: ", config.clustering.enabled ? "DBSCAN" : "Disabled");
    LOG_INFO("  Classification: ", config.classification.enabled ? config.classification.type : "Disabled");
    LOG_INFO("  Detection port: ", config.network.detection_port);
    LOG_INFO("  Track output: ", config.network.track_ip, ":", config.network.track_port);
    LOG_INFO("  Cycle rate: ", config.system.tracker_cycle_rate_hz, " Hz");
    LOG_INFO("========================================");
    
    // Start processing
    tracker.start();
    
    // Main loop - wait for shutdown signal
    while (g_running && tracker.isRunning()) {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        
        // Periodic status output
        static int status_counter = 0;
        if (++status_counter >= 100) {  // Every 10 seconds
            const auto& stats = tracker.getStats();
            LOG_INFO("Status: ", stats.frames_processed, " frames, ",
                    tracker.getTracks().size(), " tracks, ",
                    "avg cycle: ", stats.avg_cycle_time_ms, "ms");
            status_counter = 0;
        }
    }
    
    // Shutdown
    LOG_INFO("Shutting down tracker...");
    tracker.stop();
    
    // Final statistics
    const auto& stats = tracker.getStats();
    LOG_INFO("========================================");
    LOG_INFO("  Final Statistics");
    LOG_INFO("========================================");
    LOG_INFO("  Frames processed: ", stats.frames_processed);
    LOG_INFO("  Detections received: ", stats.detections_received);
    LOG_INFO("  Tracks initiated: ", stats.tracks_initiated);
    LOG_INFO("  Tracks published: ", stats.tracks_published);
    LOG_INFO("  Avg cycle time: ", stats.avg_cycle_time_ms, " ms");
    LOG_INFO("  Max cycle time: ", stats.max_cycle_time_ms, " ms");
    LOG_INFO("  Avg detections/frame: ", stats.avg_detections_per_frame);
    LOG_INFO("========================================");
    
    return 0;
}
