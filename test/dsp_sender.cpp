/**
 * @file dsp_sender.cpp
 * @brief DSP Detection Sender for testing
 * 
 * Simulates radar detections for tracker testing:
 * - Drone trajectory (approaching, hovering, departing)
 * - Bird-like random motion
 * - Noise clutter
 * 
 * Usage: dsp_sender [target_ip] [target_port] [scenario]
 * 
 * Cross-platform support: Windows and Linux/POSIX
 * 
 * @copyright Defense-grade CUAS Radar Tracker System
 */

#include <cuas/tracker/core/platform.hpp>
#include <cuas/tracker/core/types.hpp>
#include <cuas/tracker/io/udp_transport.hpp>

#include <iostream>
#include <vector>
#include <random>
#include <cmath>
#include <chrono>
#include <thread>
#include <atomic>

std::atomic<bool> g_running{true};

void signalHandler(int signal) {
    if (signal == SIGINT || signal == SIGTERM) {
        std::cout << "\nShutdown signal received..." << std::endl;
        g_running = false;
    }
}

using namespace cuas::tracker;

/**
 * @brief Target trajectory generator
 */
class TargetSimulator {
public:
    struct Target {
        uint32_t id;
        std::string type;
        Vec3 position;
        Vec3 velocity;
        double rcs_dbsm;
        double snr_db;
        bool active;
    };
    
    TargetSimulator() : gen_(std::random_device{}()) {}
    
    /**
     * @brief Add a drone target (approaching, then hovering)
     */
    void addDrone(uint32_t id, double start_range, double start_azimuth_deg, 
                  double start_elevation_deg, double approach_speed) {
        
        Target target;
        target.id = id;
        target.type = "DRONE";
        target.rcs_dbsm = -10.0;  // Small RCS
        target.snr_db = 25.0;
        target.active = true;
        
        // Convert to Cartesian
        double az_rad = start_azimuth_deg * M_PI / 180.0;
        double el_rad = start_elevation_deg * M_PI / 180.0;
        
        target.position.x = start_range * std::cos(el_rad) * std::sin(az_rad);
        target.position.y = start_range * std::cos(el_rad) * std::cos(az_rad);
        target.position.z = start_range * std::sin(el_rad);
        
        // Velocity toward origin
        double r = start_range;
        target.velocity.x = -approach_speed * target.position.x / r;
        target.velocity.y = -approach_speed * target.position.y / r;
        target.velocity.z = -approach_speed * target.position.z / r;
        
        targets_.push_back(target);
        
        std::cout << "Added drone target " << id << " at range " << start_range << "m" << std::endl;
    }
    
    /**
     * @brief Add a bird target with erratic motion
     */
    void addBird(uint32_t id, double start_range, double start_azimuth_deg,
                 double start_elevation_deg, double speed) {
        
        Target target;
        target.id = id;
        target.type = "BIRD";
        target.rcs_dbsm = -15.0;  // Smaller RCS
        target.snr_db = 18.0;
        target.active = true;
        
        double az_rad = start_azimuth_deg * M_PI / 180.0;
        double el_rad = start_elevation_deg * M_PI / 180.0;
        
        target.position.x = start_range * std::cos(el_rad) * std::sin(az_rad);
        target.position.y = start_range * std::cos(el_rad) * std::cos(az_rad);
        target.position.z = start_range * std::sin(el_rad);
        
        // Random initial direction
        std::uniform_real_distribution<double> angle_dist(0, 2 * M_PI);
        double heading = angle_dist(gen_);
        
        target.velocity.x = speed * std::cos(heading);
        target.velocity.y = speed * std::sin(heading);
        target.velocity.z = 0;
        
        targets_.push_back(target);
        
        std::cout << "Added bird target " << id << " at range " << start_range << "m" << std::endl;
    }
    
    /**
     * @brief Update all targets for next time step
     */
    void update(double dt) {
        std::normal_distribution<double> noise(0, 1);
        
        for (auto& target : targets_) {
            if (!target.active) continue;
            
            // Update position
            target.position = target.position + target.velocity * dt;
            
            // Type-specific behavior
            if (target.type == "DRONE") {
                // Drone: slow down when close, hover at certain range
                double range = target.position.norm();
                
                if (range < 500) {
                    // Start hovering
                    target.velocity = target.velocity * 0.9;
                    
                    // Add small random motion (GPS drift)
                    target.velocity.x += noise(gen_) * 0.5;
                    target.velocity.y += noise(gen_) * 0.5;
                    target.velocity.z += noise(gen_) * 0.1;
                }
                
                // Check if out of range
                if (range > 15000 || range < 10) {
                    target.active = false;
                }
            }
            else if (target.type == "BIRD") {
                // Bird: erratic motion
                target.velocity.x += noise(gen_) * 2.0;
                target.velocity.y += noise(gen_) * 2.0;
                target.velocity.z += noise(gen_) * 0.5;
                
                // Limit speed
                double speed = target.velocity.norm();
                if (speed > 20) {
                    target.velocity = target.velocity * (20.0 / speed);
                }
                if (speed < 5) {
                    target.velocity = target.velocity * (5.0 / speed);
                }
                
                // Keep altitude reasonable
                if (target.position.z < 50) {
                    target.velocity.z += 1.0;
                }
                if (target.position.z > 500) {
                    target.velocity.z -= 1.0;
                }
                
                double range = target.position.norm();
                if (range > 10000 || range < 50) {
                    target.active = false;
                }
            }
        }
    }
    
    /**
     * @brief Generate detections from all targets
     */
    std::vector<Detection> generateDetections(uint32_t sensor_id, uint32_t& det_id) {
        std::vector<Detection> detections;
        std::normal_distribution<double> range_noise(0, 2.0);
        std::normal_distribution<double> angle_noise(0, 0.3);
        
        for (const auto& target : targets_) {
            if (!target.active) continue;
            
            Detection det;
            det.sensor_id = sensor_id;
            det.detection_id = det_id++;
            det.timestamp_us = std::chrono::duration_cast<std::chrono::microseconds>(
                std::chrono::system_clock::now().time_since_epoch()).count();
            det.received_time = now();
            
            // Convert to polar with noise
            double x = target.position.x;
            double y = target.position.y;
            double z = target.position.z;
            
            det.range_m = std::sqrt(x*x + y*y + z*z) + range_noise(gen_);
            det.azimuth_deg = std::atan2(x, y) * 180.0 / M_PI + angle_noise(gen_);
            double horiz_range = std::sqrt(x*x + y*y);
            det.elevation_deg = std::atan2(z, horiz_range) * 180.0 / M_PI + angle_noise(gen_);
            
            // Radial velocity
            double radial_vel = (target.position.x * target.velocity.x + 
                                 target.position.y * target.velocity.y +
                                 target.position.z * target.velocity.z) / det.range_m;
            det.radial_velocity_mps = radial_vel + range_noise(gen_) * 0.1;
            
            det.rcs_dbsm = target.rcs_dbsm;
            det.snr_db = target.snr_db + range_noise(gen_);
            det.power_db = target.snr_db - 20;
            
            detections.push_back(det);
        }
        
        return detections;
    }
    
    /**
     * @brief Generate clutter detections
     */
    std::vector<Detection> generateClutter(uint32_t sensor_id, uint32_t& det_id,
                                           int num_clutter) {
        std::vector<Detection> clutter;
        std::uniform_real_distribution<double> range_dist(100, 5000);
        std::uniform_real_distribution<double> az_dist(-180, 180);
        std::uniform_real_distribution<double> el_dist(-5, 30);
        std::normal_distribution<double> snr_dist(12, 3);
        
        for (int i = 0; i < num_clutter; ++i) {
            Detection det;
            det.sensor_id = sensor_id;
            det.detection_id = det_id++;
            det.timestamp_us = std::chrono::duration_cast<std::chrono::microseconds>(
                std::chrono::system_clock::now().time_since_epoch()).count();
            det.received_time = now();
            
            det.range_m = range_dist(gen_);
            det.azimuth_deg = az_dist(gen_);
            det.elevation_deg = el_dist(gen_);
            det.radial_velocity_mps = std::uniform_real_distribution<double>(-1, 1)(gen_);
            det.rcs_dbsm = -20;
            det.snr_db = snr_dist(gen_);
            det.power_db = det.snr_db - 30;
            
            clutter.push_back(det);
        }
        
        return clutter;
    }
    
    size_t activeTargetCount() const {
        size_t count = 0;
        for (const auto& t : targets_) {
            if (t.active) count++;
        }
        return count;
    }

private:
    std::vector<Target> targets_;
    std::mt19937 gen_;
};

int main(int argc, char* argv[]) {
    // Initialize socket subsystem (required on Windows)
    platform::SocketInitializer socket_init;
    if (!socket_init.isInitialized()) {
        std::cerr << "Failed to initialize socket subsystem" << std::endl;
        return 1;
    }
    
    // Parse arguments
    std::string target_ip = "127.0.0.1";
    int target_port = 5000;
    std::string scenario = "mixed";
    double update_rate_hz = 20.0;
    
    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        
        if (arg == "-h" || arg == "--help") {
            std::cout << "DSP Detection Sender for CUAS Tracker Testing\n\n"
                      << "Usage: " << argv[0] << " [options]\n\n"
                      << "Options:\n"
                      << "  -i, --ip IP          Target IP address (default: 127.0.0.1)\n"
                      << "  -p, --port PORT      Target port (default: 5000)\n"
                      << "  -s, --scenario NAME  Scenario: drone, bird, clutter, mixed (default: mixed)\n"
                      << "  -r, --rate HZ        Update rate in Hz (default: 20)\n"
                      << "  -h, --help           Show this help\n"
                      << std::endl;
            return 0;
        }
        
        if ((arg == "-i" || arg == "--ip") && i + 1 < argc) {
            target_ip = argv[++i];
        } else if ((arg == "-p" || arg == "--port") && i + 1 < argc) {
            target_port = std::stoi(argv[++i]);
        } else if ((arg == "-s" || arg == "--scenario") && i + 1 < argc) {
            scenario = argv[++i];
        } else if ((arg == "-r" || arg == "--rate") && i + 1 < argc) {
            update_rate_hz = std::stod(argv[++i]);
        }
    }
    
    // Setup signal handler (cross-platform)
    platform::installSignalHandler(SIGINT, signalHandler);
    platform::installSignalHandler(SIGTERM, signalHandler);
    
    // Initialize sender
    io::UDPDetectionSender sender;
    if (!sender.initialize(target_ip, target_port)) {
        std::cerr << "Failed to initialize UDP sender" << std::endl;
        return 1;
    }
    
    std::cout << "DSP Detection Sender" << std::endl;
    std::cout << "===================" << std::endl;
    std::cout << "Target: " << target_ip << ":" << target_port << std::endl;
    std::cout << "Scenario: " << scenario << std::endl;
    std::cout << "Rate: " << update_rate_hz << " Hz" << std::endl;
    std::cout << "Press Ctrl+C to stop" << std::endl << std::endl;
    
    // Setup scenario
    TargetSimulator sim;
    
    if (scenario == "drone" || scenario == "mixed") {
        sim.addDrone(1, 3000, 45, 10, 15);    // Approaching drone from NE
        sim.addDrone(2, 2500, -30, 15, 12);   // Another drone from NW
    }
    
    if (scenario == "bird" || scenario == "mixed") {
        sim.addBird(3, 1500, 90, 5, 12);      // Bird to the East
        sim.addBird(4, 2000, -90, 8, 10);     // Bird to the West
    }
    
    int clutter_per_frame = 0;
    if (scenario == "clutter" || scenario == "mixed") {
        clutter_per_frame = 5;
    }
    
    // Main loop
    double dt = 1.0 / update_rate_hz;
    uint64_t period_us = static_cast<uint64_t>(1000000.0 / update_rate_hz);
    uint32_t frame_number = 0;
    uint32_t detection_id = 0;
    const uint32_t sensor_id = 1;
    
    while (g_running) {
        auto frame_start = std::chrono::steady_clock::now();
        
        // Update simulation
        sim.update(dt);
        
        // Generate detections
        auto detections = sim.generateDetections(sensor_id, detection_id);
        
        // Add clutter
        if (clutter_per_frame > 0) {
            auto clutter = sim.generateClutter(sensor_id, detection_id, clutter_per_frame);
            detections.insert(detections.end(), clutter.begin(), clutter.end());
        }
        
        // Send detections
        for (const auto& det : detections) {
            sender.send(det, frame_number);
        }
        
        // Status output
        if (frame_number % 100 == 0) {
            std::cout << "Frame " << frame_number << ": " 
                      << detections.size() << " detections sent ("
                      << sim.activeTargetCount() << " active targets)"
                      << std::endl;
        }
        
        frame_number++;
        
        // Check if all targets are gone
        if (sim.activeTargetCount() == 0 && scenario != "clutter") {
            std::cout << "All targets out of range. Restarting scenario..." << std::endl;
            sim = TargetSimulator();
            
            if (scenario == "drone" || scenario == "mixed") {
                sim.addDrone(1, 3000 + (frame_number % 1000), 45, 10, 15);
                sim.addDrone(2, 2500 + (frame_number % 800), -30, 15, 12);
            }
            if (scenario == "bird" || scenario == "mixed") {
                sim.addBird(3, 1500, 90 + static_cast<double>(frame_number % 90), 5, 12);
                sim.addBird(4, 2000, -90 - static_cast<double>(frame_number % 90), 8, 10);
            }
        }
        
        // Rate limiting
        auto frame_end = std::chrono::steady_clock::now();
        auto elapsed = std::chrono::duration_cast<std::chrono::microseconds>(
            frame_end - frame_start).count();
        
        if (elapsed < static_cast<long>(period_us)) {
            std::this_thread::sleep_for(
                std::chrono::microseconds(period_us - static_cast<uint64_t>(elapsed)));
        }
    }
    
    std::cout << "\nSender stopped. Total frames: " << frame_number << std::endl;
    
    return 0;
}
