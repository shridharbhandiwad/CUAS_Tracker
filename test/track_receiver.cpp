/**
 * @file track_receiver.cpp
 * @brief Track Display Receiver for testing
 * 
 * Receives track messages from tracker and displays formatted table.
 * Shows classification, confidence, position, velocity, and status.
 * 
 * Usage: track_receiver [listen_ip] [listen_port]
 * 
 * Cross-platform support: Windows and Linux/POSIX
 * 
 * @copyright Defense-grade CUAS Radar Tracker System
 */

#include <cuas/tracker/core/platform.hpp>
#include <cuas/tracker/core/types.hpp>
#include <cuas/tracker/io/udp_transport.hpp>

#include <iostream>
#include <iomanip>
#include <vector>
#include <map>
#include <chrono>
#include <thread>
#include <atomic>
#include <cmath>

std::atomic<bool> g_running{true};

void signalHandler(int signal) {
    if (signal == SIGINT || signal == SIGTERM) {
        std::cout << "\nShutdown signal received..." << std::endl;
        g_running = false;
    }
}

using namespace cuas::tracker;

/**
 * @brief Track display manager
 */
class TrackDisplay {
public:
    TrackDisplay() : colors_() {}
    
    void update(const TrackMessage& msg) {
        tracks_[msg.track_id] = msg;
        last_update_ = std::chrono::steady_clock::now();
    }
    
    void prune(double max_age_s = 5.0) {
        auto now_time = std::chrono::steady_clock::now();
        std::vector<uint64_t> to_remove;
        
        for (const auto& [id, track] : tracks_) {
            auto current_time = std::chrono::duration_cast<std::chrono::microseconds>(
                std::chrono::system_clock::now().time_since_epoch());
            
            double age = static_cast<double>(current_time.count() - track.timestamp_us) / 1000000.0;
            if (age > max_age_s) {
                to_remove.push_back(id);
            }
        }
        
        for (uint64_t id : to_remove) {
            tracks_.erase(id);
        }
        
        (void)now_time;  // Suppress unused variable warning
    }
    
    void print() {
        // Clear screen (cross-platform)
#ifdef CUAS_PLATFORM_WINDOWS
        system("cls");
#else
        std::cout << "\033[2J\033[H";
#endif
        
        std::cout << "+==========================================================================================================+\n";
        std::cout << "|                              CUAS RADAR TRACKER - TRACK DISPLAY                                         |\n";
        std::cout << "+==========================================================================================================+\n";
        
        if (tracks_.empty()) {
            std::cout << "|                                       No active tracks                                                  |\n";
        } else {
            // Header
            std::cout << "| " << std::left
                      << std::setw(8) << "TrackID"
                      << std::setw(10) << "Class"
                      << std::setw(7) << "Conf"
                      << std::setw(8) << "Status"
                      << std::setw(10) << "Range(m)"
                      << std::setw(10) << "Az(deg)"
                      << std::setw(10) << "El(deg)"
                      << std::setw(10) << "Speed"
                      << std::setw(6) << "Age"
                      << std::setw(9) << "Approach"
                      << " |\n";
            std::cout << "+----------------------------------------------------------------------------------------------------------+\n";
            
            // Tracks sorted by ID
            std::vector<std::pair<uint64_t, TrackMessage>> sorted_tracks(
                tracks_.begin(), tracks_.end());
            std::sort(sorted_tracks.begin(), sorted_tracks.end(),
                     [](const auto& a, const auto& b) { return a.first < b.first; });
            
            for (const auto& [id, track] : sorted_tracks) {
                // Compute polar coordinates
                double range = std::sqrt(track.pos_x * track.pos_x + 
                                        track.pos_y * track.pos_y + 
                                        track.pos_z * track.pos_z);
                double azimuth = std::atan2(track.pos_x, track.pos_y) * 180.0 / M_PI;
                double horiz_range = std::sqrt(track.pos_x * track.pos_x + 
                                              track.pos_y * track.pos_y);
                double elevation = std::atan2(track.pos_z, horiz_range) * 180.0 / M_PI;
                double speed = std::sqrt(track.vel_x * track.vel_x + 
                                        track.vel_y * track.vel_y + 
                                        track.vel_z * track.vel_z);
                
                // Classification with color
                std::string class_str;
                const char* color_start = "";
                const char* color_end = colors_.reset();
                
                Classification cls = static_cast<Classification>(track.classification_label);
                switch (cls) {
                    case Classification::DRONE:
                        class_str = "DRONE";
                        color_start = colors_.red();
                        break;
                    case Classification::BIRD:
                        class_str = "BIRD";
                        color_start = colors_.yellow();
                        break;
                    case Classification::CLUTTER:
                        class_str = "CLUTTER";
                        color_start = colors_.gray();
                        break;
                    default:
                        class_str = "UNKNOWN";
                        color_start = colors_.white();
                        break;
                }
                
                // Status
                std::string status_str;
                TrackStatus status = static_cast<TrackStatus>(track.status);
                switch (status) {
                    case TrackStatus::TENTATIVE: status_str = "TENT"; break;
                    case TrackStatus::CONFIRMED: status_str = "CONF"; break;
                    case TrackStatus::COASTING:  status_str = "COAST"; break;
                    case TrackStatus::LOST:      status_str = "LOST"; break;
                    default: status_str = "???"; break;
                }
                
                std::cout << "| " << color_start << std::left
                          << std::setw(8) << id
                          << std::setw(10) << class_str
                          << std::setw(7) << std::fixed << std::setprecision(2) 
                          << track.classification_confidence
                          << std::setw(8) << status_str
                          << std::setw(10) << std::fixed << std::setprecision(1) << range
                          << std::setw(10) << std::fixed << std::setprecision(1) << azimuth
                          << std::setw(10) << std::fixed << std::setprecision(1) << elevation
                          << std::setw(10) << std::fixed << std::setprecision(1) << speed
                          << std::setw(6) << track.age_frames
                          << std::setw(9) << (track.is_approaching ? "YES" : "no")
                          << color_end << " |\n";
            }
        }
        
        std::cout << "+==========================================================================================================+\n";
        std::cout << "| Active tracks: " << std::setw(3) << tracks_.size() 
                  << "                                                                                             |\n";
        std::cout << "+==========================================================================================================+\n";
        std::cout << std::flush;
    }
    
    size_t trackCount() const { return tracks_.size(); }

private:
    std::map<uint64_t, TrackMessage> tracks_;
    std::chrono::steady_clock::time_point last_update_;
    platform::ConsoleColorManager colors_;
};

int main(int argc, char* argv[]) {
    // Initialize socket subsystem (required on Windows)
    platform::SocketInitializer socket_init;
    if (!socket_init.isInitialized()) {
        std::cerr << "Failed to initialize socket subsystem" << std::endl;
        return 1;
    }
    
    // Enable console colors
    platform::enableConsoleColors();
    
    // Parse arguments
    std::string listen_ip = "0.0.0.0";
    int listen_port = 5001;
    double refresh_rate_hz = 5.0;
    
    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        
        if (arg == "-h" || arg == "--help") {
            std::cout << "Track Display Receiver for CUAS Tracker Testing\n\n"
                      << "Usage: " << argv[0] << " [options]\n\n"
                      << "Options:\n"
                      << "  -i, --ip IP          Listen IP address (default: 0.0.0.0)\n"
                      << "  -p, --port PORT      Listen port (default: 5001)\n"
                      << "  -r, --rate HZ        Refresh rate in Hz (default: 5)\n"
                      << "  -h, --help           Show this help\n"
                      << std::endl;
            return 0;
        }
        
        if ((arg == "-i" || arg == "--ip") && i + 1 < argc) {
            listen_ip = argv[++i];
        } else if ((arg == "-p" || arg == "--port") && i + 1 < argc) {
            listen_port = std::stoi(argv[++i]);
        } else if ((arg == "-r" || arg == "--rate") && i + 1 < argc) {
            refresh_rate_hz = std::stod(argv[++i]);
        }
    }
    
    // Setup signal handler (cross-platform)
    platform::installSignalHandler(SIGINT, signalHandler);
    platform::installSignalHandler(SIGTERM, signalHandler);
    
    // Initialize receiver
    io::UDPTrackReceiver receiver;
    if (!receiver.initialize(listen_ip, listen_port, 50)) {
        std::cerr << "Failed to initialize UDP receiver on " 
                  << listen_ip << ":" << listen_port << std::endl;
        return 1;
    }
    
    std::cout << "Track Display Receiver" << std::endl;
    std::cout << "=====================" << std::endl;
    std::cout << "Listening on: " << listen_ip << ":" << listen_port << std::endl;
    std::cout << "Press Ctrl+C to stop" << std::endl << std::endl;
    
    std::this_thread::sleep_for(std::chrono::seconds(2));
    
    TrackDisplay display;
    uint64_t period_us = static_cast<uint64_t>(1000000.0 / refresh_rate_hz);
    uint64_t total_received = 0;
    
    while (g_running) {
        auto cycle_start = std::chrono::steady_clock::now();
        
        // Receive all available track messages
        std::vector<TrackMessage> tracks;
        size_t received = receiver.receiveBatch(tracks, 100);
        total_received += received;
        
        for (const auto& track : tracks) {
            display.update(track);
        }
        
        // Prune old tracks
        display.prune(3.0);
        
        // Update display
        display.print();
        
        // Rate limiting
        auto cycle_end = std::chrono::steady_clock::now();
        auto elapsed = std::chrono::duration_cast<std::chrono::microseconds>(
            cycle_end - cycle_start).count();
        
        if (elapsed < static_cast<long>(period_us)) {
            std::this_thread::sleep_for(
                std::chrono::microseconds(period_us - static_cast<uint64_t>(elapsed)));
        }
    }
    
    std::cout << "\nReceiver stopped. Total tracks received: " << total_received << std::endl;
    
    return 0;
}
