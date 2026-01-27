# CUAS Radar Multi-Target Tracker

A defense-grade, real-time multi-target tracking system for FMCW-based Counter-UAS (C-UAS) radar applications.

## System Overview

The CUAS Radar Tracker is a modular, configurable, algorithm-agnostic tracking pipeline that:

- Receives radar detections from DSP subsystems via UDP
- Processes detections through a configurable pipeline
- Produces stable tracks with classification for C2 systems
- Supports multiple radars and high detection density

### Architecture

```
┌─────────────────────────────────────────────────────────────────────────────┐
│                         CUAS RADAR TRACKER PIPELINE                          │
├─────────────────────────────────────────────────────────────────────────────┤
│                                                                              │
│  DSP UDP ──► DetectionReceiver ──► Preprocessing ──► Clustering (DBSCAN)    │
│                                        │                  │                  │
│                                        ▼                  ▼                  │
│              ┌──────────────────────────────────────────────────┐           │
│              │            TRACK PROCESSING CORE                  │           │
│              │                                                   │           │
│              │  ┌─────────┐  ┌────────────┐  ┌────────────┐    │           │
│              │  │Prediction│─►│Association │─►│   Update   │    │           │
│              │  │(EKF/IMM/ │  │(NN/GNN/   │  │            │    │           │
│              │  │ PF/MHT)  │  │JPDA/MHT)  │  │            │    │           │
│              │  └─────────┘  └────────────┘  └────────────┘    │           │
│              └──────────────────────────────────────────────────┘           │
│                                        │                                     │
│                                        ▼                                     │
│              TrackManagement ──► Classification ──► TrackPublisher ──► C2    │
│              (M/N Logic)         (Rule-based/ML)    (UDP)                    │
│                                                                              │
└─────────────────────────────────────────────────────────────────────────────┘
```

## Features

### Filtering Algorithms (Configurable)
- **EKF**: Extended Kalman Filter with constant velocity model
- **IMM**: Interacting Multiple Model (CV + CA models)
- **Particle Filter**: Sequential Monte Carlo for non-linear/non-Gaussian scenarios
- **MHT**: Multiple Hypothesis Tracker (skeleton with extension hooks)

### Association Algorithms (Configurable)
- **Nearest Neighbor**: Simple greedy association
- **GNN**: Global Nearest Neighbor with Hungarian algorithm
- **Mahalanobis Gating**: Statistical distance-based gating

### Track Management
- M-out-of-N confirmation logic
- Track states: Tentative → Confirmed → Coasting → Lost
- Confidence scoring with decay and boost
- Safe ID recycling

### Classification
- Rule-based classification using radar features
- Hovering detection (drone characteristic)
- Speed pattern analysis
- ML-ready interface for future CNN/LSTM integration

### Target Classes
- DRONE
- BIRD
- CLUTTER
- UNKNOWN

## Building

### Requirements
- C++17 compatible compiler
  - **Linux**: GCC 8+ or Clang 7+
  - **Windows**: MSVC 2019+ or MinGW-w64 (GCC 8+)
- CMake 3.14+

### Build Commands (Linux)

```bash
# Create build directory
mkdir build && cd build

# Configure
cmake ..

# Build
make -j$(nproc)

# Install (optional)
sudo make install
```

### Build Commands (Windows with MSVC)

```cmd
mkdir build
cd build
cmake ..
cmake --build . --config Release
```

### Build Commands (Windows with MinGW)

```cmd
mkdir build
cd build
cmake -G "MinGW Makefiles" ..
mingw32-make
```

### Build Options

```bash
# Debug build with symbols
cmake -DCMAKE_BUILD_TYPE=Debug ..

# With sanitizers (Linux/macOS only)
cmake -DENABLE_SANITIZERS=ON ..

# Without test harness
cmake -DBUILD_TESTS=OFF ..
```

## Usage

### Running the Tracker

```bash
# With configuration file
./cuas_tracker config/tracker_config.yaml

# Generate sample configuration
./cuas_tracker --generate > my_config.yaml

# Show help
./cuas_tracker --help
```

### Running the Test Harness

Terminal 1 - Start the tracker:
```bash
./cuas_tracker config/tracker_config.yaml
```

Terminal 2 - Start the DSP simulator:
```bash
./dsp_sender -i 127.0.0.1 -p 5000 -s mixed
```

Terminal 3 - View tracks:
```bash
./track_receiver -i 0.0.0.0 -p 5001
```

### DSP Sender Options

```bash
./dsp_sender [options]
  -i, --ip IP          Target IP (default: 127.0.0.1)
  -p, --port PORT      Target port (default: 5000)
  -s, --scenario NAME  drone, bird, clutter, mixed (default: mixed)
  -r, --rate HZ        Update rate (default: 20)
```

### Track Receiver Options

```bash
./track_receiver [options]
  -i, --ip IP          Listen IP (default: 0.0.0.0)
  -p, --port PORT      Listen port (default: 5001)
  -r, --rate HZ        Display refresh rate (default: 5)
```

## Configuration

The tracker is fully configurable via YAML file. See `config/tracker_config.yaml` for complete documentation.

### Key Configuration Sections

| Section | Description |
|---------|-------------|
| `preprocessing` | Coordinate conversion, SNR/range gating |
| `clustering` | DBSCAN parameters |
| `filter` | Filter type and noise parameters |
| `association` | Association algorithm and gating |
| `track_management` | M/N logic, coasting, deletion |
| `classification` | Classification thresholds |
| `network` | UDP ports and IPs |
| `system` | Threading, memory, logging |

### Example: Switch to IMM Filter

```yaml
filter:
  type: IMM
  process_noise_position: 1.0
  process_noise_velocity: 5.0
```

### Example: Enable GNN Association

```yaml
association:
  type: GNN
  gating_threshold_chi2: 9.21
```

## Message Formats

### Detection Message (DSP → Tracker)

| Field | Type | Description |
|-------|------|-------------|
| magic | uint32 | 0x44455443 ("DETC") |
| version | uint16 | Protocol version |
| timestamp_us | uint64 | Microseconds since epoch |
| sensor_id | uint32 | Radar sensor ID |
| range_m | double | Range in meters |
| azimuth_deg | double | Azimuth in degrees |
| elevation_deg | double | Elevation in degrees |
| radial_velocity_mps | double | Radial velocity in m/s |
| rcs_dbsm | double | RCS in dBsm |
| snr_db | double | SNR in dB |
| crc32 | uint32 | CRC32 checksum |

### Track Message (Tracker → C2)

| Field | Type | Description |
|-------|------|-------------|
| magic | uint32 | 0x54524B4D ("TRKM") |
| track_id | uint64 | Unique track ID |
| pos_x/y/z | double | Position in meters |
| vel_x/y/z | double | Velocity in m/s |
| cov_pos/vel | double | Covariance diagonals |
| status | uint8 | Track status |
| classification_label | uint8 | Classification |
| classification_confidence | double | Confidence [0,1] |
| is_approaching | uint8 | Threat indicator |
| sensor_ids | uint32[8] | Contributing sensors |
| crc32 | uint32 | CRC32 checksum |

## Project Structure

The project uses a proper include/src separation with cross-platform support:

```
/workspace/
├── CMakeLists.txt              # Build configuration
├── README.md                   # This file
├── config/
│   └── tracker_config.yaml     # Sample configuration
├── include/
│   └── cuas/
│       └── tracker/            # Header-only library
│           ├── core/
│           │   ├── platform.hpp    # Cross-platform abstractions
│           │   ├── types.hpp       # Data types and messages
│           │   ├── matrix.hpp      # Matrix operations
│           │   ├── memory_pool.hpp # Real-time memory management
│           │   ├── logger.hpp      # Logging system
│           │   └── interfaces.hpp  # Abstract interfaces
│           ├── config/
│           │   └── config.hpp      # Configuration parsing
│           ├── io/
│           │   └── udp_transport.hpp # Cross-platform UDP
│           ├── pipeline/
│           │   ├── preprocessing.hpp   # Coordinate conversion, gating
│           │   ├── track_manager.hpp   # Track lifecycle
│           │   └── tracker_pipeline.hpp # Main pipeline
│           ├── clustering/
│           │   └── dbscan.hpp      # DBSCAN clustering
│           ├── filters/
│           │   ├── ekf.hpp         # Extended Kalman Filter
│           │   ├── imm.hpp         # Interacting Multiple Model
│           │   ├── particle_filter.hpp # Particle Filter
│           │   └── mht.hpp         # Multiple Hypothesis Tracker
│           ├── association/
│           │   └── associator.hpp  # Association algorithms
│           └── classification/
│               └── classifier.hpp  # Target classification
├── src/
│   └── main.cpp                # Application entry point
└── test/
    ├── dsp_sender.cpp          # Detection simulator
    └── track_receiver.cpp      # Track display
```

### Platform Support

The tracker supports both **Windows** and **Linux** through a platform abstraction layer (`platform.hpp`) that provides:

- Cross-platform socket operations (WinSock2 on Windows, POSIX sockets on Linux)
- Cross-platform signal handling
- Cross-platform console color output
- Platform detection macros (`CUAS_PLATFORM_WINDOWS`, `CUAS_PLATFORM_LINUX`, etc.)

## Real-Time Considerations

The tracker is designed for real-time operation:

- **No heap allocation in hot path**: Pre-allocated memory pools
- **Lock-free queues**: SPSC and MPMC queues for pipeline stages
- **Configurable cycle rate**: Default 20 Hz, adjustable
- **Thread pinning**: Optional CPU affinity for determinism

## Extension Points

### Adding a New Filter

1. Implement `IFilter` interface
2. Add to `FilterType` enum
3. Update factory in `track_manager.hpp`
4. Add configuration options

### Adding a New Associator

1. Implement `IAssociator` interface
2. Add to `AssociationType` enum
3. Update factory in `associator.hpp`
4. Add configuration options

### Integrating ML Classification

1. Implement `IClassifier` interface
2. Load model in `MLClassifier::loadModel()`
3. Extract features and run inference
4. Set `classification.type: ml` in config

## Performance Tuning

| Parameter | Impact |
|-----------|--------|
| `tracker_cycle_rate_hz` | CPU usage vs latency |
| `num_particles` | PF accuracy vs CPU |
| `max_hypotheses` | MHT accuracy vs CPU |
| `clustering.enabled` | Reduces association complexity |
| `association.gating_threshold_chi2` | Association accuracy |

## License

Defense-grade CUAS Radar Tracker System
Copyright (c) 2024

## Contact

For questions and support, contact the development team.
