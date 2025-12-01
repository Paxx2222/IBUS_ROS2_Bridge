# I-Bus → ROS 2 Bridge (Raspberry Pi / Ubuntu 24.04 LTS / ROS 2 Jazzy)
## Product Requirements Document (PRD v4 – Final Release)

---

## 1. Summary
ROS 2 node that reads **FlySky I-Bus** RC frames from a serial port on a Raspberry Pi and publishes:

- **Per-channel normalized topics** (`/ibus/ch<N>` → `Float32`)
  - CH 1, 2, 4, 7, 8 → range −1 … +1
  - CH 3 (throttle), 5, 6 → range 0 … 1
- **Combined raw array** (`/ibus/channels` → `UInt16MultiArray`) for bulk access.
- Optional rotating **logs** of raw and decoded data.
- Continuous diagnostics and auto-reconnect.

---

## 2. Goals
- Stable, low-latency decoding of I-Bus (≤ 10 ms).
- Simple topic structure for consumers.
- Configuration via ROS 2 parameters.
- Optional persistent rotating logs.

---

## 3. Target Environment

| Component | Specification |
|------------|---------------|
| **Hardware** | Raspberry Pi 4 / 5 |
| **OS** | Ubuntu 24.04 LTS (64-bit) |
| **ROS 2 Distro** | Jazzy |
| **Serial** | 115200 baud, 8-N-1 |
| **Max Channels** | 8 |
| **Default Publish Rate** | 100 Hz (configurable 10–200 Hz) |

---

## 4. Functional Requirements

### 4.1 Serial Handling
- Configurable serial port (default `/dev/ttyUSB0`).
- Uses 115200 N81 by default.
- Validates I-Bus checksum.
- Auto-reconnect with exponential backoff.
- Graceful shutdown on SIGINT/SIGTERM.

### 4.2 I-Bus Decoding
- Parse up to 8 channels.
- Timestamp every frame.
- Maintain error counters.

### 4.3 ROS 2 Publications
| Topic | Type | Description |
|--------|------|-------------|
| `/ibus/channels` | `std_msgs/UInt16MultiArray` | Raw channel values (1–8) |
| `/ibus/ch<N>` | `std_msgs/Float32` | Normalized values (−1 … +1 or 0 … 1) |

QoS = BestEffort / KeepLast(10) / Volatile.

### 4.4 Normalization Rules
| Channels | Range | Meaning |
|-----------|--------|----------|
| 1, 2, 4, 7, 8 | −1.0 → +1.0 | Centered controls |
| 3, 5, 6 | 0.0 → 1.0 | One-sided controls |

### 4.5 Diagnostics
- `/diagnostics` → `diagnostic_msgs/DiagnosticArray` (1 Hz)
- `/ibus/health` → `std_msgs/String`: OK, STALE, DISCONNECTED
- Frame rate, error counts, uptime

### 4.6 Logging (Rotation)
- Enabled via `enable_logging: true`
- Rotating logs (default 5 files × 10 MB)
- Binary + CSV output

---

## 5. Configuration Parameters

```yaml
ibus_bridge:
  ros__parameters:
    port: /dev/ttyUSB0
    baud: 115200
    max_channels: 8
    publish_rate_hz: 100
    publish_per_channel: true
    publish_combined: true
    enable_logging: true
    log_rotation_files: 5
    log_rotation_size_mb: 10
    normalization:
      ch1: {min: 1000, center: 1500, max: 2000}
      ch2: {min: 1000, center: 1500, max: 2000}
      ch3: {min: 1000, max: 2000, zero_center: false}
      ch4: {min: 1000, center: 1500, max: 2000}
      ch5: {min: 1000, max: 2000, zero_center: false}
      ch6: {min: 1000, max: 2000, zero_center: false}
      ch7: {min: 1000, center: 1500, max: 2000}
      ch8: {min: 1000, center: 1500, max: 2000}
```

---

## 6. Non-Functional Requirements
| Category | Target |
|-----------|---------|
| Latency | ≤ 3 ms median, ≤ 10 ms p95 |
| CPU Load | ≤ 5 % core @ 100 Hz |
| Memory | ≤ 50 MB |
| Recovery | ≤ 5 s |
| Uptime | Continuous 24/7 |
| Security | ROS graph only |
| Diagnostics | INFO/WARN/ERROR levels |

---

## 7. Topics and Diagnostics Tree

```plaintext
/ibus_bridge_node
├── /ibus/channels                [std_msgs/UInt16MultiArray]
├── /ibus/ch1                     [std_msgs/Float32]  (−1..+1)
├── /ibus/ch2                     [std_msgs/Float32]  (−1..+1)
├── /ibus/ch3                     [std_msgs/Float32]  (0..1)
├── /ibus/ch4                     [std_msgs/Float32]  (−1..+1)
├── /ibus/ch5                     [std_msgs/Float32]  (0..1)
├── /ibus/ch6                     [std_msgs/Float32]  (0..1)
├── /ibus/ch7                     [std_msgs/Float32]  (−1..+1)
├── /ibus/ch8                     [std_msgs/Float32]  (−1..+1)
├── /ibus/health                  [std_msgs/String] (OK / STALE / DISCONNECTED)
└── /diagnostics                  [diagnostic_msgs/DiagnosticArray]
```

---

## 8. Acceptance Criteria
| Test | Pass Criteria |
|------|----------------|
| Frame parser | Valid frames decoded |
| Normalization | Correct ranges per channel |
| Latency | ≤ 10 ms p95 |
| Reconnect | Recovery ≤ 5 s |
| Logging | Rotation 5×10MB |
| Diagnostics | Accurate state transitions |

---

## 9. Deliverables
- ROS 2 package `ibus_bridge` (C++ rclcpp)
- Launch + YAML configs
- Diagnostics + logging subsystem
- README + udev guide
- Unit + integration tests
