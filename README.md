# I-Bus → ROS 2 Bridge

A ROS 2 node that reads **FlySky I-Bus** RC frames from a serial port and publishes normalized channel data as ROS 2 topics.

## Features

- **Low-latency I-Bus decoding** (≤ 10 ms)
- **Per-channel normalized topics** (`/ibus/ch<N>` → `Float32`)
- **Combined raw array** (`/ibus/channels` → `UInt16MultiArray`)
- **Continuous diagnostics** and health monitoring
- **Auto-reconnect** with exponential backoff
- **Optional rotating logs** of raw and decoded data
- **Configurable via ROS 2 parameters**

## Channel Normalization

| Channels | Range | Description |
|----------|-------|-------------|
| 1, 2, 4, 7, 8 | −1.0 → +1.0 | Centered controls (sticks, knobs) |
| 3, 5, 6 | 0.0 → 1.0 | One-sided controls (throttle, switches) |

## Topics

| Topic | Type | Description |
|-------|------|-------------|
| `/ibus/channels` | `std_msgs/UInt16MultiArray` | Raw channel values (1–8) |
| `/ibus/ch1` | `std_msgs/Float32` | Normalized value (−1 … +1) |
| `/ibus/ch2` | `std_msgs/Float32` | Normalized value (−1 … +1) |
| `/ibus/ch3` | `std_msgs/Float32` | Normalized value (0 … 1) |
| `/ibus/ch4` | `std_msgs/Float32` | Normalized value (−1 … +1) |
| `/ibus/ch5` | `std_msgs/Float32` | Normalized value (0 … 1) |
| `/ibus/ch6` | `std_msgs/Float32` | Normalized value (0 … 1) |
| `/ibus/ch7` | `std_msgs/Float32` | Normalized value (−1 … +1) |
| `/ibus/ch8` | `std_msgs/Float32` | Normalized value (−1 … +1) |
| `/ibus/health` | `std_msgs/String` | Health status (OK/STALE/DISCONNECTED) |
| `/diagnostics` | `diagnostic_msgs/DiagnosticArray` | System diagnostics |

## Requirements

- **Hardware**: Raspberry Pi 4/5
- **OS**: Ubuntu 24.04 LTS (64-bit)
- **ROS 2**: Jazzy
- **Serial**: 115200 baud, 8-N-1

## Installation

### 1. Build the Package

```bash
cd ~/ros2_ws
colcon build --packages-select ibus_bridge
source install/setup.bash
```

### 2. Setup Serial Port Permissions

Create a udev rule for your I-Bus device:

```bash
sudo nano /etc/udev/rules.d/99-ibus.rules
```

Add:
```
SUBSYSTEM=="tty", ATTRS{idVendor}=="YOUR_VENDOR_ID", ATTRS{idProduct}=="YOUR_PRODUCT_ID", MODE="0666", GROUP="dialout"
```

Reload udev rules:
```bash
sudo udevadm control --reload-rules
sudo udevadm trigger
```

### 3. Add User to Dialout Group

```bash
sudo usermod -a -G dialout $USER
```

**Note**: You need to log out and back in for group changes to take effect.

## Usage

### Basic Launch

```bash
ros2 launch ibus_bridge ibus_bridge.launch.py
```

### Custom Port/Baud

```bash
ros2 launch ibus_bridge ibus_bridge.launch.py port:=/dev/ttyUSB0 baud:=115200
```

### Direct Node Execution

```bash
ros2 run ibus_bridge ibus_bridge_node --ros-args -p port:=/dev/ttyS0 -p baud:=115200
```

## Configuration

Edit `ibus_bridge_config.yaml` to customize:

```yaml
ibus_bridge:
  ros__parameters:
    port: /dev/ttyS0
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
      # ... more channels
```

### Parameters

| Parameter | Default | Description |
|-----------|---------|-------------|
| `port` | `/dev/ttyS0` | Serial port path |
| `baud` | `115200` | Serial baud rate |
| `max_channels` | `8` | Maximum channels to process |
| `publish_rate_hz` | `100` | Publishing rate (10-200 Hz) |
| `publish_per_channel` | `true` | Enable per-channel topics |
| `publish_combined` | `true` | Enable combined channels topic |
| `enable_logging` | `true` | Enable data logging |
| `log_rotation_files` | `5` | Number of log files to keep |
| `log_rotation_size_mb` | `10` | Max size per log file (MB) |

## Monitoring

### Check Health Status

```bash
ros2 topic echo /ibus/health
```

### View Diagnostics

```bash
ros2 topic echo /diagnostics
```

### Monitor Channel Data

```bash
# All channels
ros2 topic echo /ibus/channels

# Specific channel
ros2 topic echo /ibus/ch1
```

### Check Node Status

```bash
ros2 node list
ros2 node info /ibus_bridge_node
```

## Logging

When enabled, logs are saved to:
- `logs/ibus_raw.bin` - Binary raw data
- `logs/ibus_data.csv` - CSV formatted data

Log rotation automatically manages file sizes and retention.

## Troubleshooting

### Serial Port Issues

1. **Permission denied**: Ensure user is in `dialout` group
2. **Port not found**: Check device path with `ls /dev/tty*`
3. **No data**: Verify baud rate and I-Bus connection

### Common Commands

```bash
# List serial devices
ls /dev/tty*

# Check permissions
ls -l /dev/ttyS0

# Test serial communication
sudo minicom -D /dev/ttyS0 -b 115200

# Check node logs
ros2 log info /ibus_bridge_node
```

### Performance Issues

- Reduce `publish_rate_hz` if CPU usage is high
- Disable logging if disk I/O is a concern
- Check for serial buffer overruns in diagnostics

## Development

### Build with Debug Info

```bash
colcon build --packages-select ibus_bridge --cmake-args -DCMAKE_BUILD_TYPE=Debug
```

### Run Tests

```bash
colcon test --packages-select ibus_bridge
colcon test-result --all
```

### Code Style

The code follows ROS 2 C++ style guidelines with:
- 2-space indentation
- Snake_case for variables and functions
- PascalCase for classes
- Comprehensive error handling

## License

MIT License - see LICENSE file for details.

## Support

For issues and questions:
1. Check the troubleshooting section
2. Review ROS 2 logs: `ros2 log info /ibus_bridge_node`
3. Verify I-Bus protocol compliance
4. Check serial port configuration






