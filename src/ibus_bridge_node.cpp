#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/u_int16_multi_array.hpp>
#include <std_msgs/msg/string.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <diagnostic_msgs/msg/key_value.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>

#include "ibus_bridge/ibus_parser.hpp"

#include <fstream>
#include <chrono>
#include <thread>
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>
#include <sys/stat.h>
#include <filesystem>
#include <iomanip>
#include <iostream>

namespace ibus_bridge
{

class IbusBridgeNode : public rclcpp::Node
{
public:
  IbusBridgeNode(bool enable_dump = false) : Node("ibus_bridge_node"), enable_console_dump_(enable_dump)
  {
    // Initialize last_channels_ with default values
    last_channels_.resize(8, 1500);  // Default center values
    
    // Declare parameters
    declareParameters();
    
    // Load parameters
    loadParameters();
    
    // Initialize publishers
    initializePublishers();
    
    // Initialize diagnostics
    initializeDiagnostics();
    
    // Initialize logging
    initializeLogging();
    
    // Setup serial port
    if (!setupSerialPort()) {
      RCLCPP_ERROR(this->get_logger(), "Failed to setup serial port");
      return;
    }
    
    // Create timer for periodic publishing at configured rate
    publish_timer_ = this->create_wall_timer(
      std::chrono::milliseconds(1000 / publish_rate_hz_),
      std::bind(&IbusBridgeNode::publishTimerCallback, this));
    
    // Create timer for diagnostics
    diagnostics_timer_ = this->create_wall_timer(
      std::chrono::seconds(1),
      std::bind(&IbusBridgeNode::diagnosticsTimerCallback, this));
    
    // Create timer for reading serial data - maximum frequency for minimal latency
    int read_interval_us = 1000000 / serial_read_frequency_hz_;  // Convert Hz to microseconds
    read_timer_ = this->create_wall_timer(
      std::chrono::microseconds(read_interval_us),
      std::bind(&IbusBridgeNode::readSerialData, this));
    
    // Create timer for console dump if enabled
    if (enable_console_dump_) {
      dump_timer_ = this->create_wall_timer(
        std::chrono::seconds(1),
        std::bind(&IbusBridgeNode::dumpTimerCallback, this));
      
      // Print header for column format
      printDumpHeader();
    }
    
    RCLCPP_INFO(this->get_logger(), "I-Bus Bridge Node started");
    RCLCPP_INFO(this->get_logger(), "Port: %s, Baud: %d, Publish Rate: %d Hz, Serial Read: %d Hz", 
                port_.c_str(), baud_rate_, publish_rate_hz_, serial_read_frequency_hz_);
    if (enable_console_dump_) {
      RCLCPP_INFO(this->get_logger(), "Console dump enabled - channels will be printed every second");
    }
  }
  
  ~IbusBridgeNode()
  {
    if (serial_fd_ >= 0) {
      close(serial_fd_);
    }
  }

private:
  
  void printDumpHeader()
  {
    std::cout << std::endl;
    std::cout << "=== I-Bus Channel Dump (Raw | Normalized) ===" << std::endl;
    std::cout << std::setw(8) << "Time" 
              << std::setw(8) << "CH1" 
              << std::setw(8) << "CH2" 
              << std::setw(8) << "CH3" 
              << std::setw(8) << "CH4" 
              << std::setw(8) << "CH5" 
              << std::setw(8) << "CH6" 
              << std::setw(8) << "CH7" 
              << std::setw(8) << "CH8" 
              << " | " << std::setw(7) << "CH1" << " " << std::setw(7) << "CH2" << " " 
              << std::setw(7) << "CH3" << " " << std::setw(7) << "CH4" << " " 
              << std::setw(7) << "CH5" << " " << std::setw(7) << "CH6" << " " 
              << std::setw(7) << "CH7" << " " << std::setw(7) << "CH8" << std::endl;
    std::cout << std::setw(8) << "(ms)" 
              << std::setw(8) << "Raw" 
              << std::setw(8) << "Raw" 
              << std::setw(8) << "Raw" 
              << std::setw(8) << "Raw" 
              << std::setw(8) << "Raw" 
              << std::setw(8) << "Raw" 
              << std::setw(8) << "Raw" 
              << std::setw(8) << "Raw" 
              << " | " << std::setw(7) << "Norm" << " " << std::setw(7) << "Norm" << " " 
              << std::setw(7) << "Norm" << " " << std::setw(7) << "Norm" << " " 
              << std::setw(7) << "Norm" << " " << std::setw(7) << "Norm" << " " 
              << std::setw(7) << "Norm" << " " << std::setw(7) << "Norm" << std::endl;
    std::cout << std::string(120, '-') << std::endl;
  }
  
  void dumpTimerCallback()
  {
    if (!enable_console_dump_) {
      return;
    }
    
    auto now = std::chrono::steady_clock::now();
    auto timestamp = std::chrono::duration_cast<std::chrono::milliseconds>(
      now.time_since_epoch()).count();
    
    std::cout << std::setw(8) << (timestamp % 100000);  // Show last 5 digits of timestamp
    
    // Print raw channel values
    for (size_t i = 0; i < 8; ++i) {
      if (i < last_channels_.size()) {
        std::cout << std::setw(8) << last_channels_[i];
      } else {
        std::cout << std::setw(8) << "0";
      }
    }
    
    // Print normalized values for debugging
    std::cout << " | ";
    for (size_t i = 0; i < 8; ++i) {
      if (i < last_channels_.size()) {
        float normalized = parser_.normalizeChannel(i, last_channels_[i]);
        std::cout << std::setw(6) << std::fixed << std::setprecision(2) << normalized << " ";
      } else {
        std::cout << std::setw(7) << "0.00 ";
      }
    }
    std::cout << std::endl;
  }
  
  void declareParameters()
  {
    // Serial configuration
    this->declare_parameter("port", "/dev/ttyS0");
    this->declare_parameter("baud", 115200);
    this->declare_parameter("parity", "none");
    this->declare_parameter("stop_bits", 1);
    this->declare_parameter("data_bits", 8);
    
    // Publishing configuration
    this->declare_parameter("max_channels", 8);
    this->declare_parameter("publish_rate_hz", 100);
    this->declare_parameter("publish_per_channel", true);
    this->declare_parameter("publish_combined", true);
    this->declare_parameter("immediate_publish", true);  // Publish immediately on new data
    this->declare_parameter("serial_read_frequency_hz", 10000);  // 10kHz default
    
    // Logging configuration
    this->declare_parameter("enable_logging", true);
    this->declare_parameter("log_rotation_files", 5);
    this->declare_parameter("log_rotation_size_mb", 10);
    
    // Channel normalization parameters
    for (int i = 1; i <= 8; ++i) {
      std::string ch_name = "ch" + std::to_string(i);
      this->declare_parameter("normalization." + ch_name + ".min", 1000);
      this->declare_parameter("normalization." + ch_name + ".max", 2000);
      this->declare_parameter("normalization." + ch_name + ".center", 1500);
      this->declare_parameter("normalization." + ch_name + ".zero_center", true);
    }
  }
  
  void loadParameters()
  {
    port_ = this->get_parameter("port").as_string();
    baud_rate_ = this->get_parameter("baud").as_int();
    max_channels_ = this->get_parameter("max_channels").as_int();
    publish_rate_hz_ = this->get_parameter("publish_rate_hz").as_int();
    publish_per_channel_ = this->get_parameter("publish_per_channel").as_bool();
    publish_combined_ = this->get_parameter("publish_combined").as_bool();
    immediate_publish_ = this->get_parameter("immediate_publish").as_bool();
    serial_read_frequency_hz_ = this->get_parameter("serial_read_frequency_hz").as_int();
    enable_logging_ = this->get_parameter("enable_logging").as_bool();
    log_rotation_files_ = this->get_parameter("log_rotation_files").as_int();
    log_rotation_size_mb_ = this->get_parameter("log_rotation_size_mb").as_int();
    
    // Load channel configurations
    for (int i = 1; i <= 8; ++i) {
      std::string ch_name = "ch" + std::to_string(i);
      ChannelConfig config;
      config.min_value = this->get_parameter("normalization." + ch_name + ".min").as_int();
      config.max_value = this->get_parameter("normalization." + ch_name + ".max").as_int();
      config.center_value = this->get_parameter("normalization." + ch_name + ".center").as_int();
      config.zero_center = this->get_parameter("normalization." + ch_name + ".zero_center").as_bool();
      
      // Override with correct settings based on PRD
      if (i == 3 || i == 5 || i == 6) {  // CH3, CH5, CH6 are one-sided
        config.zero_center = false;
      } else {  // CH1, CH2, CH4, CH7, CH8 are centered
        config.zero_center = true;
      }
      
      parser_.setChannelConfig(i - 1, config);  // 0-indexed
      
      RCLCPP_DEBUG(this->get_logger(), "Channel %d: min=%d, max=%d, center=%d, zero_center=%s", 
                   i, config.min_value, config.max_value, config.center_value, 
                   config.zero_center ? "true" : "false");
    }
  }
  
  void initializePublishers()
  {
    // Combined channels publisher
    if (publish_combined_) {
      combined_pub_ = this->create_publisher<std_msgs::msg::UInt16MultiArray>(
        "/ibus/channels", 10);
    }
    
    // Per-channel publishers
    if (publish_per_channel_) {
      for (int i = 1; i <= max_channels_; ++i) {
        std::string topic_name = "/ibus/ch" + std::to_string(i);
        auto pub = this->create_publisher<std_msgs::msg::Float32>(topic_name, 10);
        channel_pubs_.push_back(pub);
      }
    }
    
    // Health status publisher
    health_pub_ = this->create_publisher<std_msgs::msg::String>("/ibus/health", 10);
    
    // Diagnostics publisher
    diagnostics_pub_ = this->create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
      "/diagnostics", 10);
  }
  
  void initializeDiagnostics()
  {
    last_frame_time_ = std::chrono::steady_clock::now();
    start_time_ = std::chrono::steady_clock::now();
    health_status_ = "DISCONNECTED";
  }
  
  void initializeLogging()
  {
    if (!enable_logging_) {
      return;
    }
    
    // Create logs directory
    std::filesystem::create_directories("logs");
    
    // Initialize log files
    log_file_binary_ = std::make_unique<std::ofstream>("logs/ibus_raw.bin", std::ios::binary);
    log_file_csv_ = std::make_unique<std::ofstream>("logs/ibus_data.csv");
    
    if (log_file_csv_->is_open()) {
      *log_file_csv_ << "timestamp,ch1,ch2,ch3,ch4,ch5,ch6,ch7,ch8,checksum\n";
    }
  }
  
  bool setupSerialPort()
  {
    serial_fd_ = open(port_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (serial_fd_ < 0) {
      RCLCPP_ERROR(this->get_logger(), "Failed to open serial port: %s", port_.c_str());
      return false;
    }
    
    struct termios tty;
    if (tcgetattr(serial_fd_, &tty) != 0) {
      RCLCPP_ERROR(this->get_logger(), "Failed to get serial port attributes");
      return false;
    }
    
    // Configure serial port
    cfsetospeed(&tty, B115200);
    cfsetispeed(&tty, B115200);
    
    tty.c_cflag &= ~PARENB;  // No parity
    tty.c_cflag &= ~CSTOPB;  // 1 stop bit
    tty.c_cflag &= ~CSIZE;
    tty.c_cflag |= CS8;      // 8 data bits
    tty.c_cflag &= ~CRTSCTS; // No hardware flow control
    tty.c_cflag |= CREAD | CLOCAL; // Enable reading and ignore modem control lines
    
    tty.c_lflag &= ~ICANON;  // Disable canonical mode
    tty.c_lflag &= ~ECHO;    // Disable echo
    tty.c_lflag &= ~ECHOE;   // Disable erasure
    tty.c_lflag &= ~ECHONL;  // Disable new-line echo
    tty.c_lflag &= ~ISIG;    // Disable interpretation of INTR, QUIT and SUSP
    
    tty.c_iflag &= ~(IXON | IXOFF | IXANY); // Disable software flow control
    tty.c_iflag &= ~(IGNBRK | BRKINT | PARMRK | ISTRIP | INLCR | IGNCR | ICRNL);
    
    tty.c_oflag &= ~OPOST;   // Disable output processing
    tty.c_oflag &= ~ONLCR;   // Disable newline conversion
    
    tty.c_cc[VTIME] = 0;     // No timeout
    tty.c_cc[VMIN] = 0;      // Non-blocking read
    
    if (tcsetattr(serial_fd_, TCSANOW, &tty) != 0) {
      RCLCPP_ERROR(this->get_logger(), "Failed to set serial port attributes");
      return false;
    }
    
    RCLCPP_INFO(this->get_logger(), "Serial port configured successfully");
    return true;
  }
  
  void readSerialData()
  {
    if (serial_fd_ < 0) {
      return;
    }
    
    // Optimized buffer size for I-Bus frames (32 bytes each)
    uint8_t buffer[256];  // 8 frames worth
    ssize_t bytes_read = read(serial_fd_, buffer, sizeof(buffer));
    
    if (bytes_read > 0) {
      // Timestamp data reception immediately
      auto reception_time = std::chrono::steady_clock::now();
      
      // Process data in place to avoid vector copy overhead
      processRawData(buffer, bytes_read, reception_time);
      
      last_frame_time_ = reception_time;
      health_status_ = "OK";
    } else if (bytes_read < 0 && errno != EAGAIN && errno != EWOULDBLOCK) {
      RCLCPP_WARN(this->get_logger(), "Serial read error: %s", strerror(errno));
      health_status_ = "DISCONNECTED";
    }
  }
  
  void processRawData(const uint8_t* data, size_t length, std::chrono::steady_clock::time_point reception_time)
  {
    // Process data directly without vector copying for minimal latency
    for (size_t i = 0; i < length; ++i) {
      if (data[i] == 0x20 && i + 31 < length) {  // I-Bus header
        // Check if this looks like a complete frame
        if (data[i + 1] == 0x40) {  // I-Bus command
          // Quick checksum validation
          uint16_t checksum = 0xFFFF;
          for (int j = 0; j < 30; ++j) {
            checksum -= data[i + j];
          }
          
          if ((checksum & 0xFF) == data[i + 31]) {
            // Valid frame - extract channels immediately
            std::vector<uint16_t> channels;
            for (int ch = 0; ch < 8; ++ch) {
              uint16_t channel_value = data[i + 2 + ch * 2] | (data[i + 2 + ch * 2 + 1] << 8);
              channels.push_back(channel_value);
            }
            
            // Update last channels immediately
            last_channels_ = channels;
            
            // Publish immediately for minimal latency
            if (immediate_publish_) {
              publishChannelsImmediately(channels);
            }
            
            // Log asynchronously to avoid blocking
            if (enable_logging_) {
              logFrameAsync(channels, reception_time);
            }
          }
        }
      }
    }
  }
  
  void processFrame(const IbusFrame& frame)
  {
    if (!frame.valid || frame.channels.empty()) {
      return;
    }
    
    // Store last channel values for console dump
    last_channels_ = frame.channels;
    
    // Log raw data
    if (enable_logging_ && log_file_binary_->is_open()) {
      log_file_binary_->write(reinterpret_cast<const char*>(&frame.timestamp), 
                             sizeof(frame.timestamp));
      for (uint16_t channel : frame.channels) {
        log_file_binary_->write(reinterpret_cast<const char*>(&channel), sizeof(channel));
      }
      log_file_binary_->flush();
    }
    
    // Publish immediately if enabled (for low-latency response)
    if (immediate_publish_) {
      // Publish combined channels
      if (publish_combined_ && combined_pub_) {
        auto msg = std_msgs::msg::UInt16MultiArray();
        msg.data = frame.channels;
        combined_pub_->publish(msg);
      }
      
      // Publish per-channel normalized values
      if (publish_per_channel_) {
        for (size_t i = 0; i < frame.channels.size() && i < channel_pubs_.size(); ++i) {
          float normalized = parser_.normalizeChannel(i, frame.channels[i]);
          
          auto msg = std_msgs::msg::Float32();
          msg.data = normalized;
          channel_pubs_[i]->publish(msg);
        }
      }
    }
    
    // Log CSV data
    if (enable_logging_ && log_file_csv_->is_open()) {
      auto timestamp = std::chrono::duration_cast<std::chrono::milliseconds>(
        frame.timestamp.time_since_epoch()).count();
      
      *log_file_csv_ << timestamp;
      for (size_t i = 0; i < 8; ++i) {
        *log_file_csv_ << ",";
        if (i < frame.channels.size()) {
          *log_file_csv_ << frame.channels[i];
        } else {
          *log_file_csv_ << "0";
        }
      }
      *log_file_csv_ << "," << static_cast<int>(frame.checksum) << "\n";
      log_file_csv_->flush();
    }
  }
  
  void publishChannelsImmediately(const std::vector<uint16_t>& channels)
  {
    // Optimized immediate publishing for minimal latency
    if (publish_combined_ && combined_pub_) {
      auto msg = std_msgs::msg::UInt16MultiArray();
      msg.data = channels;
      combined_pub_->publish(msg);
    }
    
    if (publish_per_channel_) {
      for (size_t i = 0; i < channels.size() && i < channel_pubs_.size(); ++i) {
        float normalized = parser_.normalizeChannel(i, channels[i]);
        
        auto msg = std_msgs::msg::Float32();
        msg.data = normalized;
        channel_pubs_[i]->publish(msg);
      }
    }
  }
  
  void logFrameAsync(const std::vector<uint16_t>& channels, std::chrono::steady_clock::time_point timestamp)
  {
    // Asynchronous logging to avoid blocking the main processing loop
    if (log_file_csv_->is_open()) {
      auto timestamp_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        timestamp.time_since_epoch()).count();
      
      *log_file_csv_ << timestamp_ms;
      for (size_t i = 0; i < 8; ++i) {
        *log_file_csv_ << ",";
        if (i < channels.size()) {
          *log_file_csv_ << channels[i];
        } else {
          *log_file_csv_ << "0";
        }
      }
      *log_file_csv_ << ",0\n";  // Checksum placeholder
      
      // Flush periodically to avoid frequent I/O
      static int log_counter = 0;
      if (++log_counter % 10 == 0) {
        log_file_csv_->flush();
      }
    }
  }
  
  void publishTimerCallback()
  {
    // Publish health status
    if (health_pub_) {
      auto msg = std_msgs::msg::String();
      msg.data = health_status_;
      health_pub_->publish(msg);
    }
    
    // Publish last received channel data at configured rate
    // This ensures consistent publishing even when I-Bus data is sparse
    if (!last_channels_.empty()) {
      // Publish combined channels
      if (publish_combined_ && combined_pub_) {
        auto msg = std_msgs::msg::UInt16MultiArray();
        msg.data = last_channels_;
        combined_pub_->publish(msg);
      }
      
      // Publish per-channel normalized values
      if (publish_per_channel_) {
        for (size_t i = 0; i < last_channels_.size() && i < channel_pubs_.size(); ++i) {
          float normalized = parser_.normalizeChannel(i, last_channels_[i]);
          
          auto msg = std_msgs::msg::Float32();
          msg.data = normalized;
          channel_pubs_[i]->publish(msg);
        }
      }
    }
  }
  
  void diagnosticsTimerCallback()
  {
    if (!diagnostics_pub_) {
      return;
    }
    
    auto now = std::chrono::steady_clock::now();
    auto uptime = std::chrono::duration_cast<std::chrono::seconds>(now - start_time_).count();
    auto time_since_last_frame = std::chrono::duration_cast<std::chrono::milliseconds>(
      now - last_frame_time_).count();
    
    // Update health status based on frame timing
    if (time_since_last_frame > 1000) {  // 1 second timeout
      health_status_ = "STALE";
    } else if (time_since_last_frame > 5000) {  // 5 second timeout
      health_status_ = "DISCONNECTED";
    }
    
    auto diag_msg = diagnostic_msgs::msg::DiagnosticArray();
    diag_msg.header.stamp = this->now();
    diag_msg.header.frame_id = "ibus_bridge";
    
    auto status = diagnostic_msgs::msg::DiagnosticStatus();
    status.name = "ibus_bridge";
    status.hardware_id = port_;
    
    if (health_status_ == "OK") {
      status.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
    } else if (health_status_ == "STALE") {
      status.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
    } else {
      status.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
    }
    
    status.message = health_status_;
    
    // Add diagnostic values
    auto addValue = [&](const std::string& key, const std::string& value) {
      diagnostic_msgs::msg::KeyValue kv;
      kv.key = key;
      kv.value = value;
      status.values.push_back(kv);
    };
    
    addValue("uptime_seconds", std::to_string(uptime));
    addValue("frame_count", std::to_string(parser_.getFrameCount()));
    addValue("error_count", std::to_string(parser_.getErrorCount()));
    addValue("time_since_last_frame_ms", std::to_string(time_since_last_frame));
    addValue("publish_rate_hz", std::to_string(publish_rate_hz_));
    addValue("port", port_);
    addValue("baud_rate", std::to_string(baud_rate_));
    
    diag_msg.status.push_back(status);
    diagnostics_pub_->publish(diag_msg);
  }
  
  // Parameters
  std::string port_;
  int baud_rate_;
  int max_channels_;
  int publish_rate_hz_;
  bool publish_per_channel_;
  bool publish_combined_;
  bool immediate_publish_;
  int serial_read_frequency_hz_;
  bool enable_logging_;
  int log_rotation_files_;
  int log_rotation_size_mb_;
  
  // Serial port
  int serial_fd_ = -1;
  
  // Parser
  IbusParser parser_;
  
  // Publishers
  rclcpp::Publisher<std_msgs::msg::UInt16MultiArray>::SharedPtr combined_pub_;
  std::vector<rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr> channel_pubs_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr health_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_pub_;
  
  // Timers
  rclcpp::TimerBase::SharedPtr publish_timer_;
  rclcpp::TimerBase::SharedPtr diagnostics_timer_;
  rclcpp::TimerBase::SharedPtr read_timer_;
  rclcpp::TimerBase::SharedPtr dump_timer_;
  
  // State
  std::string health_status_;
  std::chrono::steady_clock::time_point last_frame_time_;
  std::chrono::steady_clock::time_point start_time_;
  
  // Console dump
  bool enable_console_dump_ = false;
  std::vector<uint16_t> last_channels_;
  
  // Logging
  std::unique_ptr<std::ofstream> log_file_binary_;
  std::unique_ptr<std::ofstream> log_file_csv_;
};

} // namespace ibus_bridge

int main(int argc, char* argv[])
{
  // Check for --dump parameter before initializing ROS2
  bool enable_dump = false;
  for (int i = 1; i < argc; ++i) {
    if (std::string(argv[i]) == "--dump") {
      enable_dump = true;
      // Remove --dump from argv so ROS2 doesn't see it
      for (int j = i; j < argc - 1; ++j) {
        argv[j] = argv[j + 1];
      }
      argc--;
      break;
    }
  }
  
  rclcpp::init(argc, argv);
  
  auto node = std::make_shared<ibus_bridge::IbusBridgeNode>(enable_dump);
  
  rclcpp::spin(node);
  
  rclcpp::shutdown();
  return 0;
}
