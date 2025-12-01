#ifndef IBUS_BRIDGE_IBUS_PARSER_HPP
#define IBUS_BRIDGE_IBUS_PARSER_HPP

#include <vector>
#include <cstdint>
#include <chrono>
#include <string>

namespace ibus_bridge
{

struct IbusFrame
{
  std::vector<uint16_t> channels;
  std::chrono::steady_clock::time_point timestamp;
  bool valid;
  uint8_t checksum;
  
  IbusFrame() : valid(false), checksum(0) {}
};

struct ChannelConfig
{
  uint16_t min_value;
  uint16_t max_value;
  uint16_t center_value;
  bool zero_center;
  
  ChannelConfig() : min_value(1000), max_value(2000), center_value(1500), zero_center(true) {}
};

class IbusParser
{
public:
  static constexpr uint8_t IBUS_FRAME_LENGTH = 32;
  static constexpr uint8_t IBUS_HEADER = 0x20;
  static constexpr uint8_t IBUS_CMD = 0x40;
  static constexpr uint8_t MAX_CHANNELS = 8;
  
  IbusParser();
  ~IbusParser() = default;
  
  // Parse incoming data and extract frames
  std::vector<IbusFrame> parseData(const std::vector<uint8_t>& data);
  
  // Normalize channel value based on configuration
  float normalizeChannel(uint8_t channel, uint16_t raw_value) const;
  
  // Configuration
  void setChannelConfig(uint8_t channel, const ChannelConfig& config);
  ChannelConfig getChannelConfig(uint8_t channel) const;
  
  // Statistics
  uint32_t getFrameCount() const { return frame_count_; }
  uint32_t getErrorCount() const { return error_count_; }
  void resetStatistics();
  
private:
  // Frame parsing
  bool validateFrame(const std::vector<uint8_t>& frame) const;
  uint8_t calculateChecksum(const std::vector<uint8_t>& frame) const;
  IbusFrame extractFrame(const std::vector<uint8_t>& frame) const;
  
  // Buffer management
  std::vector<uint8_t> buffer_;
  std::vector<ChannelConfig> channel_configs_;
  
  // Statistics
  uint32_t frame_count_;
  uint32_t error_count_;
};

} // namespace ibus_bridge

#endif // IBUS_BRIDGE_IBUS_PARSER_HPP

