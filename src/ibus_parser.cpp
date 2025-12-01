#include "ibus_bridge/ibus_parser.hpp"
#include <algorithm>
#include <cstring>

namespace ibus_bridge
{

IbusParser::IbusParser()
  : frame_count_(0)
  , error_count_(0)
{
  // Initialize channel configurations with defaults
  channel_configs_.resize(MAX_CHANNELS);
  
  // Set default configurations based on PRD
  // Channels 1, 2, 4, 7, 8: centered (-1 to +1)
  // Channels 3, 5, 6: one-sided (0 to 1)
  for (size_t i = 0; i < MAX_CHANNELS; ++i) {
    channel_configs_[i].min_value = 1000;
    channel_configs_[i].max_value = 2000;
    channel_configs_[i].center_value = 1500;
    
    // Channels 3, 5, 6 are one-sided (throttle and switches)
    if (i == 2 || i == 4 || i == 5) {  // 0-indexed: ch3, ch5, ch6
      channel_configs_[i].zero_center = false;
    } else {
      channel_configs_[i].zero_center = true;
    }
  }
}

std::vector<IbusFrame> IbusParser::parseData(const std::vector<uint8_t>& data)
{
  std::vector<IbusFrame> frames;
  
  // Add new data to buffer
  buffer_.insert(buffer_.end(), data.begin(), data.end());
  
  // Process complete frames
  while (buffer_.size() >= IBUS_FRAME_LENGTH) {
    // Look for frame header
    auto header_pos = std::find(buffer_.begin(), buffer_.end(), IBUS_HEADER);
    
    if (header_pos == buffer_.end()) {
      // No header found, clear buffer
      buffer_.clear();
      break;
    }
    
    // Remove data before header
    buffer_.erase(buffer_.begin(), header_pos);
    
    if (buffer_.size() < IBUS_FRAME_LENGTH) {
      // Not enough data for complete frame
      break;
    }
    
    // Extract potential frame
    std::vector<uint8_t> frame(buffer_.begin(), buffer_.begin() + IBUS_FRAME_LENGTH);
    
    if (validateFrame(frame)) {
      // Valid frame found
      IbusFrame ibus_frame = extractFrame(frame);
      frames.push_back(ibus_frame);
      frame_count_++;
      
      // Remove processed frame from buffer
      buffer_.erase(buffer_.begin(), buffer_.begin() + IBUS_FRAME_LENGTH);
    } else {
      // Invalid frame, remove header and try again
      buffer_.erase(buffer_.begin());
      error_count_++;
    }
  }
  
  // Keep only last partial frame in buffer (max IBUS_FRAME_LENGTH-1 bytes)
  // This prevents buffer from growing indefinitely
  if (buffer_.size() > IBUS_FRAME_LENGTH - 1) {
    buffer_.erase(buffer_.begin(), buffer_.end() - (IBUS_FRAME_LENGTH - 1));
  }
  
  return frames;
}

bool IbusParser::validateFrame(const std::vector<uint8_t>& frame) const
{
  if (frame.size() != IBUS_FRAME_LENGTH) {
    return false;
  }
  
  // Check header
  if (frame[0] != IBUS_HEADER || frame[1] != IBUS_CMD) {
    return false;
  }
  
  // Check checksum
  uint8_t calculated_checksum = calculateChecksum(frame);
  if (calculated_checksum != frame[IBUS_FRAME_LENGTH - 1]) {
    return false;
  }
  
  return true;
}

uint8_t IbusParser::calculateChecksum(const std::vector<uint8_t>& frame) const
{
  uint16_t checksum = 0xFFFF;
  
  // Calculate checksum for bytes 0 to 29 (excluding the checksum bytes)
  for (size_t i = 0; i < IBUS_FRAME_LENGTH - 2; ++i) {
    checksum -= frame[i];
  }
  
  return static_cast<uint8_t>(checksum & 0xFF);
}

IbusFrame IbusParser::extractFrame(const std::vector<uint8_t>& frame) const
{
  IbusFrame ibus_frame;
  ibus_frame.timestamp = std::chrono::steady_clock::now();
  ibus_frame.valid = true;
  ibus_frame.checksum = frame[IBUS_FRAME_LENGTH - 1];
  
  // Extract channel data (14 channels, 2 bytes each, starting at byte 2)
  ibus_frame.channels.reserve(MAX_CHANNELS);
  
  for (size_t i = 0; i < MAX_CHANNELS && (2 + i * 2 + 1) < IBUS_FRAME_LENGTH - 2; ++i) {
    uint16_t channel_value = frame[2 + i * 2] | (frame[2 + i * 2 + 1] << 8);
    ibus_frame.channels.push_back(channel_value);
  }
  
  return ibus_frame;
}

float IbusParser::normalizeChannel(uint8_t channel, uint16_t raw_value) const
{
  if (channel >= MAX_CHANNELS) {
    return 0.0f;
  }
  
  const ChannelConfig& config = channel_configs_[channel];
  
  // Clamp value to valid range
  uint16_t clamped_value = std::max(config.min_value, std::min(config.max_value, raw_value));
  
  if (config.zero_center) {
    // Centered channels: -1.0 to +1.0
    float normalized = (static_cast<float>(clamped_value) - config.center_value) / 
                      (config.max_value - config.center_value);
    return std::max(-1.0f, std::min(1.0f, normalized));
  } else {
    // One-sided channels: 0.0 to 1.0
    float normalized = (static_cast<float>(clamped_value) - config.min_value) / 
                      (config.max_value - config.min_value);
    return std::max(0.0f, std::min(1.0f, normalized));
  }
}

void IbusParser::setChannelConfig(uint8_t channel, const ChannelConfig& config)
{
  if (channel < MAX_CHANNELS) {
    channel_configs_[channel] = config;
  }
}

ChannelConfig IbusParser::getChannelConfig(uint8_t channel) const
{
  if (channel < MAX_CHANNELS) {
    return channel_configs_[channel];
  }
  return ChannelConfig();
}

void IbusParser::resetStatistics()
{
  frame_count_ = 0;
  error_count_ = 0;
}

} // namespace ibus_bridge

