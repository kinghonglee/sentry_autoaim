// Copyright (C) 2024
// Licensed under the Apache-2.0 License.

#ifndef RM_UNIFIED_SERIAL__PACKET_HPP_
#define RM_UNIFIED_SERIAL__PACKET_HPP_

#include <algorithm>
#include <cstdint>
#include <vector>

namespace rm_unified_serial
{

struct ReceivePacket
{
  uint8_t header;           // 0x5A
  uint8_t detect_color;     // 0-red 1-blue
  uint8_t task_mode;        // 0-auto 1-aim 2-buff
  uint8_t reset_tracker;
  uint8_t is_play;
  uint16_t HP;
  float roll;               // 云台 roll
  float pitch;              // 云台 pitch
  float yaw;                // 云台 yaw
  uint16_t game_time;       // 比赛时间 [0, 450] 秒
  uint32_t timestamp;       // 板载时间 (ms)
  uint16_t checksum;
} __attribute__((packed));


struct SendPacket
{
  uint8_t header = 0xA5;
  uint8_t tracking;
  float target_pitch;       // 解算后目标俯仰角 (rad)
  float target_yaw;         // 解算后目标偏航角 (rad)
  uint8_t fire_flag;       // 开火标志 (0-不开火, 1-开火)
  float nav_linear_x;       // 导航线速度 x
  float nav_linear_y;       // 导航线速度 y
  float nav_angular_z;      // 导航角速度 z
  uint16_t checksum;
} __attribute__((packed));

inline ReceivePacket fromVector(const std::vector<uint8_t> & data)
{
  ReceivePacket packet;
  std::copy(data.begin(), data.end(), reinterpret_cast<uint8_t *>(&packet));
  return packet;
}

inline std::vector<uint8_t> toVector(const SendPacket & data)
{
  std::vector<uint8_t> packet(sizeof(SendPacket));
  std::copy(
    reinterpret_cast<const uint8_t *>(&data),
    reinterpret_cast<const uint8_t *>(&data) + sizeof(SendPacket), packet.begin());
  return packet;
}

}  // namespace rm_unified_serial

#endif  // RM_UNIFIED_SERIAL__PACKET_HPP_
