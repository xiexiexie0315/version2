// Copyright 2025 SMBU-PolarBear-Robotics-Team
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef STANDARD_ROBOT_PP_ROS2__PACKET_TYPEDEF_HPP_
#define STANDARD_ROBOT_PP_ROS2__PACKET_TYPEDEF_HPP_

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "standard_robot_pp_ros2/crc8_crc16.hpp"

namespace standard_robot_pp_ros2
{
const uint8_t SOF_RECEIVE = 0x5A;
const uint8_t SOF_SEND = 0x5A;

// Receive
const uint8_t ID_DEBUG = 0x01;
const uint8_t ID_AUTO_AIM = 0x02;
const uint8_t ID_ROBOT_STATE_INFO = 0x03;
const uint8_t ID_EVENT_DATA = 0x04;
const uint8_t ID_PID_DEBUG = 0x05;
const uint8_t ID_ALL_ROBOT_HP = 0x06;
const uint8_t ID_GAME_STATUS = 0x07;
const uint8_t ID_ROBOT_MOTION = 0x08;
const uint8_t ID_GROUND_ROBOT_POSITION = 0x09;
const uint8_t ID_RFID_STATUS = 0x0A;
const uint8_t ID_ROBOT_STATUS = 0x0B;
const uint8_t ID_JOINT_STATE = 0x0C;
const uint8_t ID_BUFF = 0x0F;
const uint8_t ID_POSTURE_STATE = 0x0E;
// Send
const uint8_t ID_NAVIGATION_CMD = 0x01;
const uint8_t ID_AUTO_AIM_CMD = 0x02;
const uint8_t ID_POSTURE_CMD = 0x03;

const uint8_t DEBUG_PACKAGE_NUM = 10;
const uint8_t DEBUG_PACKAGE_NAME_LEN = 10;

// Collects raw USB bytes across reads; SOF bytes inside a frame are payload.
class FrameReader
{
public:
  bool push(uint8_t byte)
  {
    if (frame_.empty() && byte != SOF_RECEIVE) {
      return false;
    }
    frame_.push_back(byte);
    if (frame_.size() == 4) {
      if (frame_[1] < 4 || !crc8::verify_CRC8_check_sum(frame_.data(), 4)) {
        frame_.erase(frame_.begin(), std::find(frame_.begin() + 1, frame_.end(), SOF_RECEIVE));
        return false;
      }
    }
    return frame_.size() >= 4 && frame_.size() == static_cast<std::size_t>(frame_[1]) + 6;
  }

  void reset() { frame_.clear(); }

  const std::vector<uint8_t> & frame() const { return frame_; }

private:
  std::vector<uint8_t> frame_;
};

struct HeaderFrame
{
  uint8_t sof;  // 数据帧起始字节，固定值为 0x5A
  uint8_t len;  // 数据段长度
  uint8_t id;   // 数据段id
  uint8_t crc;  // 数据帧头的 CRC8 校验
} __attribute__((packed));

/********************************************************/
/* Receive data                                         */
/********************************************************/

// 串口调试数据包
struct ReceiveDebugData
{
  HeaderFrame frame_header;
  uint32_t time_stamp;
  struct
  {
    uint8_t name[DEBUG_PACKAGE_NAME_LEN];
    uint8_t type;
    float data;
  } __attribute__((packed)) packages[DEBUG_PACKAGE_NUM];

  uint16_t checksum;
} __attribute__((packed));

// 自瞄上传：四元数、角度/角速度和弹速，不含工作模式与累计发弹数。
struct ReceiveAutoAimData
{
  HeaderFrame frame_header;
  uint32_t timestamp_ms;  // 主控云台反馈快照的本地毫秒时间。
  struct
  {
    float q[4];  // wxyz
    float yaw;   // 对地连续 yaw，rad。
    float yaw_vel;
    float pitch;  // 对地 pitch，rad。
    float pitch_vel;
    float bullet_speed;  // 裁判系统最近一次实测弹速，m/s。
  } __attribute__((packed)) data;
  uint16_t crc;
} __attribute__((packed));

// 机器人信息数据包
struct ReceiveRobotInfoData
{
  HeaderFrame frame_header;
  uint32_t time_stamp;

  struct
  {
    /// @brief 机器人部位类型 2 bytes
    struct
    {
      uint16_t chassis : 3;
      uint16_t gimbal : 3;
      uint16_t shoot : 3;
      uint16_t arm : 3;
      uint16_t custom_controller : 3;
      uint16_t reserve : 1;
    } __attribute__((packed)) type;

    /// @brief 机器人部位状态 1 byte
    /// @note 0: 错误，1: 正常
    struct
    {
      uint8_t chassis : 1;
      uint8_t gimbal : 1;
      uint8_t shoot : 1;
      uint8_t arm : 1;
      uint8_t custom_controller : 1;
      uint8_t reserve : 3;
    } __attribute__((packed)) state;
  } __attribute__((packed)) data;

  uint16_t crc;
} __attribute__((packed));

// 场地信息：裁判 0x0101 两段原始位图。
struct ReceiveEventData
{
  HeaderFrame frame_header;
  uint32_t timestamp_ms;
  struct
  {
    uint32_t event_data;
    uint32_t event_data_2;
  } __attribute__((packed)) data;
  uint16_t crc;
} __attribute__((packed));

// PID调参数据包
struct ReceivePidDebugData
{
  HeaderFrame frame_header;
  uint32_t time_stamp;
  struct
  {
    float fdb;
    float ref;
    float pid_out;
  } __attribute__((packed)) data;

  uint16_t crc;
} __attribute__((packed));

// 双方血量：有效位为 0 表示缺失，为 1 的零血量才表示裁判报出零值。
struct ReceiveAllRobotHpData
{
  HeaderFrame frame_header;
  uint32_t timestamp_ms;
  struct
  {
    uint16_t hp_valid_mask;
    uint16_t red_1_hp;
    uint16_t red_3_hp;
    uint16_t red_4_hp;
    uint16_t red_7_hp;
    uint16_t blue_1_hp;
    uint16_t blue_3_hp;
    uint16_t blue_4_hp;
    uint16_t blue_7_hp;
    uint16_t red_base_hp;
    uint16_t blue_base_hp;
    uint16_t outpost_r_hp;
    uint16_t outpost_b_hp;
  } __attribute__((packed)) data;
  uint16_t crc;
} __attribute__((packed));

// 比赛进度与当前阶段剩余秒数。
struct ReceiveGameStatusData
{
  HeaderFrame frame_header;
  uint32_t timestamp_ms;
  struct
  {
    uint8_t game_progress;
    uint16_t stage_remain_time_s;
  } __attribute__((packed)) data;
  uint16_t crc;
} __attribute__((packed));

// 机器人运动数据包
struct ReceiveRobotMotionData
{
  HeaderFrame frame_header;
  uint32_t time_stamp;

  struct
  {
    struct
    {
      float vx;
      float vy;
      float wz;
    } __attribute__((packed)) speed_vector;
  } __attribute__((packed)) data;
  uint16_t crc;
} __attribute__((packed));

// 地面机器人位置数据包
struct ReceiveGroundRobotPosition
{
  HeaderFrame frame_header;
  uint32_t time_stamp;
  struct
  {
    float hero_x;
    float hero_y;

    float engineer_x;
    float engineer_y;

    float standard_3_x;
    float standard_3_y;

    float standard_4_x;
    float standard_4_y;

    float reserved1;
    float reserved2;
  } __attribute__((packed)) data;
  uint16_t crc;
} __attribute__((packed));

// RFID 状态：裁判 0x0209 两段原始位图。
struct ReceiveRfidStatus
{
  HeaderFrame frame_header;
  uint32_t timestamp_ms;
  struct
  {
    uint32_t status;
    uint16_t status_2;
  } __attribute__((packed)) data;
  uint16_t crc;
} __attribute__((packed));

// 机器人状态数据包
struct ReceiveRobotStatus
{
  HeaderFrame frame_header;

  uint32_t time_stamp;

  struct
  {
    uint8_t robot_id;
    uint8_t robot_level;
    uint16_t current_up;
    uint16_t maximum_hp;
    uint16_t shooter_barrel_cooling_value;
    uint16_t shooter_barrel_heat_limit;

    uint16_t shooter_17mm_1_barrel_heat;

    float robot_pos_x;
    float robot_pos_y;
    float robot_pos_angle;

    uint8_t armor_id : 4;
    uint8_t hp_deduction_reason : 4;

    uint16_t projectile_allowance_17mm;
    uint16_t remaining_gold_coin;
  } __attribute__((packed)) data;
  uint16_t crc;
} __attribute__((packed));

// 关节数据包：pitch/yaw 沿用原关节角定义，big_yaw 为 chassis -> upper_platform。
struct ReceiveJointState
{
  HeaderFrame frame_header;
  uint32_t time_stamp;

  struct
  {
    float pitch;
    float yaw;
    float big_yaw;
  } __attribute__((packed)) data;

  uint16_t crc;
} __attribute__((packed));

// 姿态执行数据包，与 PostureState 的 tid/state/error_code 对应。
struct ReceivePostureState
{
  HeaderFrame frame_header;
  uint32_t time_stamp;
  struct
  {
    uint8_t tid;
    uint8_t state;
    uint8_t error_code;
  } __attribute__((packed)) data;
  uint16_t crc;
} __attribute__((packed));

// 本车增益：冷却值为每秒增加的冷却量，不是倍率。
struct ReceiveBuff
{
  HeaderFrame frame_header;
  uint32_t timestamp_ms;
  struct
  {
    uint8_t recovery_percent;
    uint16_t cooling_value;
    uint8_t defence_percent;
    uint8_t vulnerability_percent;
    uint16_t attack_percent;
  } __attribute__((packed)) data;
  uint16_t crc;
} __attribute__((packed));
/********************************************************/
/* Send data                                            */
/********************************************************/

// 导航命令：不包含大 yaw 或机构姿态。
struct SendNavigationCmdData
{
  HeaderFrame frame_header;
  uint32_t time_stamp;
  struct
  {
    float vx;
    float vy;
    float wz;
  } __attribute__((packed)) data;
  uint16_t checksum;
} __attribute__((packed));

// 自瞄命令：业务字段与 SP VisionToGimbal 一致。
struct SendAutoAimCmdData
{
  HeaderFrame frame_header;
  uint32_t time_stamp;
  struct
  {
    uint8_t mode;  // 0: 巡检请求, 1: 跟踪不开火, 2: 跟踪且开火
    float yaw;
    float yaw_vel;
    float yaw_acc;
    float pitch;
    float pitch_vel;
    float pitch_acc;
  } __attribute__((packed)) data;
  uint16_t checksum;
} __attribute__((packed));

struct SendPostureCmdData
{
  HeaderFrame frame_header;
  uint32_t time_stamp;
  struct
  {
    uint8_t tid;
    uint8_t command;  // NORMAL=0, TUNNEL=1
  } __attribute__((packed)) data;
  uint16_t checksum;
} __attribute__((packed));

static_assert(sizeof(ReceiveEventData) == 18, "Event wire size must be 18");
static_assert(sizeof(ReceiveAllRobotHpData) == 36, "HP wire size must be 36");
static_assert(sizeof(ReceiveGameStatusData) == 13, "Game wire size must be 13");
static_assert(sizeof(ReceiveRfidStatus) == 16, "RFID wire size must be 16");
static_assert(sizeof(ReceiveBuff) == 17, "Buff wire size must be 17");
static_assert(sizeof(SendNavigationCmdData) == 22, "Navigation wire size must be 22");
static_assert(sizeof(SendAutoAimCmdData) == 35, "AutoAim command wire size must be 35");
static_assert(sizeof(SendPostureCmdData) == 12, "Posture command wire size must be 12");
static_assert(sizeof(ReceiveAutoAimData) == 46, "AutoAim wire size must be 46");
static_assert(offsetof(ReceiveAutoAimData, timestamp_ms) == 4, "AutoAim timestamp offset");
static_assert(offsetof(ReceiveAutoAimData, data.q) == 8, "AutoAim wxyz offset");
static_assert(offsetof(ReceiveAutoAimData, data.yaw) == 24, "AutoAim yaw offset");
static_assert(offsetof(ReceiveAutoAimData, data.yaw_vel) == 28, "AutoAim yaw velocity offset");
static_assert(offsetof(ReceiveAutoAimData, data.pitch) == 32, "AutoAim pitch offset");
static_assert(offsetof(ReceiveAutoAimData, data.pitch_vel) == 36, "AutoAim pitch velocity offset");
static_assert(offsetof(ReceiveAutoAimData, data.bullet_speed) == 40, "AutoAim bullet speed offset");
static_assert(offsetof(ReceiveAutoAimData, crc) == 44, "AutoAim feedback CRC16 offset");
static_assert(offsetof(SendAutoAimCmdData, time_stamp) == 4, "AutoAim command timestamp offset");
static_assert(offsetof(SendAutoAimCmdData, data.mode) == 8, "AutoAim command mode offset");
static_assert(offsetof(SendAutoAimCmdData, data.yaw) == 9, "AutoAim command yaw offset");
static_assert(
  offsetof(SendAutoAimCmdData, data.yaw_vel) == 13, "AutoAim command yaw velocity offset");
static_assert(
  offsetof(SendAutoAimCmdData, data.yaw_acc) == 17, "AutoAim command yaw acceleration offset");
static_assert(offsetof(SendAutoAimCmdData, data.pitch) == 21, "AutoAim command pitch offset");
static_assert(
  offsetof(SendAutoAimCmdData, data.pitch_vel) == 25, "AutoAim command pitch velocity offset");
static_assert(
  offsetof(SendAutoAimCmdData, data.pitch_acc) == 29, "AutoAim command pitch acceleration offset");
static_assert(offsetof(SendAutoAimCmdData, checksum) == 33, "AutoAim command CRC16 offset");
static_assert(sizeof(ReceiveRobotInfoData) == 13, "RobotInfo wire size must be 13");
static_assert(sizeof(ReceiveRobotMotionData) == 22, "RobotMotion wire size must be 22");
static_assert(sizeof(ReceiveJointState) == 22, "Joint wire size must be 22");
static_assert(sizeof(ReceivePostureState) == 13, "Posture state wire size must be 13");

/********************************************************/
/* template                                             */
/********************************************************/

template <typename T>
inline T fromVector(const std::vector<uint8_t> & data)
{
  T packet;
  std::copy(data.begin(), data.end(), reinterpret_cast<uint8_t *>(&packet));
  return packet;
}

template <typename T>
inline std::vector<uint8_t> toVector(const T & data)
{
  std::vector<uint8_t> packet(sizeof(T));
  std::copy(
    reinterpret_cast<const uint8_t *>(&data), reinterpret_cast<const uint8_t *>(&data) + sizeof(T),
    packet.begin());
  return packet;
}
}  // namespace standard_robot_pp_ros2

#endif  // STANDARD_ROBOT_PP_ROS2__PACKET_TYPEDEF_HPP_
