#ifndef IO__GIMBAL_HPP
#define IO__GIMBAL_HPP

#include <Eigen/Geometry>
#include <atomic>
#include <chrono>
#include <deque>
#include <mutex>
#include <shared_mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "serial/serial.h"
#include "tools/thread_safe_queue.hpp"

namespace io
{

enum class GimbalMode
{
  IDLE,        // 空闲
  AUTO_AIM,    // 自瞄
  SMALL_BUFF,  // 小符
  BIG_BUFF     // 大符
};

struct GimbalState
{
  float yaw;
  float yaw_vel;
  float pitch;
  float pitch_vel;
  float bullet_speed;
  uint16_t bullet_count;

  // 【新增】AUTO入口基准反馈（用于Yaw相对角计算）
  bool auto_entry_yaw_valid;
  uint16_t auto_entry_yaw_sequence;
  float auto_entry_yaw_world_rad;  // 世界坐标，单位rad
};

class Gimbal
{
public:
  Gimbal(const std::string & config_path);

  ~Gimbal();

  GimbalMode mode() const;
  GimbalState state() const;
  std::string str(GimbalMode mode) const;
  Eigen::Quaterniond q(std::chrono::steady_clock::time_point t);

  // 【新增】获取Yaw命令语义，用于在发送前判断是否使用相对角
  bool should_use_yaw_auto_entry_relative() const {
    return yaw_command_semantics_ == AUTO_ENTRY_RELATIVE;
  }

  // 发送控制指令（旧协议，GIMBAL 0x20，LEN=25，字节布局完全不变）
  void send(
    bool control, bool fire, float yaw, float yaw_vel, float yaw_acc, float pitch, float pitch_vel,
    float pitch_acc);

  // 发送MPC V1数据（新协议，GIMBAL_MPC_V1 0x21，与旧协议完全独立、互不影响）。
  // 若配置未启用该协议（standard91.yaml默认场景），本函数内部直接返回，不发送任何数据。
  // yaw_is_auto_entry_relative：由调用端根据同一GimbalState快照确定，
  //   true=yaw为相对AUTO入口基准的增量；false=yaw为legacy绝对角
  void send_mpc_v1(
    bool control, bool fire, float yaw, float pitch, float yaw_vel, float pitch_vel,
    float yaw_acc, float pitch_acc, bool yaw_is_auto_entry_relative);

private:
  // ==========================================
  // 协议常量 (移入类内部以避免与 CBoard 冲突)
  // ==========================================
  static constexpr uint8_t HEAD_BYTE = 0xFF;
  static constexpr uint8_t ID_GIMBAL = 0x20;
  static constexpr uint8_t ID_GIMBAL_MPC_V1 = 0x21;

  // 【新增】AUTO入口Yaw基准反馈包ID（电控正式0x71）
  static constexpr uint8_t ID_GIMBAL_AUTO_ENTRY_YAW_V1 = 0x71;

  // AUTO入口Yaw基准反馈包DATA区布局（8字节固定）
  static constexpr uint8_t AUTO_ENTRY_YAW_V1_LEN = 8;
  static constexpr uint8_t AUTO_ENTRY_YAW_V1_OFF_VERSION = 0;      // 1字节
  static constexpr uint8_t AUTO_ENTRY_YAW_V1_OFF_FLAGS = 1;        // 1字节
  static constexpr uint8_t AUTO_ENTRY_YAW_V1_OFF_SEQUENCE = 2;     // 2字节
  static constexpr uint8_t AUTO_ENTRY_YAW_V1_OFF_WORLD_RAD = 4;    // 4字节 float32 rad
  static constexpr uint8_t AUTO_ENTRY_YAW_V1_FLAG_VALID = 0x01;
  static constexpr uint8_t AUTO_ENTRY_YAW_V1_VERSION = 1;

  // 静态校验
  static_assert(sizeof(float) == 4, "AUTO_ENTRY_YAW_V1 requires 32-bit IEEE-754 float");
  static_assert(AUTO_ENTRY_YAW_V1_LEN == 8, "AUTO_ENTRY_YAW_V1 DATA length must be 8 bytes");
  static_assert(
    AUTO_ENTRY_YAW_V1_OFF_WORLD_RAD + 4 == AUTO_ENTRY_YAW_V1_LEN,
    "AUTO_ENTRY_YAW_V1 field layout must exactly fill DATA[8]");

  // MPC V1 DATA区长度与各字段显式偏移量，须与电控端 transmission_task.h 完全一致
  static constexpr uint8_t MPC_V1_LEN = 28;
  static constexpr uint8_t MPC_V1_OFF_VERSION = 0;
  static constexpr uint8_t MPC_V1_OFF_FLAGS = 1;
  static constexpr uint8_t MPC_V1_OFF_SEQUENCE = 2;
  static constexpr uint8_t MPC_V1_OFF_YAW = 4;
  static constexpr uint8_t MPC_V1_OFF_PITCH = 8;
  static constexpr uint8_t MPC_V1_OFF_YAW_VEL = 12;
  static constexpr uint8_t MPC_V1_OFF_PITCH_VEL = 16;
  static constexpr uint8_t MPC_V1_OFF_YAW_ACC = 20;
  static constexpr uint8_t MPC_V1_OFF_PITCH_ACC = 24;
  static constexpr uint8_t MPC_V1_FLAG_CONTROL = 0x01;
  static constexpr uint8_t MPC_V1_FLAG_FIRE = 0x02;
  static constexpr uint8_t MPC_V1_FLAG_YAW_AUTO_ENTRY_RELATIVE = 0x04;  // 【新增】
  static constexpr uint8_t MPC_V1_VERSION = 1;

  // 字段布局静态校验：与电控端 transmission_task.h 的 _Static_assert 成对存在，
  // 任一方修改DATA区布局或float表示时，双方编译都会立即报错。
  static_assert(sizeof(float) == 4, "MPC V1 protocol requires 32-bit IEEE-754 float");
  static_assert(MPC_V1_LEN == 28, "MPC V1 DATA length must be 28 bytes");
  static_assert(
    MPC_V1_OFF_PITCH_ACC + 4 == MPC_V1_LEN, "MPC V1 field layout must exactly fill DATA[28]");

  bool use_mpc_v1_protocol_ = false;  // 由配置文件决定，缺省时保持legacy行为（不发送新协议）
  uint16_t mpc_v1_sequence_ = 0;      // 新协议帧序号，每次发送自增

  // 【新增】Yaw命令语义配置（决定是否使用相对于AUTO入口基准的相对角）
  enum YawCommandSemantics {
    LEGACY = 0,                    // 使用旧协议（plan绝对角）
    AUTO_ENTRY_RELATIVE = 1        // 使用相对于AUTO入口基准的相对角
  };
  YawCommandSemantics yaw_command_semantics_ = LEGACY;  // 默认legacy

  serial::Serial serial_;
  // Reads and writes may run together; reopening requires exclusive ownership.
  std::shared_mutex serial_mutex_;
  std::atomic<bool> reconnect_requested_{false};
  std::atomic<bool> posture_ready_{false};
  std::chrono::steady_clock::time_point next_reconnect_attempt_{};

  std::thread thread_;
  std::atomic<bool> quit_ = false;
  mutable std::mutex mutex_;

  GimbalMode mode_ = GimbalMode::IDLE;
  GimbalState state_;
  
  // 非破坏式四元数历史环缓（用于准确 SLERP 插值，避免队列抽空退回 Identity）
  mutable std::mutex q_mutex_;
  std::deque<std::pair<Eigen::Quaterniond, std::chrono::steady_clock::time_point>> q_history_;
  static constexpr size_t kMaxQHistory = 500;

  // ==========================================
  // 接收状态机相关
  // ==========================================
  enum RxState {
    WAIT_HEAD,
    WAIT_D_ADDR,
    WAIT_ID,
    WAIT_LEN,
    WAIT_DATA,
    WAIT_SUM_CHECK,
    WAIT_ADD_CHECK
  };

  void read_thread();    // 接收线程函数
  void reconnect();      // 重连逻辑
  void process_packet(uint8_t id, const std::vector<uint8_t>& data); // 解包处理
};

}  // namespace io

#endif  // IO__GIMBAL_HPP
