#include "gimbal.hpp"

#include "tools/logger.hpp"
#include "tools/math_tools.hpp"
#include "tools/yaml.hpp"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <vector>

namespace io
{
Gimbal::Gimbal(const std::string & config_path)
{
  auto yaml = tools::load(config_path);
  auto com_port = tools::read<std::string>(yaml, "com_port");

  // 新协议开关：配置项缺失时默认保持legacy行为（不发送MPC V1协议）
  if (yaml["use_mpc_v1_protocol"]) {
    use_mpc_v1_protocol_ = yaml["use_mpc_v1_protocol"].as<bool>();
  }

  // 【新增】Yaw命令语义配置
  if (yaml["yaw_command_semantics"]) {
    std::string semantics_str = yaml["yaw_command_semantics"].as<std::string>();
    if (semantics_str == "auto_entry_relative") {
      yaw_command_semantics_ = AUTO_ENTRY_RELATIVE;
    } else {
      yaw_command_semantics_ = LEGACY;
    }
  }

  try {
    serial_.setPort(com_port);
    serial_.setBaudrate(115200); 
    // Keep reads bounded and avoid blocking the planning thread during backpressure.
    serial::Timeout to(serial::Timeout::max(), 100, 0, 10, 0);
    serial_.setTimeout(to);
    serial_.open();
    serial_.setDTR(true);
    serial_.setRTS(true);
  } catch (const std::exception & e) {
    reconnect_requested_ = true;
    tools::logger()->warn("[Gimbal] Serial unavailable; will retry: {}", e.what());
  }

  // 初始化状态
  state_ = {0, 0, 0, 0, 25.0, 0, false, 0, 0.0f};

  // Initialize the logger before starting another thread.
  tools::logger()->info("[Gimbal] Starting serial read/reconnect thread.");
  thread_ = std::thread(&Gimbal::read_thread, this);
}

Gimbal::~Gimbal()
{
  quit_ = true;
  if (thread_.joinable()) thread_.join();
  std::unique_lock<std::shared_mutex> serial_lock(serial_mutex_);
  try {
    if (serial_.isOpen()) serial_.close();
  } catch (const std::exception & e) {
    tools::logger()->warn("[Gimbal] Failed to close serial: {}", e.what());
  }
}

GimbalMode Gimbal::mode() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return mode_;
}

GimbalState Gimbal::state() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return state_;
}

std::string Gimbal::str(GimbalMode mode) const
{
  switch (mode) {
    case GimbalMode::IDLE: return "IDLE";
    case GimbalMode::AUTO_AIM: return "AUTO_AIM";
    case GimbalMode::SMALL_BUFF: return "SMALL_BUFF";
    case GimbalMode::BIG_BUFF: return "BIG_BUFF";
    default: return "INVALID";
  }
}

Eigen::Quaterniond Gimbal::q(std::chrono::steady_clock::time_point t)
{
  std::lock_guard<std::mutex> qlock(q_mutex_);
  if (q_history_.empty()) return Eigen::Quaterniond::Identity();
  if (t <= q_history_.front().second) return q_history_.front().first;
  if (t >= q_history_.back().second) return q_history_.back().first;

  auto it = std::lower_bound(
    q_history_.begin(), q_history_.end(), t,
    [](const auto & item, const std::chrono::steady_clock::time_point & tp) {
      return item.second < tp;
    });
  if (it == q_history_.begin()) return it->first;

  const auto & [q_b, t_b] = *it;
  const auto & [q_a, t_a] = *std::prev(it);
  // tools::delta_time(a, b) = a - b
  const double t_ab = tools::delta_time(t_b, t_a);
  if (t_ab <= 1e-6) return q_b;
  const double k = std::clamp(tools::delta_time(t, t_a) / t_ab, 0.0, 1.0);
  return q_a.slerp(k, q_b).normalized();
}

void Gimbal::send(
  bool control, bool fire, float yaw, float yaw_vel, float yaw_acc, float pitch, float pitch_vel,
  float pitch_acc)
{
  // mpc_v1模式下跳过旧协议，避免同时高频发送两种包
  if (use_mpc_v1_protocol_) return;
  if (reconnect_requested_ || !posture_ready_) return;

  // [限流保护]
  static auto last_send_time = std::chrono::steady_clock::now();
  auto now = std::chrono::steady_clock::now();
  if (std::chrono::duration_cast<std::chrono::milliseconds>(now - last_send_time).count() < 10) {
      return; 
  }
  last_send_time = now;

  // Own this connection before building the frame; never carry it across reopen.
  std::shared_lock<std::shared_mutex> serial_lock(serial_mutex_, std::try_to_lock);
  if (!serial_lock.owns_lock() || reconnect_requested_ || !posture_ready_ || !serial_.isOpen()) return;

  std::vector<uint8_t> frame_gimbal;
  frame_gimbal.reserve(32);

  // ==========================================
  // 1. 协议头与地址
  // ==========================================
  frame_gimbal.push_back(HEAD_BYTE);     
  
  // 【地址确认】0x02 (Sentry Up)
  frame_gimbal.push_back(0x02); 
  
  frame_gimbal.push_back(0x20); // ID: Gimbal     
  frame_gimbal.push_back(25);   // Len

  // ==========================================
  // 2. 数据准备
  // ==========================================
  // Mode: 固定为 1
  uint8_t ctrl_mode = 1; 
  
  // 角度 * 1000 (int32)
  int32_t yaw_int   = static_cast<int32_t>(yaw * 180.0 / M_PI * 1000);
  int32_t pitch_int = static_cast<int32_t>(pitch * 180.0 / M_PI * 1000);
  
  // 【修改】Roll 轴借用来做开火信号，数值改为 1000
  int32_t roll_fire_val = fire ? 1000 : 0;

  // 【新增】自瞄状态标志位 (借用 Yaw Speed 位置)
  // 如果 control 为 true (有目标/接管)，发 1000；否则发 0
  int32_t auto_aim_flag = control ? 1000 : 0;

  // ==========================================
  // 3. 辅助函数
  // ==========================================
  auto push_int32 = [](std::vector<uint8_t>& frame, int32_t val) {
      frame.push_back(val & 0xFF);
      frame.push_back((val >> 8) & 0xFF);
      frame.push_back((val >> 16) & 0xFF);
      frame.push_back((val >> 24) & 0xFF);
  };

  // ==========================================
  // 4. 组包发送
  // ==========================================
  // 结构：[Mode, Yaw, Pitch, Roll/Fire, YawSpd/AutoAim, PitchSpd, RollSpd]
  
  frame_gimbal.push_back(ctrl_mode); 
  push_int32(frame_gimbal, yaw_int);
  push_int32(frame_gimbal, pitch_int);
  
  // Roll 位置 -> Fire
  push_int32(frame_gimbal, roll_fire_val); 

  // Yaw Speed 位置 -> Auto Aim Flag
  push_int32(frame_gimbal, auto_aim_flag); 
  
  // Pitch Speed 位置 -> 0 (保留)
  push_int32(frame_gimbal, 0); 
  // Roll Speed 位置 -> 0 (保留)
  push_int32(frame_gimbal, 0); 

  // 校验和 (Sum Check + Add Check)
  uint8_t sum_check = 0, add_check = 0;
  for (uint8_t b : frame_gimbal) { sum_check += b; add_check += sum_check; }
  frame_gimbal.push_back(sum_check);
  frame_gimbal.push_back(add_check);
  
  try {
      size_t written = serial_.write(frame_gimbal);
      if (written != frame_gimbal.size()) {
          reconnect_requested_ = true;
          static auto last_warn_time = std::chrono::steady_clock::now();
          auto now_w = std::chrono::steady_clock::now();
          if (std::chrono::duration_cast<std::chrono::milliseconds>(now_w - last_warn_time).count() >= 200) {
              last_warn_time = now_w;
              tools::logger()->warn(
                  "[Gimbal] Short write: {}/{} bytes", written, frame_gimbal.size());
          }
      }
  } catch (const std::exception & e) {
      // Mark the fault before releasing shared ownership of this descriptor.
      reconnect_requested_ = true;
      tools::logger()->warn("[Gimbal] Failed to write serial: {}", e.what());
  }
}

void Gimbal::send_mpc_v1(
  bool control, bool fire, float yaw, float pitch, float yaw_vel, float pitch_vel,
  float yaw_acc, float pitch_acc, bool yaw_is_auto_entry_relative)
{
  if (!use_mpc_v1_protocol_) return;
  if (reconnect_requested_ || !posture_ready_) return;

  // [限流保护]，与旧协议send()完全独立
  static auto last_send_time = std::chrono::steady_clock::now();
  auto now = std::chrono::steady_clock::now();
  if (std::chrono::duration_cast<std::chrono::milliseconds>(now - last_send_time).count() < 10) {
      return;
  }
  last_send_time = now;

  // Own this connection before building the frame; never carry it across reopen.
  std::shared_lock<std::shared_mutex> serial_lock(serial_mutex_, std::try_to_lock);
  if (!serial_lock.owns_lock() || reconnect_requested_ || !posture_ready_ || !serial_.isOpen()) return;

  std::vector<uint8_t> frame;
  frame.reserve(MPC_V1_LEN + 6);

  frame.push_back(HEAD_BYTE);
  frame.push_back(0x02);            // D_ADDR，与旧协议一致 (Sentry Up)
  frame.push_back(ID_GIMBAL_MPC_V1);
  frame.push_back(MPC_V1_LEN);

  std::vector<uint8_t> data(MPC_V1_LEN, 0);

  uint8_t flags = 0;
  if (control) flags |= MPC_V1_FLAG_CONTROL;
  if (fire) flags |= MPC_V1_FLAG_FIRE;
  // 【改进】bit2：仅使用传入参数，禁止函数内部重新读取state()
  if (yaw_is_auto_entry_relative) {
    flags |= MPC_V1_FLAG_YAW_AUTO_ENTRY_RELATIVE;
  }

  uint16_t sequence = mpc_v1_sequence_++;

  data[MPC_V1_OFF_VERSION] = MPC_V1_VERSION;
  data[MPC_V1_OFF_FLAGS] = flags;
  memcpy(&data[MPC_V1_OFF_SEQUENCE], &sequence, sizeof(sequence));
  memcpy(&data[MPC_V1_OFF_YAW], &yaw, sizeof(yaw));
  memcpy(&data[MPC_V1_OFF_PITCH], &pitch, sizeof(pitch));
  memcpy(&data[MPC_V1_OFF_YAW_VEL], &yaw_vel, sizeof(yaw_vel));
  memcpy(&data[MPC_V1_OFF_PITCH_VEL], &pitch_vel, sizeof(pitch_vel));
  memcpy(&data[MPC_V1_OFF_YAW_ACC], &yaw_acc, sizeof(yaw_acc));
  memcpy(&data[MPC_V1_OFF_PITCH_ACC], &pitch_acc, sizeof(pitch_acc));

  frame.insert(frame.end(), data.begin(), data.end());

  // 校验和 (Sum Check + Add Check)，与旧协议算法完全一致
  uint8_t sum_check = 0, add_check = 0;
  for (uint8_t b : frame) { sum_check += b; add_check += sum_check; }
  frame.push_back(sum_check);
  frame.push_back(add_check);

  try {
      size_t written = serial_.write(frame);
      if (written != frame.size()) {
          reconnect_requested_ = true;
          static auto last_warn_time = std::chrono::steady_clock::now();
          auto now_w = std::chrono::steady_clock::now();
          if (std::chrono::duration_cast<std::chrono::milliseconds>(now_w - last_warn_time).count() >= 200) {
              last_warn_time = now_w;
              tools::logger()->warn("[Gimbal][MPC_V1] Short write: {}/{} bytes", written, frame.size());
          }
      } else {
          static auto last_log_time = std::chrono::steady_clock::now();
          auto now_l = std::chrono::steady_clock::now();
          if (std::chrono::duration_cast<std::chrono::milliseconds>(now_l - last_log_time).count() >= 500) {
              last_log_time = now_l;
              tools::logger()->debug(
                  "[Gimbal][MPC_V1] sent={} seq={} ctrl={} fire={} yaw_auto_entry_rel={} "
                  "yaw={:.4f} pitch={:.4f} yaw_vel={:.4f} pitch_vel={:.4f} yaw_acc={:.4f} pitch_acc={:.4f}",
                  written, sequence, control, fire, yaw_is_auto_entry_relative,
                  yaw, pitch, yaw_vel, pitch_vel, yaw_acc, pitch_acc);
          }
      }
  } catch (const std::exception & e) {
      reconnect_requested_ = true;
      static auto last_err_time = std::chrono::steady_clock::now();
      auto now_e = std::chrono::steady_clock::now();
      if (std::chrono::duration_cast<std::chrono::milliseconds>(now_e - last_err_time).count() >= 200) {
          last_err_time = now_e;
          tools::logger()->warn("[Gimbal][MPC_V1] Failed to write serial: {}", e.what());
      }
  }
}

void Gimbal::read_thread()
{
  tools::logger()->info("[Gimbal] read_thread started.");
  
  RxState state = WAIT_HEAD;
  std::vector<uint8_t> rx_data_buffer;
  uint8_t packet_id = 0;
  uint8_t packet_len = 0;
  
  uint8_t calc_sum = 0;
  uint8_t calc_add = 0;
  uint8_t rx_sum = 0;

  while (!quit_) {
      if (reconnect_requested_) {
          posture_ready_ = false;
          {
              std::lock_guard<std::mutex> lock(mutex_);
              state_.auto_entry_yaw_valid = false;
          }
          // Never combine a pre-reset partial packet with a new USB connection.
          state = WAIT_HEAD;
          rx_data_buffer.clear();
          packet_id = packet_len = calc_sum = calc_add = rx_sum = 0;
          reconnect();
          if (reconnect_requested_) {
              std::this_thread::sleep_for(std::chrono::milliseconds(10));
              continue;
          }
      }
      try {
          std::vector<uint8_t> buffer;
          {
              std::shared_lock<std::shared_mutex> serial_lock(serial_mutex_);
              if (reconnect_requested_) continue;
              if (!serial_.isOpen()) {
                  reconnect_requested_ = true;
                  continue;
              }
              try {
                  size_t available = serial_.available();
                  if (available > 0) serial_.read(buffer, available);
              } catch (...) {
                  reconnect_requested_ = true;
                  throw;
              }
          }
          if (!buffer.empty()) {
              for (uint8_t byte : buffer) {
                  if (reconnect_requested_) break;
                  switch (state) {
                      case WAIT_HEAD:
                          if (byte == HEAD_BYTE) {
                              state = WAIT_D_ADDR;
                              calc_sum = byte;
                              calc_add = calc_sum;
                          }
                          break;
                      case WAIT_D_ADDR:
                          if (byte == HEAD_BYTE) {
                              state = WAIT_D_ADDR;
                              calc_sum = byte;
                              calc_add = calc_sum;
                          } else {
                              state = WAIT_ID;
                              calc_sum += byte;
                              calc_add += calc_sum;
                          }
                          break;
                      case WAIT_ID:
                          packet_id = byte;
                          state = WAIT_LEN;
                          calc_sum += byte;
                          calc_add += calc_sum;
                          break;
                      case WAIT_LEN:
                          packet_len = byte;
                          rx_data_buffer.clear();
                          if (packet_len > 100) { 
                              state = WAIT_HEAD; 
                          } else {
                              rx_data_buffer.reserve(packet_len);
                              state = WAIT_DATA;
                              calc_sum += byte;
                              calc_add += calc_sum;
                          }
                          break;
                      case WAIT_DATA:
                          if (rx_data_buffer.size() < packet_len) {
                              rx_data_buffer.push_back(byte);
                              calc_sum += byte;
                              calc_add += calc_sum;
                          }
                          if (rx_data_buffer.size() >= packet_len) {
                              state = WAIT_SUM_CHECK;
                          }
                          break;
                      case WAIT_SUM_CHECK:
                          rx_sum = byte;
                          state = WAIT_ADD_CHECK;
                          break;
                      case WAIT_ADD_CHECK: {
                          const bool sc_ok =
                              rx_sum == static_cast<uint8_t>(calc_sum & 0xFF);

                          if (packet_id == ID_GIMBAL_AUTO_ENTRY_YAW_V1) {
                              const bool len_ok =
                                  packet_len == AUTO_ENTRY_YAW_V1_LEN;

                              const bool ac_ok =
                                  byte == static_cast<uint8_t>(calc_add & 0xFF);

                              if (sc_ok && len_ok && ac_ok) {
                                  process_packet(packet_id, rx_data_buffer);
                              }
                          }
                          else if (sc_ok) {
                              // 所有旧反馈包保持历史兼容，只校验SC
                              process_packet(packet_id, rx_data_buffer);
                          }

                          state = WAIT_HEAD;
                          break;
                      }
                  }
              }
          } else {
              std::this_thread::sleep_for(std::chrono::milliseconds(1));
          }
      } catch (const std::exception & e) {
          tools::logger()->warn("[Gimbal] Failed to read serial: {}", e.what());
          std::this_thread::sleep_for(std::chrono::milliseconds(10));
      } catch (...) {
          std::this_thread::sleep_for(std::chrono::milliseconds(10));
      }
  }
  tools::logger()->info("[Gimbal] read_thread stopped.");
}

void Gimbal::process_packet(uint8_t id, const std::vector<uint8_t>& data) {
    auto get_int32 = [&](size_t offset) -> int32_t {
        if (offset + 4 > data.size()) return 0;
        int32_t val = 0;
        memcpy(&val, &data[offset], 4);
        return val;
    };

    auto get_float = [&](size_t offset) -> float {
        if (offset + 4 > data.size()) return 0.0f;
        float val = 0.0f;
        memcpy(&val, &data[offset], 4);
        return val;
    };

    auto get_uint16 = [&](size_t offset) -> uint16_t {
        if (offset + 2 > data.size()) return 0;
        uint16_t val = 0;
        memcpy(&val, &data[offset], 2);
        return val;
    };

    if (id == ID_GIMBAL) {
        if (data.size() < 12) return;

        double yaw_deg = get_int32(1) / 1000.0;
        double pitch_deg = get_int32(5) / 1000.0;

        if (std::abs(yaw_deg) > 360.0 || std::abs(pitch_deg) > 180.0) return;

        double yaw_rad = yaw_deg * M_PI / 180.0;
        double pitch_rad = -pitch_deg * M_PI / 180.0;
        double roll_rad = 0;

        Eigen::AngleAxisd rollAngle(roll_rad, Eigen::Vector3d::UnitX());
        Eigen::AngleAxisd pitchAngle(pitch_rad, Eigen::Vector3d::UnitY());
        Eigen::AngleAxisd yawAngle(yaw_rad, Eigen::Vector3d::UnitZ());
        Eigen::Quaterniond q = yawAngle * pitchAngle * rollAngle;

        const auto rx_time = std::chrono::steady_clock::now();
        {
            std::lock_guard<std::mutex> qlock(q_mutex_);
            q_history_.emplace_back(q.normalized(), rx_time);
            while (q_history_.size() > kMaxQHistory) q_history_.pop_front();
        }

        std::lock_guard<std::mutex> lock(mutex_);
        state_.yaw = static_cast<float>(yaw_rad);
        state_.pitch = static_cast<float>(pitch_rad);
        // A reopened descriptor alone does not establish fresh MCU feedback.
        if (!reconnect_requested_) posture_ready_ = true;

        // 限频日志（500ms打印一次）
        static auto last_gimbal_log_time = std::chrono::steady_clock::now();
        auto now_g = std::chrono::steady_clock::now();
        if (std::chrono::duration_cast<std::chrono::milliseconds>(now_g - last_gimbal_log_time).count() >= 500) {
            last_gimbal_log_time = now_g;
            tools::logger()->debug(
                "[Gimbal][RECV] yaw_deg={:.2f} pitch_deg={:.2f} yaw_rad={:.4f} pitch_rad={:.4f}",
                yaw_deg, pitch_deg, yaw_rad, pitch_rad);
        }
    }
    else if (id == ID_GIMBAL_AUTO_ENTRY_YAW_V1) {
        // 【新增】AUTO入口Yaw基准反馈包解析（0x71）
        // 【修正】严格检查长度必须为8字节
        if (data.size() != AUTO_ENTRY_YAW_V1_LEN) {
            tools::logger()->debug(
                "[Gimbal][AUTO_ENTRY_YAW_V1] Invalid data length: expected={} got={}",
                AUTO_ENTRY_YAW_V1_LEN, data.size());
            return;
        }

        uint8_t version = data[AUTO_ENTRY_YAW_V1_OFF_VERSION];
        if (version != AUTO_ENTRY_YAW_V1_VERSION) return;

        uint8_t flags = data[AUTO_ENTRY_YAW_V1_OFF_FLAGS];
        bool yaw_valid = (flags & AUTO_ENTRY_YAW_V1_FLAG_VALID) != 0;

        uint16_t sequence = get_uint16(AUTO_ENTRY_YAW_V1_OFF_SEQUENCE);
        float world_rad = get_float(AUTO_ENTRY_YAW_V1_OFF_WORLD_RAD);

        // 检查float有效性
        if (std::isnan(world_rad) || std::isinf(world_rad)) {
            yaw_valid = false;
        }

        {
            std::lock_guard<std::mutex> lock(mutex_);
            state_.auto_entry_yaw_valid = yaw_valid;
            state_.auto_entry_yaw_sequence = sequence;
            state_.auto_entry_yaw_world_rad = world_rad;
        }

        // 限频日志（500ms打印一次）
        static auto last_log_time = std::chrono::steady_clock::now();
        auto now = std::chrono::steady_clock::now();
        if (std::chrono::duration_cast<std::chrono::milliseconds>(now - last_log_time).count() >= 500) {
            last_log_time = now;
            tools::logger()->debug(
                "[Gimbal][AUTO_ENTRY_YAW_V1] valid={} seq={} world_rad={:.4f}",
                yaw_valid, sequence, world_rad);
        }
    }
}

void Gimbal::reconnect()
{
  // Only read_thread calls this function. No retries or sleeps in send().
  const auto now = std::chrono::steady_clock::now();
  if (quit_ || now < next_reconnect_attempt_) return;
  next_reconnect_attempt_ = now + std::chrono::seconds(1);

  std::unique_lock<std::shared_mutex> serial_lock(serial_mutex_);
  if (quit_) return;
  try {
    if (serial_.isOpen()) serial_.close();
    // open() resolves the configured path again, including an updated udev symlink.
    serial_.open();
    serial_.setDTR(true);
    serial_.setRTS(true);
    reconnect_requested_ = false;
    tools::logger()->info("[Gimbal] Serial reconnected successfully.");
  } catch (const std::exception & e) {
    reconnect_requested_ = true;
    tools::logger()->warn("[Gimbal] Serial reconnect pending: {}", e.what());
  }
}

}  // namespace io
