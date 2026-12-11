# standard_robot_pp_ros2

[![License](https://img.shields.io/badge/License-Apache%202.0-blue.svg)](https://opensource.org/licenses/Apache-2.0)
[![Build and Test](https://github.com/SMBU-PolarBear-Robotics-Team/standard_robot_pp_ros2/actions/workflows/ci.yml/badge.svg)](https://github.com/SMBU-PolarBear-Robotics-Team/standard_robot_pp_ros2/actions/workflows/ci.yml)

![PolarBear Logo](https://raw.githubusercontent.com/SMBU-PolarBear-Robotics-Team/.github/main/.docs/image/polarbear_logo_text.png)

## 1. Introduction

standard_robot_pp_ros2 是配合 [StandardRobot++](https://gitee.com/SMBU-POLARBEAR/StandardRobotpp.git) 下位机控制使用的机器人驱动，提供了机器人的控制接口、数据接口。

本项目获取下位机的 packet 并发布为 topic，并将下位机处理后的动态关节信息数据发布到 `joint_states` 话题，通过 [joint_state_publisher](https://github.com/ros/joint_state_publisher/tree/ros2/joint_state_publisher) 和 [robot_state_publisher](https://github.com/ros/robot_state_publisher/tree/humble) 建立整车 TF 树（包含 static 和 dynamic）。

![frames](https://raw.githubusercontent.com/LihanChen2004/picx-images-hosting/master/frames.5xaq4wriyy.webp)

## 2. Quick Start

### 2.1 Setup Environment

- Ubuntu 22.04
- ROS: [Humble](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html)

### 2.2 Create Workspace

```bash
sudo pip install vcstool2
pip install xmacro
```

```bash
mkdir -p ~/ros_ws
cd ~/ros_ws
```

```bash
git clone https://github.com/SMBU-PolarBear-Robotics-Team/standard_robot_pp_ros2.git src/standard_robot_pp_ros2
```

```bash
vcs import src < src/standard_robot_pp_ros2/dependencies.repos
vcs import src < src/pb2025_robot_description/dependencies.repos
```

### 2.3 Build

```bash
rosdep install -r --from-paths src --ignore-src --rosdistro $ROS_DISTRO -y
```

```bash
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
```

### 2.4 Running

1. 配置 udev，用来定向下位机 RoboMaster C 型开发板串口硬件并给予串口权限

    > 本命令在一台主机中只需要运行一次，无需重复运行。

    ```bash
    ./script/create_udev_rules.sh
    ```

2. 构建程序

    ```bash
    colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=release
    ```

3. 运行上下位机通讯

    Tips: 如需开启 RViz 可视化，请添加 `use_rviz:=True` 参数。

    ```bash
    ros2 launch standard_robot_pp_ros2 standard_robot_pp_ros2.launch.py
    ```

### 2.5 Launch Arguments

| 参数 | 描述 | 类型 | 默认值 |
|-|-|-|-|
| `namespace` | 顶级命名空间 | string | "" |
| `params_file` | 用于所有启动节点的 ROS2 参数文件的完整路径 | string | [vision_params.yaml](./config/standard_robot_pp_ros2.yaml) |
| `robot_name` | 要使用的机器人 xmacro 文件名 | string | "pb2025_sentry_robot" |
| `use_rviz` | 是否启动 RViz | bool | True |
| `use_respawn` | 如果节点崩溃，是否重新启动。本参数仅 `use_composition:=False` 时有效 | bool | False |
| `log_level` | 日志级别 | string | "info" |

## 3. 协议结构

### 3.1 数据帧构成

|字段|长度 (Byte)|备注|
|:-:|:-:|:-:|
|frame_header|4|帧头|
|time_stamp|4|时间戳（基于下位机运行时间）|
|data|n|数据段|
|checksum|2|校验码|

### 3.2 帧头构成

|字段|长度 (Byte)|备注|
|:-:|:-:|:-:|
|sof|1|数据帧起始字节，固定值为 0x5A|
|len|1|数据段长度|
|id|1|数据段id|
|crc|1|数据帧头的 CRC8 校验|

### 3.3 data 数据段内容

原始协议参考飞书文档；本工作空间的扩展以本文下一节和 `packet_typedef.hpp` 为准。

原始文档：[上下位机串口通信数据包](https://aafxu50hc35.feishu.cn/docx/HRh5dOjrMor4maxi3Xscvff6nCh?from=from_copylink)

## 4. 致谢

串口通信部分参考了 [rm_vision - serial_driver](https://github.com/chenjunnn/rm_serial_driver.git)，通信协议参考 DJI 裁判系统通信协议。


## HNU 七类业务通信

本节与 `include/standard_robot_pp_ros2/packet_typedef.hpp`、节点收发代码及
`test/test_serial_bridge.py` 对应。当前布局替代旧混合协议，不同时解析旧布局。
电控必须同步修改；本次没有修改 C 板固件，也没有完成硬件联调。

### 业务与职责

| 类别 | 下发 | 上传 |
|---|---|---|
| 自瞄 | SP mode、yaw/yaw_vel/yaw_acc、pitch/pitch_vel/pitch_acc | q[4]、yaw/yaw_vel、pitch/pitch_vel、bullet_speed |
| 导航 | vx/vy/wz | 实际 vx/vy/wz |
| 关节 | 无 | pitch、yaw、big_yaw |
| 姿态 | tid、command | tid、state、error_code |
| 裁判系统 | 无 | 当前固件五包：场地、有效血量、比赛进度、RFID、本车增益 |
| 机器人信息 | 无 | 原部件型号和部件状态 |
| 调试 | 无 | 原通用调试和 PID 调试数据 |

扫描、底盘自旋、大 yaw 补偿、回中、折叠、展开及控制权仲裁均由下位机执行。
上位机不规划扫描轨迹，不根据姿态状态修改自瞄请求。自瞄下发 mode：
0 巡检请求，1 跟踪不开火，2 跟踪且开火。上传不再包含 mode 或累计发弹数；
SP 启动即进行自瞄，沿用原反馈过期处理，下位机仍负责实际控制权仲裁。
不增加 control_request、fire_request、target_valid、序号或有效期字段。

### 帧格式与布局

沿用原 packed 结构体、小端、float32、0x5A、LEN、ID、CRC8、CRC16。
`frame_header(4) + time_stamp(4) + data(n) + CRC16(2)`。
LEN 包括原有 time_stamp，整帧长度为 LEN+6；time_stamp 保留原公共帧字段，
不属于新增 SP 业务字段。当前发送时间戳继续保留原初始化值0，未新增时钟同步。
CRC 算法保持原实现：CRC8 初值 0xFF、反射多项式 0x8C；CRC16 初值 0xFFFF、
反射多项式 0x8408，最终异或均为零。USB 双向均为原始字节，不转义 0x5A/0x5B。
接收先寻找候选 SOF，CRC8 通过后按 LEN+6 收满，再校验 CRC16、核对对应 ID 的长度。
帧内 SOF 属于数据，不能重新开始组帧；接收器跨读取保存半帧，逐帧处理连续数据。

| 方向 | ID | 结构体 | LEN | 总长 | data 字段顺序 |
|---|---|---|---|---|---|
| 下发 | 0x01 | SendNavigationCmdData | 16 | 22 | vx, vy, wz（3×float32） |
| 下发 | 0x02 | SendAutoAimCmdData | 29 | 35 | mode(uint8), yaw, yaw_vel, yaw_acc, pitch, pitch_vel, pitch_acc（6×float32） |
| 下发 | 0x03 | SendPostureCmdData | 6 | 12 | tid(uint8), command(uint8) |
| 上传 | 0x02 | ReceiveAutoAimData | 40 | 46 | q[4](float32,wxyz), yaw, yaw_vel, pitch, pitch_vel, bullet_speed（5×float32） |
| 上传 | 0x03 | ReceiveRobotInfoData | 7 | 13 | 原 type(2字节), 原 state(1字节) |
| 上传 | 0x08 | ReceiveRobotMotionData | 16 | 22 | vx, vy, wz（3×float32） |
| 上传 | 0x0C | ReceiveJointState | 16 | 22 | pitch, yaw, big_yaw（3×float32） |
| 上传 | 0x0E | ReceivePostureState | 7 | 13 | tid, state, error_code（3×uint8） |

当前裁判协议来自《裁判系统USB上报协议.md》，对应 sentary26.9-main 主控上报：

| ID | 结构体 | LEN | 总长 | data 字段顺序 |
|---|---|---|---|---|
| 0x04 | ReceiveEventData | 12 | 18 | event_data(uint32), event_data_2(uint32) |
| 0x06 | ReceiveAllRobotHpData | 30 | 36 | hp_valid_mask(uint16), red_1/3/4/7_hp, blue_1/3/4/7_hp, red_base_hp, blue_base_hp, outpost_r_hp, outpost_b_hp（12×uint16） |
| 0x07 | ReceiveGameStatusData | 7 | 13 | game_progress(uint8), stage_remain_time_s(uint16) |
| 0x0A | ReceiveRfidStatus | 10 | 16 | status(uint32), status_2(uint16) |
| 0x0F | ReceiveBuff | 11 | 17 | recovery_percent(uint8), cooling_value(uint16), defence_percent(uint8), vulnerability_percent(uint8), attack_percent(uint16) |

五包的 timestamp_ms 是主控组包时的本地毫秒数，原样写入对应 ROS 消息，不当作 ROS 系统时间。
HP 有效掩码 bit 0..11 与上表十二个血量逐项对应，bit 12..15 保留。
有效位为 0 表示缺失，即使数值为 0 也不能解释为被击毁；有效位为 1 的零值才表示零血量。
己方阵营已知时，红方掩码 0x0F0F、蓝方 0x0FF0；未知时仅 R/B 前哨有效，掩码 0x0C00。
场地与 RFID 保留两段原始位图，不继续使用旧版位域。RFID status 的 bit 0/11/12/13
分别为己方补给区、R 高地、B 高地、中央控制区。增益冷却值是每秒增加的冷却量，不是倍率；
当前包不包含 remaining_energy，旧增益 ID 0x0D 不再接收。
旧 0x09 位置和 0x0B RobotStatus 的代码保留，但这份五包文档没有定义它们，
本次比赛树不依赖其热量、弹量、伤害原因等数据，不从五包拼造 RobotStatus。
通用调试0x01、PID调试0x05业务结构保持不变；PID使用原 fdb/ref/pid_out 发布到 serial/debug。
删除旧 SendRobotCmdData、ReceiveImuData；原 IMU业务由 SP四元数和云台数据替代；
RobotMotion不再含big_yaw，RobotInfo不再含posture。旧包不是兼容入口。

### ROS 转发与发送顺序

| ROS 接口 | 方向 | 类型 | 来源/去向 |
|---|---|---|---|
| cmd_vel | 订阅 | geometry_msgs/msg/Twist | 导航命令包 |
| cmd_auto_aim | 订阅 | pb_rm_interfaces/msg/AutoAimCmd | SP字段逐项写入自瞄命令包 |
| robot_base/posture_cmd | 订阅 | rmoss_interfaces/msg/PostureCmd | 姿态请求包 |
| serial/auto_aim | 发布 | pb_rm_interfaces/msg/AutoAimData | 精简自瞄上传字段；header.stamp为主机接收时间 |
| serial/robot_motion | 发布 | geometry_msgs/msg/Twist | 只含实际底盘运动 |
| serial/chassis_joint_state | 发布 | sensor_msgs/msg/JointState | 关节包 big_yaw |
| serial/gimbal_joint_state | 发布 | sensor_msgs/msg/JointState | 关节包pitch/yaw及自瞄包pitch/yaw，按原TF命名分别发布 |
| robot_base/posture_state | 发布 | rmoss_interfaces/msg/PostureState | 独立姿态执行包 |
| serial/robot_state_info | 发布 | pb_rm_interfaces/msg/RobotStateInfo | 部件型号和原部件状态 |

沿用 receiveData -> 解帧/CRC -> switch ID -> publish 函数；
订阅回调只更新对应缓存。单个 sendData 线程保留原5ms循环，顺序为
导航 -> 自瞄 -> 姿态，不代表优先级或控制权仲裁。
导航按原周期发送，保留既有 cmd_vel_timeout=0.3秒，过期只清零导航数据。
自瞄与姿态有新 ROS 消息时在该线程转发最新缓存，不凭空生成请求、不重复填充其他业务。
启动时不发送姿态请求，不将默认值解释为展开。未收到自瞄消息时不生成自瞄命令。
旧 cmd_gimbal_joint/cmd_shoot/tracker/target 不再用于拼装下发数据，
正式 launch 不启动 gimbal_manager；其源码和独立可执行程序保留。
SP 的 RosGimbal 通过 serial/auto_aim 和 cmd_auto_aim 连接本节点。

### 导航、关节与姿态约定

vx=linear.x、vy=linear.y、wz=angular.z，保持当前导航ROS接口。
平移属于 upper_platform 坐标，由电控根据 big_yaw 转到底盘坐标。
当前哨兵与仿真一致，自旋由电控管理，忽略上位机wz，不叠加两份自旋。
大yaw不归导航控制，关节包big_yaw描述 chassis -> upper_platform实测角度。
关节包pitch/yaw沿用原0x0C的关节定义，对应 gimbal_pitch_odom_joint/gimbal_yaw_odom_joint；
自瞄包pitch/yaw沿用SP惯性角语义，对应原 gimbal_pitch_joint/gimbal_yaw_joint 输入。
rad、rad/s、rad/s²分别用于角度、角速度、角加速度；弹速m/s，速度m/s。
以上角度的零点、正方向及IMU参考系仍须与C板固件和模型标定一致，不做额外变换。

姿态command为NORMAL=0、TUNNEL=1。tid/state/error_code和原ROS消息保持不变：
state为UNKNOWN=0、CENTERING=1、FOLDING=2、TUNNEL_READY=3、UNFOLDING=4、NORMAL_READY=5、FAULT=6；
error_code为原0..7定义。下位机对重复tid+command保持幂等，实际上到位后才报告READY。
TUNNEL由下位机停止自旋、回中、折叠；NORMAL展开后恢复自主控制；
上位机仍负责导航与洞道代价地图，不因取消任务自动请求展开。
关节状态与姿态执行状态是不同数据，不互相推导完成状态。

### 裁判系统、机器人信息与验证

裁判话题和机器人型号映射保留。RobotStateInfo补充原串口已存在的五个部件state位，
不再从RobotInfo发布姿态执行状态。串口配置和namespace沿用原launch参数。
仿真仅测试导航/过洞，不接入自瞄；仿真与实车不能同时驱动同一机器人的关节话题。

构建 pb_rm_interfaces、standard_robot_pp_ros2，加载对应 install/setup.bash 后运行
`python3 -m pytest src/standard_robot_pp_ros2/test/test_serial_bridge.py -q`。
原PTY测试现覆盖独立导航/姿态、自瞄字段映射、关节与运动分离、机器人信息、PID和裁判数据，
验证文档黄金帧、原始字节、长度/CRC、半帧与连续多帧，以及五种裁判消息；不打开硬件。数据包变化需要电控同步实现，原固件不能直接使用。

自瞄上传当前固定为 46 字节（LEN=40）：q 位于偏移 8..23，yaw 为 24..27，yaw_vel 为 28..31，
pitch 为 32..35，pitch_vel 为 36..39，bullet_speed 为 40..43，CRC16 为 44..45。
CRC16 覆盖前 44 字节；CRC8、0x5A、0x02、原始字节传输和公共时间戳位置保持不变。
旧 49 字节自瞄上传布局不再接受，下位机必须同步修改。下发仍为原 35 字节并保留 mode。

### 0x02 上下行约定

按方向选择布局：上传46字节、LEN=40(0x28)，下发35字节、LEN=29(0x1D)。
四元数按 wxyz；float32 为 IEEE754 小端；角度 rad、角速度 rad/s、加速度 rad/s^2。
上传 yaw 为云台对地连续 yaw，pitch 为对地 pitch，不在桥接层归一化或改符号；
bullet_speed 为裁判系统最近一次实测弹速。timestamp_ms 是主控反馈快照的毫秒时间，
接收结构保留此字段；现有 ROS header.stamp 仍为主机接收时间，本次不新增主控时钟同步。
下发 time_stamp 按现有逻辑填充，当前初始化为0，主控原样保存，不作为角度或指令模式。
上下行均为原始连续字节流，帧内的 0x5A/0x5B 原样保留，CRC16 低字节先发。

| 下发 mode | 请求 | 主控自动模式中的处理 |
|---|---|---|
| 0 | 巡检 | 撤销目标跟踪和自动发射武装，转入主控巡检逻辑 |
| 1 | 跟踪不开火 | 采用六个目标量，机构条件满足后允许摩擦轮准备 |
| 2 | 跟踪且开火 | 采用六个目标量，机构条件满足后请求连续拨弹 |

SP仍按 control ? (fire ? 2 : 1) : 0 编码；巡检轨迹、机构条件、摩擦轮与拨弹控制由主控实现。
