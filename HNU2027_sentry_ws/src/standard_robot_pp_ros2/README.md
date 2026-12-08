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


## HNU 导航、过洞通信扩展

本节对应当前上位机实现。电控必须同步扩展包长度、字段和速度坐标约定；
本仓库未包含电控固件，也未由本次修改完成实车联调。自瞄收发、0x02/0x0C、
云台管理器、ROS消息定义和行为树保持原样。

### 帧格式与布局

沿用 packed 结构体、0x5A 帧头、LEN、ID、CRC8、CRC16。
LEN 为包括 uint32 time_stamp 在内的数据段字节数，整帧长度为 LEN+6。
字段以小端排列，float 为32位。偏移从未转义逻辑帧的帧头0开始；
以下扩展追加在原数据末尾、CRC16之前，原业务字段偏移不变。
接收方向继续使用原转义：除首字节外，0x5A -> 0x5B 0x01，0x5B -> 0x5B 0x02；
先还原再校验CRC。发送方向保留原节点直接发送结构体的方式，不额外增加转义层。

| 方向 | ID | 结构体 | LEN | 总长 | 新字段偏移 |
|---|---|---|---|---|---|
| 上到下 | 0x01 | SendRobotCmdData | 45 | 51 | tid=47, command=48 |
| 下到上 | 0x03 | ReceiveRobotInfoData | 10 | 16 | tid=11, state=12, error_code=13 |
| 下到上 | 0x08 | ReceiveRobotMotionData | 20 | 26 | big_yaw=20，float32 rad |

RobotCmd 原数据排列：time_stamp，vx/vy/wz，chassis.roll/pitch/yaw/leg_lenth，
gimbal.pitch/yaw，fire/fric_on/tracking，然后追加 posture.tid/command。
RobotInfo 原 type(2字节)与部件 state(1字节)保留，追加3字节姿态状态。
RobotMotion 原 time_stamp、vx/vy/wz 保留，追加 big_yaw。
当前解析器只接受新长度，不同时解析旧长度。

### 姿态请求和结果

- 订阅 robot_base/posture_cmd，类型 rmoss_interfaces/msg/PostureCmd。
- 回调将 tid、command 写入 RobotCmd.data.posture，随原5ms发送线程重复发送。
- 启动时 command=0xFF 表示未请求姿态，电控忽略该值，不能将启动默认值解释为展开。
- command=0 请求 NORMAL，command=1 请求 TUNNEL。
- 电控重复收到相同 tid+command 不重启动作、不重置超时；故障后新编号才能显式重试。
- 电控周期上传 RobotInfo（建议50Hz），未收到请求时也上传当前状态。
- 收包发布 robot_base/posture_state，类型 rmoss_interfaces/msg/PostureState，
  可靠且 transient_local；stamp使用上位机接收时间，其余字段逐项映射。
- state: 0 UNKNOWN，1 CENTERING，2 FOLDING，3 TUNNEL_READY，4 UNFOLDING，
  5 NORMAL_READY，6 FAULT。
- error_code: 0无故障，1反馈超时，2归中超时，3折叠动作超时，4未使能/掉电，
  5未配置，6切换总超时，7姿态偏离。不增加 feedback_ready 或 command 回显。

电控按仿真分工：TUNNEL关闭自旋、暂停自瞄与扫描，归中后折叠并保持，实际到位才报告READY；
NORMAL展开完成后恢复普通控制、大yaw补偿与扫描、底盘自旋。故障保持自旋关闭且不自动展开。
上位机负责平移、洞道代价地图放行和导航，电控负责机构动作。取消上位机任务不自动展开。

### 导航速度与模型TF

cmd_vel 为 geometry_msgs/msg/Twist。串口字段直接对应：
`vx=linear.x, vy=linear.y, wz=angular.z`，不再使用旧的交换/反号映射。
平移属于 upper_platform 坐标，电控根据 big_yaw 转到底盘坐标；电机安装方向由电控映射。
当前哨兵模式与仿真一致，由电控管理自旋，忽略上位机wz，不重复叠加自旋。

网关 cmd_vel_timeout 默认0.3秒，未收到新cmd_vel时发送零速度，不改变缓存姿态请求。
fake_vel_transform 同名参数默认0.3秒，按原始导航指令接收时刻计时；
odometry/local_plan不会刷新它，过期后同步回调和50Hz定时器均输出零平移。
原cmd_spin语义保留，当前实车init_spin_speed=0，自旋由电控负责。
电控另按仿真已有命令超时处理平移，不能把串口不断帧当成导航指令持续有效。

RobotMotion继续发布 serial/robot_motion（Twist），并将 big_yaw 发布为
serial/chassis_joint_state（sensor_msgs/msg/JointState），name=[big_yaw]，position=[实测角度]。
它描述模型 chassis -> upper_platform 关节，电控需标定零点和正方向到模型约定。
joint_state_publisher.source_list 已加入该话题，供 robot_state_publisher 更新TF。
不能同时运行仿真关节桥和实车反馈来驱动同一机器人的关节。

### 裁判系统与启动

0x07 -> referee/game_status；0x0B -> referee/robot_status；0x0A -> referee/rfid_status。
沿用已有消息和黑板，不传 *_received、match_resupplying 等上位机内部变量。
串口设备和namespace由原launch参数传入；在同一namespace运行行为树、导航和通信桥。
实车统一参数为 pb2025_sentry_bringup/params/node_params.yaml；独立通信默认参数为
本包 config/standard_robot_pp_ros2.yaml。独立导航入口的reality参数也已对齐超时和自旋设置。

### 无硬件验证

先编译 standard_robot_pp_ros2、fake_vel_transform，再加载 install/setup.bash。
`test/test_serial_bridge.py` 用PTY模拟电控，验证长度/CRC/转义、姿态、速度映射和过期、
大yaw及三类裁判消息，不打开硬件串口。
`fake_vel_transform/test/test_stop_cache.py` 验证停止替换缓存、同步输入持续时原速度过期，
以及同步输入停更时定时器仍输出零平移。
