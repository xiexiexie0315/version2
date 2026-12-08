# rmu_gazebo_simulator

## 1. Introduction

rmu_gazebo_simulator 是基于 Gazebo (Ignition 字母版本) 的仿真环境，为 RoboMaster University 中的机器人算法开发提供仿真环境，方便测试 AI 算法，加快开发效率。

目前 rmu_gazebo_simulator 提供以下功能：

- rmul_2024, rmuc_2024, rmul_2025, rmuc_2025 仿真世界模型

- 网页端局域网联机对战

- 机器人底盘、云台、射击控制

| rmul_2024 | rmuc_2024 |
|:-----------------:|:--------------:|
|![spin_nav.gif](https://raw.githubusercontent.com/LihanChen2004/picx-images-hosting/master/spin_nav.1ove3nw63o.gif)|![rmuc_fly.gif](https://raw.githubusercontent.com/LihanChen2004/picx-images-hosting/master/rmuc_fly_image.1aoyoashvj.gif)|

## 2. Quick Start

### 2.1 Option 1: Docker

#### 2.1.1 Setup Environment

- [Docker](https://docs.docker.com/engine/install/)
- [NVIDIA Container Toolkit](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html)
- 允许本地的 Docker 容器访问主机的 X11 显示

    ```bash
    xhost +local:docker
    ```

#### 2.1.2 Create Container

```bash
docker run -it --rm --name rmu_gazebo_simulator \
  --network host \
  --runtime nvidia \
  --gpus all \
  -e NVIDIA_DRIVER_CAPABILITIES=all \
  -e "DISPLAY=$DISPLAY" \
  -v /tmp/.X11-unix:/tmp/.X11-unix \
  -v /dev:/dev \
  ghcr.io/smbu-polarbear-robotics-team/rmu_gazebo_simulator:1.0.0
```

### 2.2 Option 2: Build From Source

#### 2.2.1 Setup Environment

- Ubuntu 22.04
- ROS: [Humble](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html)
- Ignition: [Fortress](https://gazebosim.org/docs/fortress/install_ubuntu/)

#### 2.2.2 Create Workspace

```bash
sudo pip install vcstool2
pip install xmacro
```

```bash
mkdir -p ~/ros_ws
cd ~/ros_ws
```

```bash
git clone https://github.com/SMBU-PolarBear-Robotics-Team/rmu_gazebo_simulator.git src/rmu_gazebo_simulator
```

```bash
vcs import src < src/rmu_gazebo_simulator/dependencies.repos
```

#### 2.2.3 Build

```sh
rosdep install -r --from-paths src --ignore-src --rosdistro $ROS_DISTRO -y
```

```sh
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=release
```

### 2.3 Running

启动仿真环境

```sh
ros2 launch rmu_gazebo_simulator bringup_sim.launch.py
```

> [!NOTE]
> **注意：需要点击 Gazebo 左下角橙红色的 `启动` 按钮**

#### 2.3.1 Test Commands

控制机器人移动

```sh
ros2 run rmoss_gz_base test_chassis_cmd.py --ros-args -r __ns:=/red_standard_robot1/robot_base -p v:=0.3 -p w:=0.3
#根据提示进行输入，支持平移与自旋
```

机器人云台

```sh
ros2 run rmoss_gz_base test_gimbal_cmd.py --ros-args -r __ns:=/red_standard_robot1/robot_base
#根据提示进行输入，支持绝对角度控制
```

机器人射击

```sh
ros2 run rmoss_gz_base test_shoot_cmd.py --ros-args -r __ns:=/red_standard_robot1/robot_base
#根据提示进行输入
```

#### 2.3.2 网页端控制

支持局域网内联机操作，只需要将 localhost 改为主机 ip 即可。

操作手端

<http://localhost:5000/>

```sh
python3 src/rmu_gazebo_simulator/rmu_gazebo_simulator/scripts/player_web/main_no_vision.py
```

裁判系统端

<http://localhost:2350/>

```sh
python3 src/rmu_gazebo_simulator/rmu_gazebo_simulator/scripts/referee_web/main.py
```

#### 2.3.3 切换仿真世界

修改 [gz_world.yaml](./rmu_gazebo_simulator/config/gz_world.yaml) 中的 `world`。当前可选: `rmul_2024`, `rmuc_2024`, `rmul_2025`, `rmuc_2025`

## 配套导航仿真仓库

- 2025 SMBU PolarBear Sentry Navigation

    [pb2025_sentry_nav](https://github.com/SMBU-PolarBear-Robotics-Team/pb2025_sentry_nav.git)

    ![cmu_nav_v1_0](https://raw.githubusercontent.com/LihanChen2004/picx-images-hosting/master/spin_nav.1ove3nw63o.gif)

## 维护者及开源许可证

Maintainer: Lihan Chen, <lihanchen2004@163.com>

rmu_gazebo_simulator is provided under Apache License 2.0.


### RMUL 2027 哨兵仿真

默认场地为 `rmul_2027_3v3`。场地模型和网格由本包的
`resource/models/rmul_2027_3v3` 提供，世界文件由
`resource/worlds/rmul_2027_3v3_world.sdf` 提供。

场地碰撞 `meshes/field_collision.stl` 采用完整的 `field_visual.stl`
CAD 几何，覆盖外围、场内围栏、坡道、平台和洞顶，不使用整场凸包填充。
洞口净空由 CAD 开口决定；附加的红蓝洞顶链接仅保留显示，不再重复创建碰撞。
更新 CAD 后需同步更新碰撞网格，并验证场内障碍阻挡、平台承托及洞下通行。


```bash
ros2 launch rmu_gazebo_simulator bringup_sim.launch.py
```

所有机器人统一使用 `rmoss_gz_base/rmua19_robot_base`，加载同一份
`config/base_params.yaml`。其中 `/**` 为公共 PID 参数，
`/**/robot_base` 为原 PB 标准机器人参数，
`/**/sentry_robot_base` 为当前哨兵参数，由 ROS 原生节点选择规则匹配。
哨兵的 ROS 节点名为 `sentry_robot_base`，原 PB 标准机器人的节点名为
`robot_base`；机器人命名空间和控制话题保持原有约定。

当前哨兵启用 PB 底盘与原两轴云台控制，射击模块关闭。
底盘速度根据 `big_yaw` 反馈从平台方向换算到底盘方向，
超过 0.3 秒未收到有效速度指令时，平移归零；当前下位机自主自旋继续执行。
`chassis_controller.lower_controller_spin_control: true` 使底盘忽略上位机角速度，
普通状态使用 `spin_speed`，过洞状态由云台控制器关闭自旋。

哨兵节点段通过 `gimbal_controller.big_yaw_compensation: true` 启用大 yaw
速度前馈补偿。底盘通过内部回调将最终角速度交给 `GimbalController`，由后者取反，
经仅启用 yaw 轴的 `IgnGimbalActuator` 发布到
`/model/<robot_name>/joint/big_yaw/cmd_vel`；话题由
`gz_topics.big_yaw_cmd` 配置。断电时两路均发送零速度，再停用执行器。
原 PB 默认关闭此功能；补偿执行器由云台模块装配。
大 yaw 模型沿用 PB 的原生关节速度控制方式，支持连续旋转，速度上限为 10 rad/s。
该功能不依赖 IMU、导航定位或仿真真值反馈，也不会增加传感器。
它补偿最终角速度指令，包括导航转动和小陀螺；实际速度跟踪误差仍会累积为平台朝向偏差，
不等同于原 PB 的 IMU 姿态闭环自稳。

云台沿用 `robot_base/gimbal_cmd` 和 `cmd_gimbal_joint` 输入。
`cmd_gimbal_joint` 中的 `gimbal_yaw_joint`、`gimbal_pitch_joint` 保留为原 PB 指令名，
分别驱动模型的 `small_yaw`、`pitch`，不控制 `big_yaw`。
原 `GimbalController` PID 输出角速度，`IgnGimbalActuator` 发布到
`/model/<robot_name>/joint/small_yaw/cmd_vel` 和
`/model/<robot_name>/joint/pitch/cmd_vel`，由 Gazebo 原生 `JointController` 执行。
`pitch_link/gimbal_imu` 提供随小云台运动的姿态反馈，
沿用原 PB IMU 的启动姿态参考，不使用导航雷达 IMU 代替。
云台等待有效反馈后开始控制，未收到目标时保持初始姿态；
两轴角速度上限为 2 rad/s，反馈中断超过 0.3 秒时输出零角速度。
上述配置仍统一放在 `config/base_params.yaml` 的哨兵节点段。

传感器、关节状态与里程计继续由 `config/ros_gz_bridge.yaml` 桥接。
当前哨兵启用 `gimbal_controller.posture.enabled`，统一姿态控制位于
`GimbalController` 内，不创建额外控制器。

`robot_base/posture_cmd` 使用 `rmoss_interfaces/msg/PostureCmd`：
`command: 1` 请求过洞姿态，`command: 0` 请求普通姿态。
过洞请求依次关闭底盘自旋、大 yaw 归中、折叠；只有实际角度和速度满足要求才完成。
普通请求在展开完成后恢复小云台控制、大 yaw 反向补偿和底盘自旋。
底盘平移始终由上位机导航负责，姿态控制不增加平移许可。
上位机必须在请求姿态前停止导航平移，并在等待期间保持零平移输出。

`robot_base/posture_state` 使用 `rmoss_interfaces/msg/PostureState`，
仅包含 `stamp`、`tid`、`state`、`error_code`，不回传 `command` 或 `feedback_ready`。
当前请求姿态由控制器内部记录，继续用于重复请求判断与故障日志。
上位机收到新鲜状态后发送新编号请求；下层负责检查传感器反馈，反馈无效时返回
`FAULT/FEEDBACK_TIMEOUT`，只有实际到位且反馈有效才报告 READY。
上位机依据新鲜、编号与姿态匹配的 READY/FAULT 判断结果。
阶段为 UNKNOWN、CENTERING、FOLDING、TUNNEL_READY、UNFOLDING、NORMAL_READY、FAULT。
重复的同一编号和姿态不重置超时；故障后需要新编号显式重试。
反馈丢失、归中或折叠超时均保持自旋关闭，不自动展开。
动作执行阶段使用角度、速度及运动超时判断完成；完成后继续 PID 保持目标角度，
不因瞬时速度波动重启运动计时。角度持续超出原容差超过
`gimbal_controller.fold.hold_deviation_timeout`（当前 0.3 秒）才报姿态偏移。
`PostureState.POSTURE_DEVIATION=7` 与 `FoldState.POSTURE_DEVIATION=4`
表示持续角度偏移；`FEEDBACK_TIMEOUT` 只表示反馈缺失或过期。
故障仍锁存，反馈恢复或重新发送普通导航不会自动清除，需新姿态请求显式恢复。
取消上位机任务不改变下位机已接收的姿态请求。
启动时保持实测折叠角，不因程序启动而自动展开。

折叠 PID、限位和目标角仍统一配置在 `base_params.yaml` 的
`gimbal_controller.fold`；归中参数在 `gimbal_controller.big_yaw`，
姿态超时在 `gimbal_controller.posture`。
`IgnFoldEncoder` 与 `IgnFoldActuator` 继续复用原 Gazebo 关节反馈和速度接口。
`robot_base/fold_state` 保留为关节诊断反馈。
统一姿态启用时关闭旧 `fold_cmd` 入口；未启用统一姿态的模型仍可使用独立折叠接口。
原 PB 标准机器人默认不启用折叠或统一姿态。

以下手动测试需先停止导航平移，并在机构动作期间保持零平移输出：

```bash
ros2 topic pub --once /hnu2027_sentry/robot_base/posture_cmd rmoss_interfaces/msg/PostureCmd "{tid: 1, command: 1}"
ros2 topic echo /hnu2027_sentry/robot_base/posture_state
# 确认整车在洞外后，请求普通姿态：
ros2 topic pub --once /hnu2027_sentry/robot_base/posture_cmd rmoss_interfaces/msg/PostureCmd "{tid: 2, command: 0}"
```

当前只接入仿真端统一姿态与过洞行为树；实车串口映射后续单独处理。
