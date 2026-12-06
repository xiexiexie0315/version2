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
超过 0.3 秒未收到有效速度指令时，底盘和大 yaw 补偿速度一起归零。

哨兵节点段通过 `chassis_controller.big_yaw_compensation: true` 启用大 yaw
速度前馈补偿。`ChassisController` 在同一轮更新中将最终底盘角速度取反，
经仅启用 yaw 轴的 `IgnGimbalActuator` 发布到
`/model/<robot_name>/joint/big_yaw/cmd_vel`；话题由
`gz_topics.big_yaw_cmd` 配置。断电时两路均发送零速度，再停用执行器。
原 PB 默认关闭此功能；关闭底盘模块时不创建补偿执行器。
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
折叠模块同样装配在 `rmua19_robot_base` 内。
`robot_base/fold_cmd` 使用 `rmoss_interfaces/msg/FoldCmd`：
`command: 1` 请求折叠，`command: 0` 请求展开。
上层只发送状态，展开角和折叠角由统一参数文件中的
`gimbal_controller.fold` 配置，当前模型分别为 0 和 π/2 rad。
折叠 PID、限位与完成判断由 `GimbalController` 统一执行，不再创建独立折叠控制器。
它复用原 PB PID，输出角速度，
`IgnFoldActuator` 通过 `/model/<robot_name>/joint/fold_roll/cmd_vel`
交给 Gazebo 原生 `JointController` 执行。
`IgnFoldEncoder` 从已有 Gazebo joint_state 话题提取 `fold_roll` 反馈，
不依赖旧 HNU 过洞或底座接口。

`robot_base/fold_state` 使用 `rmoss_interfaces/msg/FoldState`，
包含实际角度、速度、测量时间、任务编号和状态：
未知、已展开、折叠中、已折叠、展开中、故障。
只有位置误差及实际关节速度都进入容差范围，才反馈完成；
反馈中断或动作超时会输出零速度并保持故障，不自动展开。
同一姿态、同一 `tid` 的重复请求不会重置超时或自动重试；
故障恢复后需要新任务编号，或显式请求另一姿态。
启动时保持实测姿态，不因程序启动而自动展开。
断电后停止控制，重新上电也需要显式请求。

折叠期间小云台控制暂停，确认已展开且反馈有效后恢复；
恢复时先保持当前姿态，再接受云台指令。
折叠模块不发布底盘速度或导航命令，底盘停车仍由上层流程负责。
原 PB 标准机器人配置 `modules.fold: false`，当前哨兵为 `true`。

仿真测试指令（机器人命名空间需与实际配置一致）：

```bash
ros2 topic pub --once /hnu2027_sentry/robot_base/fold_cmd rmoss_interfaces/msg/FoldCmd "{tid: 1, command: 1}"
ros2 topic echo /hnu2027_sentry/robot_base/fold_state
# 确认折叠完成后，请求展开：
ros2 topic pub --once /hnu2027_sentry/robot_base/fold_cmd rmoss_interfaces/msg/FoldCmd "{tid: 2, command: 0}"
```

当前真实哨兵总装和 TF 定义保留；本步仅接入仿真底座的折叠控制，
过洞行为树仍待单独接入。
