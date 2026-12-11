# pb2025_sentry_behavior

[![License](https://img.shields.io/badge/License-Apache%202.0-blue.svg)](https://opensource.org/licenses/Apache-2.0)
[![Build and Test](https://github.com/SMBU-PolarBear-Robotics-Team/pb2025_sentry_behavior/actions/workflows/ci.yml/badge.svg)](https://github.com/SMBU-PolarBear-Robotics-Team/pb2025_sentry_behavior/actions/workflows/ci.yml)

![PolarBear Logo](https://raw.githubusercontent.com/SMBU-PolarBear-Robotics-Team/.github/main/.docs/image/polarbear_logo_text.png)

## 1. Overview

> 开发中，不考虑向前兼容性，仅供参考，请谨慎使用。文档可能不会及时更新以反映代码的最新变化。

基于 [BehaviorTree.CPP](https://github.com/BehaviorTree/BehaviorTree.CPP) 和 [BehaviorTree.ROS2](https://github.com/BehaviorTree/BehaviorTree.ROS2) 的行为树框架与插件，用于 [RoboMaster](https://www.robomaster.com) 2025 赛季哨兵机器人。

## 2. Quick Start

### 2.1 Setup Environment

- Ubuntu 22.04
- ROS2 Humble
- BehaviorTree.CPP (Developed with release [4.6.2](https://github.com/BehaviorTree/BehaviorTree.CPP/releases/tag/4.6.2))

### 2.2 Create Workspace

```bash
mkdir -p ~/ros_ws
cd ~/ros_ws
```

```bash
pip install vcstool2
```

```bash
git clone https://github.com/SMBU-PolarBear-Robotics-Team/pb2025_sentry_behavior.git src/pb2025_sentry_behavior
```

```bash
vcs import --recursive src < src/pb2025_sentry_behavior/dependencies.repos
```

### 2.3 Build

```bash
rosdepc install -r --from-paths src --ignore-src --rosdistro $ROS_DISTRO -y
```

```bash
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=release
```

### 2.4 Running

```bash
ros2 launch pb2025_sentry_behavior pb2025_sentry_behavior_launch.py
```

## 3. Behaviors

### 3.1 Action

#### CalculateAttackPose

![attack_behavior](https://raw.githubusercontent.com/LihanChen2004/picx-images-hosting/master/attack_behavior.99th7cowh5.gif)

`CalculateAttackPose` 动作节点用于计算并输出进攻坐标，该节点基于敌方坐标和全局代价地图生成候选点，过滤出可行点，并选择最佳攻击点。

Input Ports:

- `costmap_port`：类型为 `nav_msgs::msg::OccupancyGrid`，表示全局代价地图。
- `tracker_port`：类型为 `auto_aim_interfaces::msg::Target`，表示视觉估计得到的目标状态信息。Related repo: [armor_tracker](https://github.com/SMBU-PolarBear-Robotics-Team/pb2025_rm_vision/tree/main/armor_tracker)

Output Ports:

- `goal`：类型为 `geometry_msgs::msg::PoseStamped`，表示发送给导航系统的目标姿态。

Parameters:

- `attack_radius`：以目标位置为圆心的半径，default: 3.0。
- `num_sectors`：划分扇区数量，default: 36。
- `cost_threshold`：代价阈值，default: 50。
- `robot_base_frame`：机器人基坐标系，default: "chassis"。
- `transform_tolerance`：查询 tf 超时时间，default: 0.5。
- `visualize`：是否启用可视化，default: false。

##### 功能描述

1. **transformToCostmapFrame**：将敌方位置转换到代价地图框架。
2. **generateCandidatePoints**：生成候选攻击点。
3. **filterFeasiblePoints**：过滤出可行的攻击点。
4. **selectBestPoint**：选择最佳攻击点。
5. **createAttackPose**：创建攻击姿态。
6. **createVisualizationMarkers**：创建可视化标记。

#### PubTwist

以 `geometry_msgs/msg/Twist` 的形式发布速度，用于控制底盘运动。

#### SendNav2Goal

创建 Client，以 `nav2_msgs/action/NavigateToPose` 的形式发送 Navigation2 目标点。

> [!CAUTION]
> BehaviorTree.ROS2 中存在 bug，导致继承自 [RosActionNode](https://github.com/BehaviorTree/BehaviorTree.ROS2/blob/cc31ea7b97947f1aac6e8c37df6cec379c84a7d9/behaviortree_ros2/include/behaviortree_ros2/bt_action_node.hpp#L80) 的节点无法被正确 halt，最终导致行为树被 shutdown。因此，下面提供了一个以 topic 代替 action 发布 goal_pose 的临时方案 `PubNav2Goal`，坏处是无法实时获取到 action 的 feedback 和 result。
>
> Related Issue:  [#18 Error when canceling action during halt()](https://github.com/BehaviorTree/BehaviorTree.ROS2/issues/18)

#### PubNav2Goal

以 `geometry_msgs/msg/pose_stamped` 的形式发布 Navigation2 目标点。

### 3.2 Condition

#### IsAttacked

通过 GlobalBlackboard 获取实时的 `pb_rm_interfaces::msg::RobotStatus` 类型数据，判断机器人是否受到攻击，并根据裁判系统装甲模块反馈的信息输出敌方可能的角度位置。该条件节点会根据输入端口的配置，检查以下几个条件：

- `key_port`：从 GlobalBlackboard 获取 `RobotStatus` 消息
- `gimbal_pitch`：输出固定的云台俯仰角度（0.0）
- `gimbal_yaw`：输出敌方可能的角度位置

如果检测到装甲板被击中，则返回 `SUCCESS`，并输出相应的云台角度；否则返回 `FAILURE`。

#### IsDetectEnemy

通过视觉模块判断是否感知到敌方。

- `armor_id`：预期的装甲 ID 列表。可以是多个数字，用 `;` 分隔
- `max_distance`：敌方目标的最大距离

如果视觉模块感知到的敌方在 `armor_id` 列表中，且距离小于 `max_distance`，则返回 SUCCESS，否则返回 FAILURE。

#### IsGameStatus

通过 GlobalBlackboard 获取实时的 `pb_rm_interfaces::msg::GameStatus` 类型数据，判断当前比赛状态是否在输入的时间范围内且处于预期的比赛阶段。该条件节点会根据输入端口的配置，检查以下几个条件：

- `key_port`：从 GlobalBlackboard 获取 `GameStatus` 消息
- `expected_game_progress`：预期的比赛阶段
- `min_remain_time`：最小剩余时间（秒）
- `max_remain_time`：最大剩余时间（秒）

如果比赛阶段和剩余时间都符合预期，则返回 `SUCCESS`，否则返回 `FAILURE`。

#### IsRfidDetected

读取 `pb_rm_interfaces::msg::RfidStatus` 的两段原始位图。
`key_port` 默认 `{@referee_rfidStatus}`，以下任意一个选中区域的状态位为 1 则成功：

- `supply_zone`：己方补给区，status bit 0。
- `r_highland_control_zone`：R 高地控制区，status bit 11。
- `b_highland_control_zone`：B 高地控制区，status bit 12。
- `central_control_zone`：中央控制区，status bit 13。

旧补给区 bit 19 和旧堡垒、重叠补给区端口不再使用。

#### IsHpValid / IsStatusOK

两者都读取 `pb_rm_interfaces::msg::GameRobotHP`，`key_port` 默认
`{@referee_allRobotHP}`。当前固件只填写己方机器人血量：掩码 bit 3 对应 red_7_hp，
bit 7 对应 blue_7_hp，仅一侧有效时确定本车哨兵血量。
`IsHpValid` 检查本车血量是否有有效数据；`IsStatusOK` 检查有效血量是否达到 `hp_min`。
有效位为 0 的数值是缺失，不能按零血量处理。缺失时走等待分支；有效的零血量则参与阈值判断。
当前五种裁判包没有枪口热量或剩余弹量，因此移除 `heat_max`、`ammo_min` 端口和参数。
`IsAttacked` 仍是旧 RobotStatus 的历史节点，当前五包不能提供装甲受击原因和编号，
不在比赛树启用，也不把普通掉血转换成装甲受击。旧 dev_rm 中的受击测试需要另有真实伤害数据。

`GameStatus` 剩余时间字段使用 `stage_remain_time_s`，比赛阶段仍为 0..5。
场地和增益原始数据继续进入黑板，本次不新增占点或增益决策。
五种裁判消息中的 timestamp_ms 保留主控毫秒计数，不用于新增校时或超时规则。


## RMUL 2027 固定点位比赛树

比赛入口为 `rmul_2027`，树持续运行直到失败或客户端取消。所有比赛选择均写在
`behavior_trees/rmul_2027.xml`，服务器只订阅消息、初始化全局黑板和下发参数。
使用 `IsHpValid`、`IsGameStatus`、`IsStatusOK`、`IsRfidDetected` 和 `PubNav2Goal`；
不新增取消导航节点，不修改裁判模拟发布程序或下位机姿态控制。

- 比赛未进行时不发布导航目标，向原导航平移输入发布零速度。已有 Nav2 目标不会因停止发布而自动取消；
  这保持原 PB 的发布方式，并不承诺比赛结束时已经取消所有旧导航任务。
- 首次正常出发执行已有过洞子树；开始前记为已使用。穿越失败退回成功后仍算用过，后续全部普通导航。
- 过洞进行期间不被低血量改派补给；出洞或退回、恢复普通姿态后，下一轮再检查自身状态。
- 机构、退回、地图确认失败直接结束任务，不被持续循环强制变成成功。
- 普通往返发布中央点或补给点；补给 RFID 确认进入后不再发布补给目标，等待恢复。
  旧导航仍可继续走到区内固定点，因此补给目标必须放在补给区内部。
- 回补给条件与恢复条件分别设置；已经进入补给流程时，必须满足恢复条件才再次去中央。
- 未收到血量或 RFID，或本车哨兵血量有效位缺失时先等待，不把缺失当成低血量。
- 比赛记忆保存在全局黑板：`match_first_departure_pending`、`match_resupplying`。
  重新发送执行命令不重置；观察到新的准备阶段才重置。
  服务进程重启不保留这些内存值，不能把程序重启当作同场比赛的可靠续跑。
- 洞内取消或比赛阶段变化时不自动展开，也不自动接普通目标。
  不设置过洞未完成的跨任务锁定；取消或失败后重新发送任务可继续按比赛状态和自身状态选路，
  已使用的首次过洞机会不会恢复，后续使用普通导航。

参数仍集中在统一 `config/simulation/nav2_params.yaml` 的行为服务器段：

~~~yaml
navigation_task:
  enabled: true
  use_tunnel: true
  tunnel_id: own_tunnel
  goal: "0.0;0.0;0.0"          # 中央抢占区中心 x;y;yaw
  supply_pose: "-4.75;3.0;0.0"  # 蓝色出生／补给区中心，也是仿真初始平面位姿
match_navigation:
  game_progress: 4
  preparation_progress: 1
  min_remain_time: 0
  max_remain_time: 420
  return:
    hp_min: 200
  recover:
    hp_min: 350
~~~

当前按 RMUL 2027 三维场地与配套 map 的坐标，中央抢占点设为 (0.0, 0.0)，
蓝色出生／补给区中心设为 (-4.75, 3.0)，两个点的 yaw 均为 0 rad。
仿真器 `config/gz_world.yaml` 的出生 x/y/yaw 与补给点同步；z 保持模型原接地高度。
这只设置 Gazebo 出生位置和行为树目标，不会自动发布定位初始位姿；RViz 初始化定位时，
应把机器人放在同一蓝色中心位置，初始朝向沿 map 的 +X。补给 RFID 仍需由裁判数据确认。
如果清空必需点位，服务器仍会拒绝任务，防止误用空坐标。
当前血量阈值保持原值：低于 200 返回补给，达到 350 恢复出发。恢复阈值不低于返航阈值。
中央 RFID 不承担到点判定，普通导航继续使用 Nav2 自己的到点逻辑。

标定当前 map 下的两个固定点：

1. 固定当前地图和定位启动参数，先初始化定位，确认 RViz 中机器人与墙体、洞口吻合。
   `map` 是导航地图坐标，不直接抄 Gazebo 世界坐标或旧 PB 点位。
2. 在 RViz 设置 Fixed Frame 为 `map`。添加内置 `Publish Point` 工具，
   将工具 Topic 明确设为 `/hnu2027_sentry/clicked_point`。
3. 在另一个终端加载 ROS 和工作空间，执行：

   ~~~bash
   ros2 topic echo /hnu2027_sentry/clicked_point
   ~~~

   用 Publish Point 点击中央驻守点、补给区内点，记录 `point.x`、`point.y`。
   这个工具只发布选点，不发送导航目标。朝向先填 `0.0`，当前全向导航不依靠固定 yaw 到点。
4. 分别填入 `navigation_task.goal: "x;y;0.0"` 与 `supply_pose: "x;y;0.0"`。
   选的是导航参考点的目标位置，需要给整车碰撞轮廓及到点容差留余量；
   补给点还需到位后用实际 `referee/rfid_status` 验证处于己方补给区。
5. 更新安装配置并重启导航，先单独验证两个点均可达、补给 RFID 正确，再执行比赛树。
   地图原点或方向改变后重新标定；仅定位初值修正不应随意改地图点位。
   若地图原点或方向改变，还需同步核对洞前/洞后点、洞道开关区域及洞顶过滤区域，不能只改两个目标点。

~~~bash
ros2 action send_goal /hnu2027_sentry/pb2025_sentry_behavior \
  btcpp_ros2_interfaces/action/ExecuteTree \
  "{target_tree: rmul_2027, payload: ''}" --feedback
~~~

### 单次过洞验收入口

`navigate_once_2027` 保留原一次性流程，仅需设置已标定的 `navigation_task.goal`，
不依赖裁判消息，执行完返回成功或失败。用于分别测试机构与过洞，不重置比赛记忆。

~~~bash
ros2 action send_goal /hnu2027_sentry/pb2025_sentry_behavior \
  btcpp_ros2_interfaces/action/ExecuteTree \
  "{target_tree: navigate_once_2027, payload: ''}" --feedback
~~~

## RMUL 2027 仿真过洞任务

当前新增任务沿用原行为服务器、插件注册和 NavigateToPose 单点导航链路。
单次验收入口归档在 behavior_trees/rmul_2027.xml，过洞子树在
behavior_trees/navigate_via_tunnel.xml；Nav2 内部过洞导航树归档在导航
bringup 包的 behavior_trees/navigate_to_pose_tunnel.xml。

通过仿真导航入口启用：

~~~bash
ros2 launch pb2025_nav_bringup rm_navigation_simulation_launch.py use_behavior_tree:=true
~~~

仿真器仍需按原方式运行。行为服务器与客户端从导航入口传入的同一份
config/simulation/nav2_params.yaml 读取各自参数段，支持原命名空间和仿真时钟。
navigation_task.use_tunnel 选择过洞或普通路线，tunnel_id 选择 own_tunnel /
enemy_tunnel，goal 为最终目标。客户端 repeat=false；比赛入口持续运行，单次验收入口执行完毕不自动重发。
只启动服务器等待外部决策下发任务时，设置 start_default_client:=false。
行为包独立启动的默认参数仍供原有任务使用；2027 仿真任务需传入统一导航参数。

使用 PublishPostureCmd、PublishTunnelGate、PublishSpeedLimit 三个动作插件。
姿态动作向 robot_base/posture_cmd 发布 NORMAL 或 TUNNEL 请求，
等待对应 tid 的新鲜 posture_state，并按本次请求检查 TUNNEL_READY 或 NORMAL_READY。
等待期间只持续发布零平移速度；小陀螺开关、大 yaw 归中和折叠由仿真云台控制器执行。
开关动作调用已有全局、局部洞道服务，等待各自 applied_revision 生效；
开放请求未完成时尝试关闭两侧地图中的同一洞道，再返回失败。
限速发布到 Nav2 speed_limit，只有显式发送 0 才解除，取消时不会自动解除。

主流程：关闭两条洞道 → 到入口等待点 → 请求过洞姿态并保持零平移 → 限速 → 开洞
→ 单点导航到出口外展开点 → 停车关洞 → 请求普通姿态并保持零平移
→ 解除限速 → 导航到最终目标。
穿越被导航服务器中止时，只尝试一次单点导航返回入口；返回成功后关洞、展开、
解除限速，再用原导航绕行。返回失败、机构故障或地图状态不确定时停车并报告失败。
任务取消或导航被取消均不启动退回或绕行，不自动展开。
机构已接收的姿态请求由仿真底座继续执行；取消不会发送普通姿态或中途保持指令。

过洞 Nav2 树保留规划失败清图重试一次、正常重规划和跟踪；跟踪失败直接上报，不进行整体重试或独立 BackUp，
避免其独立速度绕过控制器限速；IsPathInRegion 阻止规划器在穿越阶段绕出洞道范围。
该条件属于 Nav2 BT3 插件，与上层行为包的 BT4 插件分别构建、加载。
路径活动范围归属 bt_navigator.IsPathInRegion，入口/出口点归属行为服务器参数。
现有洞前/洞后点仍为默认仿真方向的配置；中央与补给目标已按当前场地中心填写，换图或反向过洞需单独核对点位与入口、出口配置。
等待点距洞道边缘保留机器人半径和原导航目标容差余量。

验证包含真实行为服务器/XML 的流程测试、真实 Nav2 导航器加载两层导航树的测试，
以及 fake 速度缓存停车回归。流程测试中的导航、机构和地图端使用受控 ROS 测试接口；
它不代替完整 Gazebo 场景中的动态障碍与物理过洞联调。

### 过洞动作的发布与反馈父类

`PublishPostureCmd` 和 `PublishTunnelGate` 共用 `RosTopicPubFeedbackActionNode`。
父类管理发布、反馈缓存和超时，两个子类分别判断机构状态和两张地图的生效状态。
姿态命令使用 `robot_base/posture_cmd`，反馈使用 `robot_base/posture_state`。
请求保留 `tid`、`command`；反馈仅包含 `stamp`、`tid`、`state`、`error_code`。
请求类型由上位机自行记录；电机反馈有效性由下位机内部检查。
洞道命令使用 `tunnel_gate/cmd`，全局和局部图层订阅同一命令；只有两者反馈的
`request_id`、`applied_request_id` 都匹配本次命令且地图已生效，动作才成功。
接口由顶层 `nav2_params.yaml` 下发，不使用单独的过洞参数文件。

### 裁判协议适配验证

`test_referee_conditions` 验证缺失/有效零血量、红蓝本车血量、阈值边界、RFID 新位号和比赛阶段。
`test_match_workflow` 用当前 GameRobotHP/RfidStatus 消息验证比赛门控、补给恢复、无有效血量等待，
并回归既有机构、过洞、取消和比赛记忆流程；不再发布伪造的热量或弹量。
实车总参数默认 rmul_2025，仿真统一参数默认 rmul_2027；本次同步其节点接口，不切换默认入口。
裁判 USB、ROS 消息和使用它们的节点需一起重新编译；仅替换其中一端不能混用新旧字段。
