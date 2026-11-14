# 第三阶段：Nav2 与 HNU 自主过洞闭环

本包把普通导航、已有 HNU 感知/状态机、第一阶段协调器和第二阶段 Gazebo 下位机适配器接起来。
只提交洞后终点，机器人自行到洞前、退出小陀螺、归中对齐、折叠、穿越、展开归正，再恢复普通导航到终点。
自瞄算法仍走独立通路；这里验证云台模式交接和真实关节响应，不模拟目标识别或射击。

## 启动

在远程电脑 /home/robomaster/version2/HNU2027_sentry_ws 执行：

    source /opt/ros/humble/setup.bash
    colcon --log-base log_stage1 build --build-base build_stage1 --install-base install_stage1 --packages-up-to hnu2027_sentry_autonomy --symlink-install
    source install_stage1/setup.bash
    ros2 launch hnu2027_sentry_autonomy autonomous_tunnel.launch.py gui:=true use_rviz:=true

使用本机 VNC 桌面启动即可。SSH 启动图形窗口时使用已有桌面的 DISPLAY=:0、XAUTHORITY=/run/user/1000/gdm/Xauthority 和 XDG_RUNTIME_DIR=/run/user/1000，不需要 X 转发。

另开终端，source 同一环境后：

    ros2 run hnu2027_sentry_autonomy submit_tunnel_goal --domain-id 182 --x -1.2 --y 3.5

也可在本 launch 的 RViz 使用 2D Goal Pose，目标发到 /mission/goal。默认 ROS 域 182、IGN 分区 hnu_autonomy_sim；可通过 simulation_domain_id 和 ign_partition 改为隔离实例。
查看状态：

    ROS_DOMAIN_ID=182 ros2 topic echo /mission/status

当前只支持蓝方出生点通道的正 X 穿越：出生点 (-4,3.5)，洞前点 (-3.2,3.5)，洞中心 (-2.5,3.5)，洞后点约 (-1.8,3.559)。
目标应位于洞后，默认 (-1.2,3.5)。已在洞后时会拒绝再次从入口执行同一路线；重新演示请重启场景。
尚未实现任意洞口自动选路、红方或反向过洞。

## 信息流与完成条件

- Gazebo 原始里程计、关节和真实 GPU 激光 -> simulation_sensors -> TF、/scan、/tunnel/cloud。
- /scan + 原项目地图 -> AMCL；AMCL map->odom + 测量 odom->base_footprint -> 机器人地图位姿。
- Nav2（原有全向 PID 路径跟踪插件）-> /navigation/cmd_vel。
- HNU 点云检测 -> /tunnel/observation；HNU 状态机由 tunnel_mission_node 调用。
- Nav2 速度经过洞节点仲裁后发布到 `/cmd_vel`。
- `/tunnel/posture` 使用 `std_msgs/msg/UInt8`，`0` 展开，`1` 折叠。真机串口桥启用 `enable_tunnel_posture` 后以 `0x11` 单字节帧发送，固件需支持相同定义。普通底盘速度沿用 `0x01`。
- Nav2 到洞前后输出零速并发折叠，等待 `fold_wait_s` 后精对齐。确认完整出洞后停车并发展开，等待 `unfold_wait_s`，刷新代价地图后交回 Nav2。
- 对齐需要有效洞口观测。穿洞观测失效时停车，持续失效则中止，保持原姿态。过洞流程不依赖底盘速度或机构动作反馈。

真机接线时把 `fake_vel_transform.output_cmd_vel_topic` 设为 `/navigation/cmd_vel`，
由过洞节点唯一发布最终 `/cmd_vel`。小陀螺留在普通导航速度分支，
定位、TF 和 `fake_vel_transform` 节点全程运行。实测机构动作时间后配置两个等待参数。

## 仿真的测量边界

- AMCL 启动时仅提供一次已知出生位置初值；之后用实际激光定位，不连续注入 Gazebo 真值作为定位。
- base_footprint 表示平面导航；base_link 保留测量的高度和姿态，激光/云台 TF 随实际关节变化。
- 点云历史以 1cm 体素保留实际量到的洞口几何；障碍检查使用当前帧。旧几何不代表当前无障碍，当前数据稀疏/丢失不能假定通行。
- 穿越中观测短暂丢失立即禁止运动。观测持续丢失或检测到危险时进入失败处理，有原导航目标时尝试恢复绕行。
- 使用原始机器人旋转折叠关节和碰撞几何。展开旋转包络半径约 0.374m；折叠高度约 0.223m、宽约 0.646m，折叠后左右不对称，所以过洞中心线偏移约 0.059m。
- 原场地 CAD 显示网格与物理碰撞网格存在差异，且导出场景缺少出生区域地板。本包生成临时场景，补充物理地板，不修改原场景/机器人文件。
- 默认 lidar_geometry:=collision：激光读取原物理碰撞几何的可见代理，使传感器和物理障碍一致；GUI 可能出现灰色代理覆盖。lidar_geometry:=visual 使用原 CAD 外观网格，可能因额外可见横杆拒绝通行。当前通过测试代表碰撞几何基线，不能据此宣称 CAD 外观和实地完全一致。
- 底盘仍是理想速度执行模型，未验证真实轮胎打滑、电机 PID、惯性、小陀螺扰动或串口延时；这些需要后续硬件在环/实车标定。

## 自动验收

    ros2 run hnu2027_sentry_autonomy validate_autonomy

在独立 ROS 域/IGN 分区启动两次完整场景，提交最终目标，不直接注入阶段：
1. 正常路线：检查所有过洞阶段、恢复小陀螺、最终停止展开，以及 Gazebo 原始位置到目标误差 < 0.15m。
2. 布置实体障碍，检查精对齐超时后停车中止，保持折叠。

每次日志和 JSON 报告写入独立 /tmp/hnu_autonomy_validation_*；程序仅清理自己启动的进程。
可加 --gui 查看验收场景。人为中断或失败应查看 summary.json 和对应 runtime/goal 日志。

    colcon --log-base log_stage1 test --build-base build_stage1 --install-base install_stage1 --packages-select hnu_tunnel_core hnu_tunnel_controller hnu_tunnel_perception hnu2027_sentry_autonomy hnu_gazebo_adapter hnu2027_sentry_description hnu2027_sentry_simulation hnu2027_sentry_bringup hnu_sentry_interfaces
    colcon test-result --test-result-base build_stage1

单元测试覆盖物理几何、传感器坐标、自体过滤、感知有效性和当前障碍检查、状态机恢复/超时、协调器模式与反馈门控。

## 本轮验收记录（2026-11-07）

11 个依赖包构建成功；相关测试 95 项通过，0 失败。
自动双场景验收报告：/tmp/hnu_autonomy_validation_6r0yllga/summary.json。
正常路线原始 Gazebo 终点 (-1.23352,3.50852)，距目标 0.03459m，速度为零、折叠关节约 0。
障碍路线在折叠前以 unsafe_before_fold 中止，实际位置 (-3.23024,3.58059)，速度为零、保持展开、未进入穿越。
上述结果限定于本 README 说明的碰撞几何和理想底盘仿真，不代表实车完成验收。

## 上层点位任务

比赛点位和路线通过现有的行为树 Action 选择。部署前，按同一张地图核对以下配置。

- 决策服务的 \`pb2025_sentry_behavior/params/point_task.yaml\` 配置初始点、中心点和洞口 ID。文件中的坐标是蓝方地图示例值，赛场点位应实测填写。
- \`config/tunnel_mission.yaml\` 配置洞道中心、朝向、两端等待位置和禁行区域。等待位置应在洞外并为展开后的车身留足空间。感知节点的洞口 ID、中心和轴向须与该配置一致。
- 比赛 Nav2 的全局代价地图须启用 \`KeepoutFilter\`，订阅 \`/tunnel/keepout_info\`。可参考本包 \`config/nav2.yaml\`。HNU 从 \`/map\` 生成并持续保留禁行掩膜。底盘仍由 HNU 的速度协调器统一接收 Nav2 和过洞速度。
- 比赛配置将 \`tunnel_mission.enable_legacy_mission_goal\` 设为 \`false\`，点位任务统一通过决策 Action 提交。等待 \`/tunnel/navigation_ready\` 报告 \`true\` 后再发任务。

在已有定位、Nav2、速度协调器、感知及底盘反馈的 ROS 栈上，启动 HNU 任务节点和点位决策服务。已有 HNU 任务节点时，应使用同一实例，避免重复启动。

\`\`\`bash
ros2 launch hnu2027_sentry_autonomy point_task.launch.py
\`\`\`

可通过 \`tunnel_params:=\` 和 \`decision_params:=\` 传入现场配置。该入口同时关闭旧的自动任务客户端和 \`/mission/goal\` 入口。

上层向 \`pb2025_sentry_behavior\` Action 发送 \`target_tree: rmul_2027\`，并选择以下 payload。

| Payload | 动作 |
| --- | --- |
| \`occupy bypass\` | 绕行到中心点 |
| \`occupy tunnel\` | 正向过洞后导航到中心点 |
| \`retreat bypass\` | 绕行回初始点 |
| \`retreat tunnel\` | 反向过洞后导航回初始点 |

示例命令（会发出移动任务）。

\`\`\`bash
ros2 action send_goal /pb2025_sentry_behavior btcpp_ros2_interfaces/action/ExecuteTree \
  "{target_tree: rmul_2027, payload: 'occupy bypass'}"
\`\`\`

过洞任务可在 payload 末尾加 \`fallback_bypass\`，授权 HNU 确认安全交接后由 Nav2 绕行到原终点。换任务时，上层先取消当前 Action，等待结束及新的 \`/tunnel/navigation_ready: true\`，再发下一条。过洞期间如果无法安全恢复，HNU 保持停车并停止放行 Nav2。

不启动机器人或 Gazebo 的决策树集成测试，从已编译的工作空间执行以下命令。请使用空闲的 ROS 域。

\`\`\`bash
ROS_DOMAIN_ID=187 python3 src/pb2025_sentry_behavior/test/test_point_task.py
\`\`\`
