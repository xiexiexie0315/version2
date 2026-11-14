# Gazebo 过洞适配器

由 hnu2027_tunnel_traversal 的 autonomous_tunnel.launch.py 启动。
订阅 `/cmd_vel` 和 `/tunnel/posture`，向 Gazebo 发布底盘速度和关节目标。
姿态值 0 为展开，1 为折叠。适配器使用仿真里程计和关节状态驱动模型。
