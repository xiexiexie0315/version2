# 洞道禁行图层：统一导航参数

TunnelGateLayer 在原代价地图中添加策略禁行，不新增管理节点，不修改原 Theta*、
PB 全向 PID 控制器，也不发布运动指令。全局与局部地图各加载同一个插件。

## 配置归属和传递

统一仿真参数文件：
/home/robomaster/version2/HNU2027_sentry_ws/src/pb2025_sentry_nav/pb2025_nav_bringup/config/simulation/nav2_params.yaml

在以下两段分别填写：
- global_costmap.global_costmap.ros__parameters.tunnel_gate_layer
- local_costmap.local_costmap.ros__parameters.tunnel_gate_layer

参数为 plugin、enabled、frame_id、default_open、max_transform_age、tunnel_ids，
以及每个洞道的 own_tunnel.polygon_xy / enemy_tunnel.polygon_xy。
polygon_xy 使用一维浮点数组 x1,y1,x2,y2,...，至少三个顶点。
它们直接作为 ROS 参数下发，模块不再自行读取另一个 YAML 文件。

启动保留原来的单一入口：
rm_navigation_simulation_launch.py → bringup_launch.py → navigation_launch.py → Nav2。
Launch 只向下传递 params_file，处理话题占位符、命名空间、use_sim_time 等。
更换地图或场地时，应选择与之匹配的完整 params_file；
不会再由启动文件自动选择两份独立的场地配置。

当前默认场地 rmul_2027_3v3、默认命名空间 hnu2027_sentry 保持不变。
地图与定位点云在 pb2025_nav_bringup/map/simulation 和 pcd/simulation。
仿真几何没有复制到实车统一参数中；实车功能保持未接入。
enabled 默认 false；选用的仿真参数中显式设置 true。
启动后按 default_open 初始化，当前为 false。
非法 ID、参数类型、重复/退化/自交/非凸多边形或非有限坐标会明确报错。

## 行为和角色

图层顺序：static_layer → intensity_voxel_layer → tunnel_gate_layer → inflation_layer。
关闭时标记与多边形相交的栅格；打开时只撤销本层禁行，不写自由空间覆盖真实障碍。
每次地图更新覆盖旧、新区域，原分层机制重新合成代价并刷新后续膨胀层。

own_tunnel / enemy_tunnel 是开局地图角色，不是红蓝方：
当前出生点 (-4.0,3.5)，我方洞中心 (-2.5,3.5)，敌方洞中心 (2.5,-3.5)。
角色在一局中固定。镜像出生时需统一地图初始化，或在统一参数中交换角色几何。
没有自动判断出生侧；旧 HNU 任务程序及旧 point_task.yaml 的协议 ID 未修改。

局部地图通过 map/odom TF 转换。
变换缺失、无效或超过 max_transform_age 时，保留上次投影的禁行，
标记图层不新鲜，不报告请求已经生效。
普通清图保留所选开关策略；节点重启按 default_open 初始化。

## 开关接口和地图生效确认

默认命名空间下的服务：

~~~text
/hnu2027_sentry/global_costmap/tunnel_gate/set_state
/hnu2027_sentry/local_costmap/tunnel_gate/set_state
~~~

类型 pb_rm_interfaces/srv/SetTunnelGate，输入 tunnel_id 和 open。例如：

~~~bash
ros2 service call /hnu2027_sentry/global_costmap/tunnel_gate/set_state pb_rm_interfaces/srv/SetTunnelGate "{tunnel_id: own_tunnel, open: true}"
ros2 service call /hnu2027_sentry/local_costmap/tunnel_gate/set_state pb_rm_interfaces/srv/SetTunnelGate "{tunnel_id: own_tunnel, open: true}"
~~~

open: false 关闭，enemy_tunnel 控制另一侧。
服务的 accepted / revision 仅表示已接收请求。
同路径的 tunnel_gate/state 发布 TunnelGateState，应等待两张地图各自
applied=true、open 为目标状态、applied_revision 等于各自返回的 revision。
状态在完整地图更新结束后发布，包括后续膨胀层；两张地图的 revision 无需相同。
折叠/展开和决策树尚未接入。

## 无运动验收

~~~bash
cd /home/robomaster/version2/HNU2027_sentry_ws
source install/setup.bash
python3 src/pb2025_sentry_nav/pb_nav2_plugins/test/check_tunnel_gate.py
~~~

脚本从同一份 nav2_params.yaml 读取完整图层参数，
在 localhost ROS 域 216 启动 map_server、planner_server、controller_server。
控制服务器仅承载真实局部地图，不提交 FollowPath / 导航运动目标，
不启动 Gazebo、串口或硬件。检查禁行/放行后的原单点 Theta* 路径、
真实地形障碍保留、清图、滚动地图、敌方洞独立开关和非法 ID。
