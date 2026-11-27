# 洞道禁行图层（仿真阶段）

## 职责与配置

TunnelGateLayer 在原代价地图中添加策略禁行，不新增管理节点，不修改 Theta*、
PB 全向 PID 控制器，也不发布运动指令。全局与局部代价地图分别加载同一个插件。

图层顺序：static_layer → intensity_voxel_layer → tunnel_gate_layer → inflation_layer。
关闭时标记与多边形相交的所有栅格，避免仅按栅格中心判断产生缝隙。
打开时不写自由空间，仅撤销本层障碍；静态墙体、地形杂物、未知区域保持原有意义。
每次更新包含上次与本次区域，打开后由原分层机制重新合成区域及膨胀代价。

配置（只用于原 RMUL 2027 3v3 仿真地图）：
/home/robomaster/version2/HNU2027_sentry_ws/src/pb2025_sentry_nav/pb_nav2_plugins/config/tunnel_gate/simulation/rmul_2027_3v3_tunnel_gates.yaml

frame_id 为几何坐标系，default_open 为启动默认值，tunnels 中每项提供唯一 id 和
凸多边形 gate_polygon。顶点可顺时针或逆时针；重复、退化、自交、非凸及非有限坐标会报错。

命名与红蓝方无关：
当前仿真出生点 (-4.0, 3.5)，own_tunnel 对应 (-2.5, 3.5)，
enemy_tunnel 对应 (2.5, -3.5)。这采用固定开局地图初始化约定，不自动识别出生侧。
若从对称另一侧开始，应统一地图初始化或在启动前交换两项角色的几何。
角色在整局期间不根据当前位置改变。

此文件属于导航策略；terrain_analysis 包的 ceiling_filter.yaml 属于感知，两者独立。

## 启动入口

现有单机仿真导航入口 rm_navigation_simulation_launch.py 的默认场地现为
rmul_2027_3v3，默认命名空间为 hnu2027_sentry。
导航地图、定位点云已归档在 pb2025_nav_bringup/map/simulation 和 pcd/simulation，
不再需要旧 HNU 导航包提供这两项文件。

默认场地自动传入两个独立参数：
- tunnel_config_file：感知洞顶过滤配置。
- tunnel_gate_config_file：本插件的禁行配置。

选择其他 world 时，两个默认路径为空；空路径使对应功能不介入。
如手动指定配置，应确保其坐标与实际 map 对应。没有新增实车禁行配置。
启动后洞道默认关闭，需手动开关；折叠/展开及上层决策尚未接入。

## 开关接口与生效确认

以默认命名空间为例，全局与局部服务分别为：

~~~text
/hnu2027_sentry/global_costmap/tunnel_gate/set_state
/hnu2027_sentry/local_costmap/tunnel_gate/set_state
~~~

类型为 pb_rm_interfaces/srv/SetTunnelGate，输入 tunnel_id 和 open。
例如依次向两张地图请求打开我方洞：

~~~bash
ros2 service call /hnu2027_sentry/global_costmap/tunnel_gate/set_state pb_rm_interfaces/srv/SetTunnelGate "{tunnel_id: own_tunnel, open: true}"
ros2 service call /hnu2027_sentry/local_costmap/tunnel_gate/set_state pb_rm_interfaces/srv/SetTunnelGate "{tunnel_id: own_tunnel, open: true}"
~~~

open: false 关闭；enemy_tunnel 控制另一侧。
服务返回 accepted 和 revision 只表示请求已接收。
同一路径下的 tunnel_gate/state 发布 pb_rm_interfaces/msg/TunnelGateState：
应等待两张地图各自报告 applied=true、open 为目标状态、
applied_revision 等于各自服务返回的 revision。
状态在完整地图更新结束后发布（包含后续膨胀层），不同地图的 revision 不要求相同。

全局配置在 map 中；局部图层通过 map/odom TF 转换。
变换缺失、无效或超过 max_transform_age 时，保留上次投影的禁行，
标记图层不新鲜，且不报告请求已生效。
普通清图不改变开关策略；节点重启重新读取 default_open。

旧 HNU 过洞程序和旧 point_task.yaml 仍使用原协议 ID，本步不改它们；
新的角色名只用于新 PB 感知/禁行链路。

## 无运动验收

构建三个包并 source 后运行：

~~~bash
cd /home/robomaster/version2/HNU2027_sentry_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select pb_rm_interfaces pb_nav2_plugins pb2025_nav_bringup --symlink-install
source install/setup.bash
python3 src/pb2025_sentry_nav/pb_nav2_plugins/test/check_tunnel_gate.py
~~~

脚本在 localhost ROS 域 216 启动 map_server、planner_server、controller_server；
控制服务器仅用于承载真实局部代价地图，不提交 FollowPath 或导航运动目标，
不启动 Gazebo、串口或机器人驱动。
验证默认禁行、原单点 Theta* 绕行/穿洞、两地图生效确认、真实地形障碍保留、
重新关闭、清图、局部地图滚动、敌方洞独立开关和非法 ID。
这验证地图和规划效果，不等于整车已经完成仿真穿洞。
