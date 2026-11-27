# 已知洞顶过滤（第一步：地形感知）

原 registered_scan → terrain_analysis / terrain_analysis_ext → terrain_map 链路不变。
两个节点在下采样、地面估计之前，共用 TunnelCeilingFilterRos，移除已知顶板薄层内的点。
算法不读取车身尺寸、折叠状态、决策任务，不修改 Point-LIO 或定位使用的上游点云。

## 配置和启用

场地配置：
/home/robomaster/version2/HNU2027_sentry_ws/src/pb2025_sentry_nav/terrain_analysis/config/rmul_2027_3v3/ceiling_filter.yaml

当前使用原 RMUL 2027 3v3 世界坐标（world 与 map 原点一致）：
两块顶板中心分别为 (-2.50, 3.50)、(2.50, -3.50)，尺寸 0.30×0.80×0.02 m，
物理高度为 z=0.35～0.37 m。过滤高度加 5 mm 容差，横向各保留 1 cm 边带。
此配置不用于其他地图；实车使用前应核对地图坐标及高度。

洞道使用相对身份命名，不需要红蓝方信息：
own_tunnel 为我方出生侧洞道，enemy_tunnel 为对称另一侧洞道。
当前仿真出生点 (-4.0, 3.5)，因此两者中心分别为 (-2.5, 3.5)、(2.5, -3.5)。
角色在一局开始时确定，运行中不按机器人当前位置重新选择。
这份配置采用固定的初始地图约定，不包含自动出生侧判断。
若改为对称另一侧出生，应先统一地图初始化约定，或在启动前交换两项角色对应的几何。

在既有导航或整车启动命令后追加：

~~~bash
tunnel_config_file:=/home/robomaster/version2/HNU2027_sentry_ws/src/pb2025_sentry_nav/terrain_analysis/config/rmul_2027_3v3/ceiling_filter.yaml
~~~

默认路径为空，不过滤。配置中的 ceiling_filter.enabled: false 也可关闭。
frame_id 指定配置坐标系；tunnels 为列表，每项含唯一 id 及
ceiling.polygon（凸多边形，地图坐标，米）、min_z、max_z。
启动时校验配置，格式或几何错误会明确报错退出。修改配置后重启两个地形节点。

## 坐标和保留范围

每帧按点云时间查询“配置坐标系 ← 点云坐标系”的 TF，只转换匹配时的坐标。
输出点保留原坐标、intensity 和时间处理方式。
TF 缺失、时间不可用或变换无效时，保留整帧原点，不采用最新 TF 或单位变换误过滤。

仅在配置多边形和薄层高度范围同时匹配时过滤：
地面、薄层以下的杂物、侧壁下部、边带和区域外点继续走原算法。
同一薄层、同一位置上的未知物体与先验顶板仅凭几何无法区分；这是地图先验过滤，
不是实时洞口识别或净空测量。整体地形输出仍受原有地面估计与阈值影响。

## 验证

完成构建并 source install/setup.bash 后，可执行：

~~~bash
cd /home/robomaster/version2/HNU2027_sentry_ws
./build/terrain_analysis/test_tunnel_ceiling_filter
python3 src/pb2025_sentry_nav/terrain_analysis/test/check_tunnel_terrain_pipeline.py
~~~

端到端脚本只在本机隔离 ROS 域 214 中启动近远场地形节点，不启动导航、串口或机器人。
覆盖关闭过滤、我方洞、敌方洞、旋转平移后的 map/odom TF、TF 缺失。
检查实际 terrain_map、terrain_map_ext 中洞顶是否按预期处理，并保留地面、低矮障碍、
侧壁测试点和区域外悬空物。

本步不修改静态地图、TF 配置、规划、控制、折叠流程，也不删除旧 HNU 包。
