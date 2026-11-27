# 已知洞顶过滤：统一导航参数

原 registered_scan → terrain_analysis / terrain_analysis_ext → terrain_map 链路不变。
两个地形节点在下采样、地面估计之前，共用 TunnelCeilingFilterRos，移除已知顶板薄层内的点。
过滤不读取车身尺寸、折叠状态或决策任务，不修改 Point-LIO、定位使用的上游点云。

## 唯一参数入口

仿真参数统一位于：
/home/robomaster/version2/HNU2027_sentry_ws/src/pb2025_sentry_nav/pb2025_nav_bringup/config/simulation/nav2_params.yaml

在 terrain_analysis.ros__parameters.ceiling_filter 和
terrain_analysis_ext.ros__parameters.ceiling_filter 下分别填写完整参数。
两个节点各自读取对应段落；不再传入独立文件路径，也不自行打开场地 YAML。

~~~yaml
ceiling_filter:
  enabled: true
  frame_id: map
  tunnel_ids: [own_tunnel, enemy_tunnel]
  own_tunnel:
    polygon_xy: [-2.65, 3.11, -2.35, 3.11, -2.35, 3.89, -2.65, 3.89]
    min_z: 0.345
    max_z: 0.375
  enemy_tunnel:
    polygon_xy: [2.35, -3.89, 2.65, -3.89, 2.65, -3.11, 2.35, -3.11]
    min_z: 0.345
    max_z: 0.375
~~~

polygon_xy 是一维浮点数组，按 x1,y1,x2,y2,... 排列，至少三个顶点。
核心算法接收配置对象并校验坐标、凸多边形、唯一 ID 和高度范围。
缺少必需几何、参数类型错误或非法配置会在启动时明确报错。
没有配置 ceiling_filter 时默认关闭；也可设置 enabled: false。
配置在启动时读取，修改后需要重启地形节点。

启动仍沿用原入口，仅使用统一 params_file：
rm_navigation_simulation_launch.py → bringup_launch.py → navigation_launch.py → 地形节点。
更换配置时，通过 params_file 指定另一份完整导航参数。
使用整车入口时，参数来自其所选的 node_params.yaml；没有加入感知段则保持默认关闭。
实车配置仍需后续按实际地图填写，本次没有复制仿真几何到实车参数中。

## 场地与坐标

当前仿真配置对应原 RMUL 2027 3v3 世界，world 与 map 原点一致。
两块顶板中心分别为 (-2.50, 3.50)、(2.50, -3.50)，尺寸 0.30×0.80×0.02 m，
物理高度 z=0.35～0.37 m，过滤高度保留 5 mm 容差，横向保留 1 cm 边带。
own_tunnel 对应当前我方开局出生位置 (-4.0, 3.5) 附近的洞；
enemy_tunnel 为对称另一侧。角色在整局期间保持固定，不读取红蓝方信息。
若镜像出生，应统一地图初始化约定，或在统一参数文件中交换对应角色几何。

按每帧点云时间查询“配置坐标系 ← 点云坐标系”变换，仅用于匹配。
TF 缺失、时间不可用或变换无效时保留原点，不以最新 TF 或单位变换误过滤。
仅排除多边形与高度薄层内的点；地面、低矮障碍、侧壁下部和区域外点继续走原算法。
同一位置、同一薄层内的未知物体无法仅凭几何与顶板区分；
这仍是已知地图几何过滤，不是实时洞口识别或净空测量。

## 验证

构建并 source 工作空间后：

~~~bash
cd /home/robomaster/version2/HNU2027_sentry_ws
./build/terrain_analysis/test_tunnel_ceiling_filter
python3 src/pb2025_sentry_nav/terrain_analysis/test/check_tunnel_terrain_pipeline.py
~~~

核心测试直接构造配置对象，不依赖文件解析。
端到端脚本读取统一 nav2_params.yaml 中两个地形节点的参数段，
在 localhost ROS 域 214 中只启动近场、远场地形节点。
覆盖关闭过滤、我方洞、敌方洞、旋转平移后的 map/odom TF、TF 缺失，
并检查地面、低矮障碍、侧壁测试点和区域外悬空物仍保留。
