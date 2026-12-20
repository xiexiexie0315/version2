# SHARK_handeye_calib_sentry_ros

从小电脑172.23.13.85的SHARK_handeye_calib_sentry_serial同步到Windows后复制生成。
只修改独立标定工具；未修改电控、自瞄或standard_robot_pp_ros2。
已按用户授权迁移到172.23.13.85的/home/robomaster/SHARK_handeye_calib_sentry_ros，
完成实机编译、4项测试、实际ROS姿态接收及海康相机预览。
实机检查结果与边界见[迁移验证记录](DEPLOYMENT_VERIFICATION.md)。

数据链路：

    C板USB → 原有standard_robot_pp_ros2 → /serial/auto_aim → 本标定程序
    海康相机 → 本标定程序 → 配对保存 → 离线求解外参

ROS版不打开C板串口，不发布导航、自瞄、姿态控制或开火指令。
相机仍由标定程序单独打开，因此采集前须退出占用相机的自瞄程序。

- [新版使用教程](docs/新版使用教程.md)
- [数据与协议说明](docs/数据与协议说明.md)
- [详细修改说明与同步记录](docs/详细修改说明.md)

主要入口（在小电脑ROS版目录运行）：

    source /opt/ros/humble/setup.bash
    source /home/robomaster/version2/HNU2027_sentry_ws/install/setup.bash
    cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
    cmake --build build -j4
    ./build/imu_view --topic /serial/auto_aim
    ./build/capture_handeye --pose-topic=/serial/auto_aim --output-folder=assets/handeye_ros_session_01
    ./build/calibrate_handeye_robust --input=assets/handeye_ros_session_01

先启动现有ROS通信桥，或按教程使用本目录的可选launch入口。
header.stamp记录通信桥解包发布侧的小电脑时间，不是MCU采样时间。
ROS版保存原始header时间、回调时间和换算后的单调时钟时间，MCU时间/CRC统计为null。
ROS接收边界会把q y/z、yaw/pitch及角速度从FRD转换到SP FLU；之后全部按SP口径处理。
`raw_q_wxyz`保留ROS原值，`attitude_frame=sp_flu`；旧版本保存的数据不自动转换。
仍采用停稳采集，不是曝光硬件同步。

棋盘格、内参、图像方向和采集质量门槛继承同步到的串口版：
12×9格、30mm，即11×8内角点。验证状态保持同步值，不自动改为true。

同目录assets/handeye_session_01是同步保留的串口历史数据。
ROS采集使用新的handeye_ros_session_*目录；不混写数据批次。
旧串口schema2数据仍可离线求解，新ROS数据使用schema3。

Windows串口快照：
F:\sentry\SHARK_handeye_calib_sentry_serial
Windows ROS版：
F:\sentry\SHARK_handeye_calib_sentry_ros
