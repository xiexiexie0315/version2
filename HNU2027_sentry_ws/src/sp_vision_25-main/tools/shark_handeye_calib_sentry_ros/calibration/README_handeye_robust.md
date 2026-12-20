# ROS版手眼标定入口

本目录是SHARK_handeye_calib_sentry_ros。
C板串口由现有standard_robot_pp_ros2管理，本标定程序订阅其AutoAimData，
不直接读取0x72或5A/02串口帧，不发布电控控制指令。

- [ROS使用教程](../docs/新版使用教程.md)
- [ROS字段和时间说明](../docs/数据与协议说明.md)
- [同步和修改记录](../docs/详细修改说明.md)

加载ROS和原工作区环境、启动现有通信桥后：

    ./build/imu_view --topic /serial/auto_aim
    ./build/capture_handeye --pose-topic=/serial/auto_aim --output-folder=assets/handeye_ros_session_01
    ./build/calibrate_handeye_robust --input=assets/handeye_ros_session_01

图像仍由本工具独占相机采集，header映射到单调时间轴后配对，仍须停稳拍摄。
MCU时间与CRC信息不在ROS消息中，不会伪造这些值。
本轮仅Windows开发与本机测试，未迁移到小电脑。
