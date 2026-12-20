# ROS版迁移与实机验证记录

日期：2026-12-14（北京时间）。用户授权“迁移试试吧”，暂停后再次授权继续迁移。

## 位置与范围

- Windows源码：F:\sentry\SHARK_handeye_calib_sentry_ros。
- 小电脑：172.23.13.85，robomaster，/home/robomaster/SHARK_handeye_calib_sentry_ros。
- 原serial目录与原自瞄、电控、ROS通信桥和消息定义未改动。
- 实测只运行原通信桥、ROS姿态查看工具和本标定相机预览，没有启动整套自瞄或导航。
- 通信桥仍保留原本的导航心跳行为；用户已知情并说明当前没有底盘。

初次传输源码包SHA256为
b5ade4c62883f4d09d1bb24c604617b9b93afade76cd5daf7aa44c307800965a。
小电脑MIGRATION_FROM_WINDOWS.json保留首次迁移来源；后续SDK修正与文档已同步。
当前Windows交付源码包的校验以SOURCE_PACKAGE.sha256为准。

## 编译与测试

在小电脑加载ROS2 Humble与现有工作区install/setup.bash后，全部目标编译成功。
4项CTest全部通过，总计约9.53秒：legacy_protocol_and_pose、ros_clock_and_schema、
ros_pose_subscription、synthetic_handeye。
24组合成棋盘格的外参恢复误差约0.006°、1.09mm，仅代表软件夹具结果。
可选launch入口在小电脑完整Python环境构造通过，start_bridge两种分支均检查。
本轮实机桥和预览分开启动，尚未以统一launch执行整套启停。

## ROS真实数据

链路：C板/dev/ttyACM0 → 原standard_robot_pp_ros2 → /serial/auto_aim → 标定程序。
消息类型pb_rm_interfaces/msg/AutoAimData，frame_id要求gimbal_pitch_odom。
测试ROS_DOMAIN_ID=0、ROS_LOCALHOST_ONLY=1，使用真实系统时钟。

继续迁移后的独立imu_view实测约41.74～41.83Hz，发布者1个。
消息回调时年龄约0.13～0.29ms；查看时姿态年龄约13～23ms。
无invalid、stale、future或duplicate，q原始范数约1。
header为原通信桥解包发布时刻，MCU采样时间和CRC仍标null/unavailable。

## 海康相机与预览

首次预览因加载自瞄安装目录携带的另一版SDK，MV_CC_EnumDevices报0x80000006。
仅修正本工具io/CMakeLists.txt中的SDK查找和运行绑定；未修改系统SDK或自瞄安装目录。
重新编译后ldd指向/opt/MVS/lib/64/libMvCameraControl.so，readelf确认DT_RPATH。

相机MV-CS020-10UC成功打开，实际图像1624×1240，OffsetX/Y=0，rotation=0。
图形桌面DISPLAY=:0已出现capture_handeye窗口（预览812×620）。
第一次预览正常退出：接收745条、接受745条、saved=0、invalid/stale=0、reference_lost=false。
随后重开预览批次assets/ros_preview_20261214_221034；运行进程记录保存在
小电脑RUNTIME_PROCESSES_RESUMED.json，PID只是当次运行信息，不是永久启动配置。

日志出现OpenCV OpenCL缓存CL_INVALID_BINARY提示；该提示后仍出图并正常运行、退出，
没有观察到由它导致的采集异常。未因此修改全局OpenCL配置或其他程序环境。

## 日志与使用边界

小电脑ROS目录内：

- logs/imu_view_migration_resume.log：实际姿态查看输出。
- logs/capture_migration_resume.log：首个成功预览和正常退出统计。
- logs/capture_migration_preview.log：后续预览。
- build/Testing/Temporary/LastTest.log：实机4项测试记录。
- assets/ros_preview_20261214_220913/capture_summary.json：745条接受统计。

Windows的.verification/migration_results留有读取的实机日志副本，不进入源码压缩包。
本轮未保存正式棋盘格样本、未求解真实外参，也没有把attitude.verified改成true。
正式标定须另建空目录、完成姿态约定人工核验并采集足够棋盘格与姿态配对。
按s仅在质量检查通过时保存，q/ESC退出预览；退出预览不会自动停止独立启动的通信桥。
