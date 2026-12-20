# 本地验证记录

日期：2026-12-14。所有执行均在Windows宿主的Ubuntu 22.04 WSL，
本文件记录迁移前的本地阶段；其后已按用户授权完成实机迁移。
新增实机结果见DEPLOYMENT_VERIFICATION.md。

## 结果

完整Release构建通过，包括imu_view、capture_handeye、calibrate_handeye_robust及测试入口。
4项CTest全部通过：

| 测试 | 结果 |
|---|---|
| legacy_protocol_and_pose | 通过，旧串口协议、q、时钟与稳定窗口兼容 |
| ros_clock_and_schema | 通过，ROS/steady映射、过期/未来/重复/回退/跳变/断流和schema3 |
| ros_pose_subscription | 通过，真实Humble消息与DDS，header保留、无效数据、源冲突、无控制发布者 |
| synthetic_handeye | 通过，24组合成棋盘格+ROS schema3的实际外参恢复 |

合成外参恢复约0.006°旋转误差、1.09mm平移误差。
仅为软件夹具结果，不是当前机器人实际标定精度。
测试总运行约10.19秒。采集与查看入口help执行通过。

## 依赖与隔离

GCC 11.4、OpenCV C++ 4.5.4、ROS2 Humble rclcpp 16.0.19，
pb_rm_interfaces使用小电脑现有安装的1.0.0接口，只读取得其编译依赖。
本机WSL最初没有完整ROS环境，因此依赖快照保存在.verification，
ROS中间件缺失的tinyxml2运行库也仅复制到该本地验证目录。
没有修改Windows或小电脑的自瞄工作区或消息定义。

测试设置ROS_LOCALHOST_ONLY=1、ROS_DOMAIN_ID=223。
合成发布者只在本机测试域发送姿态，不向机器人发布控制指令。
原ROS包的运行程序没有在远端启动。

为避免Windows挂载盘头文件访问速度影响，最终使用WSL原生临时目录的源码镜像构建。
镜像来自Windows源码归档；交付的C/C++、配置及测试源文件已与该归档逐字节比对。
本机依赖、临时镜像和构建缓存不进入源码交付包。

## 边界

本地阶段没有进行真实相机取图、C板ROS接收或外参实机验证。
迁移后的真实相机与ROS接收结果已另记在DEPLOYMENT_VERIFICATION.md；真实外参尚未标定。
可选Python launch编排入口已做语法检查，未启动实际通信桥或GUI来验证编排。
本机Python launch依赖不完整，额外导入检查因缺lark而未完成；
这不影响已通过的C++ROS接收及求解测试，实机launch路径仍须在现有完整ROS环境确认。

## 常规复现命令（在已有ROS环境）

    source /opt/ros/humble/setup.bash
    source /home/robomaster/version2/HNU2027_sentry_ws/install/setup.bash
    cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
    cmake --build build -j4
    ctest --test-dir build --output-on-failure

合成图像测试另需Python numpy、cv2、PyYAML。
Windows本次保留的原始测试日志在.verification/results/LastTest.log，
该机器相关目录不进入迁移包。仅离线求解也支持关闭HAND_EYE_WITH_ROS2。
