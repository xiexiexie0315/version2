# 哨兵相机—云台手眼标定：电控5A/02适配版

当前目录名：SHARK_handeye_calib_sentry（原SHARK_handeye_calib_0x72，已按要求改后缀）。
独立适配自SHARK_handeye_calib_0x72。接收sentary26.9-friction的USB CDC上报：
0x5A帧头、ID=0x02、46字节、CRC8+CRC16、wxyz四元数。
不依赖ROS，不启动自瞄，不发送运动/发射业务指令，不自动修改自瞄配置。
接收边界会把电控的q y/z、yaw/pitch及角速度从FRD转换到SP FLU；之后全部按SP口径处理。
`raw_q_wxyz`保留线路原值，`attitude_frame=sp_flu`；旧版本保存的数据不自动转换。

实物：相机、IMU和枪口固定在Pitch机构，底部Yaw带动整体；
棋盘格12×9格、30mm，即11×8个内角点。

- [新版使用教程](docs/新版使用教程.md)：编译、单独查看姿态、采图、求解、故障排查。
- [数据与协议说明](docs/数据与协议说明.md)：线路偏移、字段单位、时间戳和所有输出文件。
- [详细修改说明](docs/详细修改说明.md)：逐文件改动、与旧版差异、验证和恢复方法。

主要入口（工程根目录执行）：

    cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
    cmake --build build -j4
    ./build/imu_view
    ./build/capture_handeye --output-folder=assets/handeye_session_01
    ./build/calibrate_handeye_robust --input=assets/handeye_session_01

正式采集前，按教程核对相机ROI、图像方向、姿态坐标和验证状态。
三个验证项默认false，可以采集观察；诊断求解需显式允许，输出不会标为正式通过。

确认无误后把atitude改成true,标定采集测试后删除assets的session,或者启动时改末尾的session序号。
