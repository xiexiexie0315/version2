# 新版使用教程

适用于本目录的5A/02版，电控为sentary26.9-friction。本次未修改自瞄或电控代码。

## 1. 目标和准备

外参表示：相机坐标中的点，怎样变换到云台坐标。
最终输出旋转R_camera2gimbal、平移t_camera2gimbal（米），以及使用的R_gimbal2imubody。

已确认：棋盘格12列×9行格子、格长30mm，因此内角点填11列×8行。
相机、IMU和枪口固定在Pitch上，底部Yaw带动整组机构。
采集期间底座位置固定、棋盘格固定，只改变Yaw和Pitch后停稳拍照。
算法采用近似固定原点纯旋转模型；明显的轴间偏置、机构平移和松动可能导致残差过大，
不能通过改通信协议消除这种物理模型误差。

数据路径：电控姿态 → USB串口 → 本工具解包 → 照片+四元数 → 离线求解。
不需要启动ROS、自瞄、导航或发射程序。

## 2. 在小电脑部署独立目录

Windows源码：F:\sentry\SHARK_handeye_calib_sentry。
建议复制到小电脑 /home/robomaster/SHARK_handeye_calib_sentry。
可用本目录提供的SHARK_handeye_calib_sentry_source.zip源码压缩包；
也可用SFTP/文件管理器复制calibration、configs、io、tools、tests、docs、
CMakeLists.txt和README.md；不要把本机build目录当成小电脑可用的构建结果。

Windows PowerShell登录：

    ssh robomaster@192.168.43.212

本次没有自动复制或启动小电脑工程。单纯SSH可查看姿态；
采集窗口要在小电脑图形桌面或NoMachine远程桌面的终端启动。

## 3. 编译

在小电脑上进入工程根目录：

    cd /home/robomaster/SHARK_handeye_calib_sentry
    cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
    cmake --build build -j4

按需安装Ubuntu开发依赖：

    sudo apt install build-essential cmake pkg-config libeigen3-dev libyaml-cpp-dev nlohmann-json3-dev libopencv-dev libfmt-dev libspdlog-dev libusb-1.0-0-dev

海康采集另需正确安装MVS SDK。CMake查找系统SDK路径，或使用本目录匹配架构的海康库。
运行提示海康动态库缺失时，检查SDK安装、库路径和：

    ldd build/capture_handeye

不再强制链接MindVision、ROS、sp_msgs、OpenVINO、CAN或云台控制模块。

只查看姿态，不需要相机SDK/OpenCV：

    cmake -S . -B build-imu -DHAND_EYE_BUILD_CAMERA=OFF -DHAND_EYE_BUILD_SOLVER=OFF
    cmake --build build-imu --target imu_view -j4

## 4. 第一次只查看姿态

给C板正常供电，用USB数据线连接小电脑。
查看时保持遥控失能或已有机械安全状态；工具不发送运动指令。
退出占用串口的通信桥、旧标定程序，不要两个进程同时读取同一设备。

    ls -l /dev/ttyACM*
    ls -l /dev/serial/by-id/
    fuser /dev/ttyACM0

可能实际是ACM1。fuser有进程号时先确认是什么程序，再正常退出，不要盲目杀全部ROS进程。
没有设备节点时，先检查供电、USB线、插口，暂时与ROS无关。

    ./build/imu_view

临时指定端口：

    ./build/imu_view --port /dev/ttyACM1

查看5秒后退出：

    ./build/imu_view --duration 5

默认端口来自configs/calibration_session.yaml的transport.port。
每约0.5秒打印：
- rate：按非重复MCU时间戳统计的接收频率，设计约50Hz，实际以显示为准。
- ok：合法姿态帧数；other：跳过的其他合法业务帧数。
- crc8/crc16、bad_len、bad_payload：错误计数。
- q_wxyz：接收边界转换到SP FLU后的归一化姿态四元数；raw_norm：原始四元数模长，应接近1。
- ZYX_from_q_deg：由四元数换算的观察用角度，不用于重建姿态。
- yaw/pitch_deg：电控角度取反为SP FLU后换算成度。
- yaw/pitch_vel_rad_s：SP FLU角速度；bullet_speed_m_s：弹速，0是合法值。
- age：最近一个非重复姿态包的主机接收年龄，超过100ms标STALE。

Ctrl+C退出。限时结束时没有新鲜姿态，程序返回非零。
USB的DTR/RTS线路控制会设置为true，但不发送协议业务字节。

四元数无需凭直觉解释四个数；先观察角度，左右转看yaw、抬头低头看pitch。
弧度乘57.2958得到度。静止时看漂移和稳定性。
正负号按当前电控与自瞄定义确认，不能套旧0x72手册的Pitch/Roll负号。

## 5. 配置文件核对

### configs/calibration.yaml：相机、内参、棋盘格

已填写checkerboard、11×8内角点、30mm。
内参复制自选定自瞄包2026-12-13配置，图像1624×1240，焦距约1838。
这代表来源对齐，不代表当前镜头、焦距、裁剪已经实机核对。

默认image_rotation_deg=0；hardware_roi.apply=false，保留相机当前ROI。
程序查询并记录真实Width/Height/OffsetX/OffsetY，不再强制旧车的724/104偏移。
图像尺寸必须匹配配置。expected_offset_x/y为null表示未知，不表示0。
确认内参采集时的ROI后填写expected_offset，便可检查实际裁剪位置。
只有确实需要时才启用hardware_roi.apply。

尺寸相同但裁剪位置不同，内参也可能不适用。
更换镜头、调整焦距或裁剪后应重新确认内参，不能只靠调外参补偿。

### configs/calibration_session.yaml：协议、时间、姿态定义

- imu_protocol.type=sentry_5a02。
- attitude.source=quaternion_wxyz，直接使用电控四元数；接收边界把q的y、z分量及yaw/pitch和角速度取反，转成SP的FLU口径。
- R_gimbal2imubody初值与当前自瞄同为单位阵，仍须核对实际轴向。
- maximum_pose_age_ms=100：图像与姿态接收时刻最大匹配差。
- minimum_stable_duration_ms=300：要求完整稳定窗口。
- maximum_stream_gap_ms=1000：明显中断或时钟异常后锁定当前会话。

以下三项默认false，由当前车辆实机核对后填写true：
attitude.verified、frames.R_gimbal2imubody_verified、
intrinsics.verified_for_active_camera。
先观察转动方向，再确认相机几何和IMU安装轴；不需要猜矩阵。
暂未核对时可以观察和采集，但只能做诊断求解。

## 6. 采集

先退出imu_view，释放串口。在小电脑图形桌面终端执行：

    ./build/capture_handeye --camera-config=configs/calibration.yaml --session-config=configs/calibration_session.yaml --output-folder=assets/handeye_session_01

1. 棋盘格完整入镜，底座和棋盘格保持固定。
2. 等待5A02 POSE OK、识别成功、STILL。
3. 按s保存。
4. 改变Yaw或Pitch角度，停稳后再按s。
5. 建议采30～40组，覆盖Yaw、Pitch正负方向和组合姿态，默认至少保留20组有效样本。
6. 按q或ESC退出。

每次使用新的空目录。非空目录拒绝写入，不追加旧数据。
原来可能删除目录内容的--clear已禁用。

默认门槛：PnP RMS≤1.5像素，稳定300ms内变化≤0.15°，
相邻保存姿态至少变化3°，保存间隔至少150ms，姿态匹配差≤100ms。
稳定窗口必须完整覆盖，样本间隔不能超过100ms；仅攒3帧不算稳定。

临时调整参数示例：

    ./build/capture_handeye --output-folder=assets/handeye_session_02 --pnp-limit=1.5 --min-angle=3 --still-deg=0.15 --still-ms=300

--still-ms=0表示使用会话配置。不要通过放宽阈值掩盖抖动、延迟或坐标错误。
N.txt和N.pose.json来自同一个姿态包；按主机接收时间匹配照片，
没有声称实现曝光时刻硬件同步，所以必须停稳拍摄。

出现REFERENCE LOST、USB断线、电控重启或IMU重新初始化：
退出并新建目录重新采集。协议没有参考重置位，不是所有重置都能自动发现。

## 7. 求解与报告

    ./build/calibrate_handeye_robust --input=assets/handeye_session_01 --output=calibration/handeye_result_session_01.yaml

默认优先使用数据目录中保存的camera_config.yaml和session_config.yaml。
新JSON直接读取四元数；同名TXT存在时检查姿态一致，避免采图/改数据时混批。

未经实机核对时可以诊断：

    ./build/calibrate_handeye_robust --input=assets/handeye_session_01 --output=calibration/handeye_diagnostic_session_01.yaml --allow-unverified=true

诊断输出明确标为diagnostic_only_unverified，不能当作正式passed上车。
采集后才完成核对时，可以显式传--session-config=configs/calibration_session.yaml，
但协议类型、姿态源和换基矩阵须与采集一致。建议核对后重新做正式批次。

算法比较多种手眼初值，执行离群剔除、LM优化、bootstrap。
每轮保留样本至少达到minimum_valid_samples（默认20）；
默认固定棋盘格重投影p95≤2像素。通过数值质量和配置核对后才标passed。
单轴来回摆动可能不可观，必须覆盖Yaw和Pitch。

## 8. 与原自瞄的关系

输出R_gimbal2imubody、R_camera2gimbal、t_camera2gimbal可用于原sp_vision的Solver，
方向和字段名一致，矩阵按行展开，平移单位米。
接收边界已经把q/角度转换到SP FLU，因此R_gimbal2imubody保持单位阵；
新结果就是SP FLU口径，写入自瞄配置时不要再叠加一次S。
正式报告通过、相机成像设置一致后，后续人工更新实际运行配置中的相应字段。
不要用整个结果YAML覆盖完整standard_mpc.yaml；不要用诊断或历史外参当新车正式结果。
本工具不会自动编辑自瞄配置。

## 9. 故障排查

| 现象 | 优先检查 |
|---|---|
| 无/dev/ttyACM* | 电控供电、USB数据线、插口、实际设备名 |
| Permission denied | 用户是否在dialout组；新增组后重新登录 |
| 有bytes但ok=0 | 是否为5A/02固件、CRC错误、串口是否被抢读 |
| other增长但没姿态 | 电控是否上传0x02，INS/云台反馈时效是否满足 |
| 弹速0 | 首发前合法，不影响标定 |
| 相机超时 | 海康SDK、相机连接、ROI是否匹配 |
| 始终MOVING/拒绝保存 | 等完整稳定窗口，检查漂移，读REJECT原因 |
| 样本不足/激励失败 | 多采样，增加Yaw/Pitch两个轴的组合变化 |
| 固定板残差大 | 棋盘格移动、角点顺序、内参ROI、漂移、时间匹配、机构模型 |
| 原采集命令找不到 | 新入口为capture_handeye |

自动测试使用伪串口和合成图片，不代替当前车辆的实机标定与效果验证。
