# 详细修改说明：0x72程序适配哨兵5A/02

日期：2026-12-14。修改范围仅F:\sentry\SHARK_handeye_calib_0x72。
所选version2_dev中的sp_vision与sentary26.9-friction电控只作为协议和坐标参考，
未写入这两处工程，也未部署或运行小电脑上的新工具。

## 1. 本次需求与已确认实物

- 将原SHARK 0x72姿态接收改为现有电控USB CDC格式。
- 只改独立标定程序，不改整个自瞄或电控。
- 棋盘格12×9格，每格30mm，程序配置内角点11×8。
- 相机、IMU、枪口固定于Pitch机构，下面Yaw带动整体，满足刚性安装前提。
- 提供独立姿态查看入口，并记录完整修改说明、教程和数据说明。

## 2. 改动总览

| 文件 | 改动和目的 |
|---|---|
| CMakeLists.txt | 独立工程改为sentry_handeye_calib；增加pose_protocol、imu_view、capture_handeye与CTest；相机和求解器可分别关闭 |
| io/CMakeLists.txt | 只编译海康、相机封装和日志；不再强制链接MindVision、ROS、CAN、旧云台模块 |
| calibration/imu_pose_protocol.hpp/.cpp | 原26字节FF/72、SUM/ADD解析替换为46字节5A/02、CRC8/CRC16；保留q和附加反馈字段 |
| calibration/capture_handeye_0x72.cpp → capture_handeye.cpp | 新名称；直接使用电控q；数据集快照、稳定窗口、时钟异常、界面与保存格式适配 |
| calibration/pose_stream.hpp（新增） | MCU时间推进、重复帧、uint32回绕、长断流及异常锁定 |
| calibration/pose_buffer.hpp（新增） | 从采集入口提取线程安全缓存、图像匹配和完整稳定窗口，供测试直接验证 |
| calibration/pose_record.hpp（新增） | 统一q有效性、JSON schema、归一化和观察用欧拉角转换 |
| calibration/imu_view.cpp（新增） | 不打开相机的姿态查看工具，复用实际协议解析，无业务发送路径 |
| calibration/attitude_convention.hpp/.cpp | 明确source；新四元数禁止套用历史欧拉角符号；历史Euler转换保留供旧离线数据 |
| calibration/calibrate_handeye_robust.cpp | 读取明确类型的新q JSON；与TXT交叉检查；默认用采集快照；真实使用配置最少样本数；诊断标签；防止结果覆盖配置 |
| configs/calibration.yaml | 当前自瞄内参副本；11×8/30mm棋盘格；无图像旋转；ROI配置化，删除旧车外参参考值 |
| configs/calibration_session.yaml | USB 5A/02、50Hz设计预期、无flags/序号；安装说明和时效配置；当前实车核对状态默认false |
| io/camera.hpp/.cpp | 只选海康，传入几何配置并提供实际相机参数查询 |
| io/hikrobot/hikrobot.hpp/.cpp | 删除旧车固定724/104 ROI及强制180°旋转；查询和检查真实ROI；用SDK转换到自有BGR缓冲；无图像超时可退出 |
| tools/thread_safe_queue.hpp | 添加限时pop_for，避免相机缺失时永久阻塞 |
| calibration/handeye_protocol_self_test.cpp | 旧SUM/ADD测试替换为新协议、姿态和稳定窗口测试；失败用显式异常，不依赖Release下被禁用的assert |
| tests/test_serial_viewer.py（新增） | 伪串口喂给真实imu_view，验证拆包/混帧和没有业务发送字节 |
| tests/test_handeye_pipeline.py（新增） | 渲染已知外参棋盘格，用实际求解器验证q保存格式、外参恢复、诊断标签和数据一致性 |
| README.md及docs下三份文档（新增） | 新入口、详细使用、协议数据、改动记录 |
| 原0x72文档、旧离线Python工具 | 标注历史用途，避免误用旧符号、旧参数、旧入口 |

历史海康/迈德威/ROS/CAN等未参与新目标的旧文件保留，但不进入本版本构建。
历史2026-12-04外参文件保留，不当作新车结果。
SDK二进制未修改。

## 3. 为什么不能只改ID

原程序读取FF 02 72 14 DATA[20] SUM ADD，共26字节。
现电控上传5A LEN ID CRC8 TIMESTAMP DATA CRC16，姿态帧LEN=40，总46字节。
姿态从欧拉角变成wxyz四元数，版本/flags/序号/参考重置位都不存在。
因此必须同时改帧解析、姿态模型、保存格式和离线读取，而不是只把0x72改成0x02。

实时解析：
- 按头CRC和LEN收齐帧，再验CRC16。
- 支持单字节分片、多帧粘连、帧内5A/5B。
- 其他合法上报按完整帧跳过，不在它的payload里误找姿态帧。
- 错误长度、CRC和异常float/q都计数。
- 姿态q模长0.9～1.1，使用时归一化；弹速0合法。

## 4. 姿态与求解的核心改变

旧车默认从yaw/pitch/roll按Rz(+yaw)Ry(-pitch)Rx(-roll)重建。
新车直接采用线路q，不再次应用旧Pitch/Roll负号。

旧求解器auto模式优先读取JSON里的欧拉角，可能在采集已改对后仍重建错误姿态。
新版schema_version=2、protocol=sentry_5a02、attitude_source=quaternion_wxyz，
离线直接读取q，且同名TXT必须一致。
历史无schema的欧拉角JSON只允许配合明确的历史euler_rad会话，不自动猜测。

保持原SP数学接口：
R_gimbal2world = Rgi.transpose() * R(q) * Rgi。
输出相机到云台R/t，矩阵行优先，平移从内部毫米转为米。
未改多算法初始化、LM和bootstrap核心模型。

## 5. 时间、断流和稳定性改变

没有伪造原协议的flags、sequence或reset位。
接收计数只表示本进程去重后的帧数，不是MCU包序号。
连续uint32时间自然回绕允许；重复时间不刷新新鲜度；
明显回退、MCU/主机间隔超阈值后锁定当前会话。

稳定窗口原来只要求窗口内至少3个样本，短时间攒到3个就可能通过。
新版要求完整覆盖300ms，且相邻样本间隔≤100ms，并检查全窗口旋转差。
图像时刻之后的数据不用于证明之前已静止。
仍是基于主机接收时间的静止采集，未实现硬件曝光同步。

没有参考重置位时，无法可靠识别全部参考系重置，实机发生重启/重置后须重新采集。
模型仍近似固定原点纯旋转，显著Yaw/Pitch轴间偏置或机构平移不在本次协议适配中建模。

## 6. 配置与数据保护

- 不向非空目录追加采集，--clear删除旧数据的行为已禁用。
- 保存相机配置、会话配置、实际图像几何、阈值、每张原始姿态和质量。
- 离线默认选该批次的配置快照，显式覆盖不能静默改动成像/姿态定义。
- 最少有效样本数真正使用solver.minimum_valid_samples，默认20，而非原来的硬编码8。
- 三个实车验证项默认false，旧车true不沿用。
- --allow-unverified=true只能产生diagnostic_only_unverified报告，即使残差通过也不标正式passed。
- 结果写入独立YAML，防止覆盖输入相机/会话配置，不自动更新自瞄。

旧板面类型和内参已经替换，未知的当前ROI偏移为null，不冒充已经验证的0。
用户确认的刚性安装关系单独记录为camera_imu_rigid_mount_confirmed=true，
这不代表坐标方向和当前相机内参已经通过实测。

## 7. 测试与实际边界

验证环境：Windows宿主的Ubuntu 22.04 WSL，GCC 11.4，
OpenCV C++ 4.5.4，Release构建；使用本目录海康SDK链接采集入口。
三项CTest：

1. protocol_and_pose：各种拆分点、混合ID、头字节在payload、CRC损坏恢复、错误长度、
   非法q、0弹速、JSON roundtrip、旧Pitch符号不重用、MCU回绕/回退/断流、
   完整稳定窗口/短窗口/窗口内运动/样本间断和图像匹配。
2. serial_receive_only：真实C++查看工具通过Linux伪串口接收独立Python编码帧；
   检查频率/字段并监听反向字节，验证无业务发送。
   伪串口不支持DTR/RTS的测试桩只忽略相应ioctl，不改变实际串口读写。
3. synthetic_handeye：24组合成棋盘格图像和已知q，运行实际求解器；
   Euler诊断字段故意置零以验证没有重建姿态；
   检查外参恢复、未验证拒绝、诊断标签和JSON/TXT不一致拒绝。

已通过的合成数据一次结果：旋转恢复误差约0.006°，平移约1.09mm。
这是软件夹具的结果，不能宣传为当前实车标定精度。
采集、查看和求解可执行文件均完成编译，采集/查看help入口已运行。
没有连接真实相机或电控做本次硬件测试，没有烧录、开电机、开火或改自瞄。

复现测试：

    cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
    cmake --build build -j4
    ctest --test-dir build --output-on-failure

合成图像测试另需Python numpy、cv2、PyYAML。Ubuntu可安装python3-numpy、
python3-opencv、python3-yaml。测试环境也可在工程目录内隔离安装：

    python3 -m pip install --target build/test-python --no-cache-dir numpy==1.26.4 opencv-python-headless==4.10.0.84 PyYAML==6.0.2
    PYTHONPATH="$PWD/build/test-python" ctest --test-dir build --output-on-failure

## 8. 备份与恢复

开始修改前已将本目录原源码、配置和Markdown保存到backup_before_5a02.zip，
不包含SDK二进制；SDK未修改。备份包括原capture_handeye_0x72.cpp。
需要比较时先解压到一个新的参考目录，不要直接覆盖当前工程或数据目录。
恢复旧版时以备份中的CMake、源码、配置为一套，并重新构建，不混用新旧build。

不应把旧车2026-12-04外参作为恢复当前车标定结果的依据。
本次新增数据目录约定、文件格式与旧0x72不同，详见数据与协议说明。

## 9. 目录后缀改为sentry

根据用户要求，目录由F:\sentry\SHARK_handeye_calib_0x72改名为
F:\sentry\SHARK_handeye_calib_sentry。CMake项目名同步改为shark_handeye_calib_sentry，
新版教程部署路径同步更新；历史来源和备份中的旧名字保留以便追溯。
可执行文件仍为imu_view、capture_handeye、calibrate_handeye_robust。
重命名不改变协议、算法或标定数据格式。
旧build和build-imu缓存仍记录原路径，不适合直接搬到新路径或小电脑使用。
源码分发包排除这些构建目录，解压后重新执行cmake生成构建。
