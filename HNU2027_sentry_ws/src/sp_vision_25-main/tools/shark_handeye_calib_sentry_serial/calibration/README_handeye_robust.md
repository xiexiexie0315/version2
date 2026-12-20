# 手眼标定入口说明

当前实时协议为sentary26.9-friction的0x5A/0x02四元数帧，不再使用旧0x72入口。

- [新版使用教程](../docs/新版使用教程.md)
- [数据与协议说明](../docs/数据与协议说明.md)
- [详细修改说明](../docs/详细修改说明.md)

工程根目录运行：

    ./build/imu_view
    ./build/capture_handeye --output-folder=assets/handeye_session_01
    ./build/calibrate_handeye_robust --input=assets/handeye_session_01

先核对实机坐标和相机内参；未验证批次只能诊断求解。
仅生成独立结果YAML，不自动修改自瞄文件。
