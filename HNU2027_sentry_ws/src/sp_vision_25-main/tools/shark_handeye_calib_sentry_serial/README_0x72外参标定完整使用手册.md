> 历史文档：本目录已适配为电控5A/02四元数协议。本文0x72命令、符号和旧车参数不适用于当前版本。请阅读[新版文档](docs/新版使用教程.md)。

# SHARK 视觉组 `0x72` 相机-云台手眼外参标定工具包完整使用手册

> **版本日期**：2026-12-14  
> **适用项目**：`sp_vision_25` 系列自瞄视觉框架（海大南海鲨 SHARK 战队）  
> **核心可执行程序**：
> - `capture_handeye_0x72`：在线三线程采图与 `0x72` 姿态同步采集工具
> - `calibrate_handeye_robust`：离线多算法手眼标定 + 12 自由度 Huber-LM 重投影精修 + Bootstrap 不确定度评估求解器
> - `handeye_protocol_self_test`：`0x72` 二进制协议与欧拉角约定单元测试

---

## 目录

1. [工具包目录结构](#一-工具包目录结构)
2. [适用条件与不适用场景](#二-适用条件与不适用场景)
3. [已跑通的编译与运行环境前提](#三-已跑通的编译与运行环境前提)
4. [源码中所有“写死”的地方及换车必改清单](#四-源码中所有写死的地方及换车必改清单)
5. [配置文件逐字段详解（必读）](#五-配置文件逐字段详解必读)
6. [端到端标准使用流程（手把手 SOP）](#六-端到端标准使用流程手把手-sop)
7. [历次核心改动与原因全记录](#七-历次核心改动与原因全记录)
8. [常见报错与现场排障速查表](#八-常见报错与现场排障速查表)

---

## 一、 工具包目录结构

本工具包为**独立可编译工程**（不依赖 OpenVINO、ROS2、Ceres），既可直接解压独立编译，也可按路径合并进你们自己的 `sp_vision_25` 主仓库。

```text
SHARK_handeye_calib_0x72/
├── README_0x72外参标定完整使用手册.md   # 本文档
├── CMakeLists.txt                       # 独立标定构建脚本（仅编标定 3 个目标，无需 OpenVINO）
├── calibration/
│   ├── capture_handeye_0x72.cpp         # 在线采图程序（三线程解耦 + 静止检测 + SB 棋盘格）
│   ├── calibrate_handeye_robust.cpp     # 离线求解程序（4 算法竞优 + LM 精修 + Bootstrap）
│   ├── imu_pose_protocol.hpp/.cpp       # 0x72 26字节二进制流状态机解析器
│   ├── attitude_convention.hpp/.cpp     # 欧拉角顺序/三轴正方向 -> 四元数换算模块
│   ├── handeye_protocol_self_test.cpp   # 协议与姿态约定单元测试
│   ├── IMU_Pose_0x72_Protocol.md        # 0x72 协议简明备忘
│   ├── README_handeye_robust.md         # 早期离线求解说明
│   └── handeye_result_20261204.yaml     # 串腿步兵实车标定结果参考示例
├── configs/
│   ├── calibration.yaml                 # 相机内参、标定板尺寸与相机 SDK 参数（当前为串腿车参数，换车必改）
│   └── calibration_session.yaml         # 串口、0x72 协议、三轴姿态约定与防呆门控（换车必改）
├── io/                                  # 相机驱动（HikRobot / MindVision / USBCamera）与串口库
└── tools/                               # 日志、YAML 读取、线程安全队列等基础工具
```

---

## 二、 适用条件与不适用场景

### 2.1 数学模型与运行时一致性
本程序求解的是 **Eye-in-Hand（眼在手上、标定板固定在世界系、底盘静止不动）** 的刚体手眼外参 $(R_{\text{camera2gimbal}},\, t_{\text{camera2gimbal}})$：

$$p_{\text{world}} = R_{\text{gimbal}\to\text{world}}\big(R_{\text{camera}\to\text{gimbal}}\,p_{\text{camera}} + t_{\text{camera}\to\text{gimbal}}\big)$$

该公式与 `sp_vision_25` 运行时 `tasks/auto_aim/solver.cpp` 中的三维坐标转换链**严格一致**（单位：`R` 为 3×3 正交旋转矩阵、`t` 输出为**米**）。

### 2.2 必须满足的 5 项适用前提

| 维度 | 必须满足的条件 | 不满足时的后果 |
|---|---|---|
| **1. 机械与运动** | ① 相机刚性固连在云台上（Pitch 随动）；<br>② 采图期间**底盘绝对静止、标定板绝对静止**（不能人手举板子，必须架稳或贴墙）；<br>③ 采图姿态必须**同时覆盖 Yaw 左右和 Pitch 俯仰双轴转动**，最大相对转角 $\ge 8^\circ$ | 标定板晃动会导致外参平移完全算错；只转单轴（如只转 Yaw 不动 Pitch）平移不可观，求解器 SVD 检查会直接报错拒绝 |
| **2. 相机内参** | 已提前完成高精度相机内参标定（推荐 MATLAB Camera Calibrator，重投影 RMS `< 0.3 px`），且**标定时的分辨率、硬件 ROI 偏移、图像是否旋转 180° 必须与 `capture_handeye_0x72` 实际抓到的画面完全一致** | 分辨率/ROI/倒装只要有一项对不上，光心 $(c_x, c_y)$ 偏移几十像素，PnP 和手眼外参都会系统性偏斜 |
| **3. 标定板** | 推荐使用**棋盘格**（行列奇偶不同，如 12×9 方格 = `11×8` 内角点，单格 `30 mm`；打印在硬质平面板/亚克力/铝板上，不得卷曲）。也支持对称圆点阵，但对称圆点阵存在 180° 歧义，程序会报警 | 注意 `pattern_cols / pattern_rows` 填的是**内角点数**（方格数减 1），不是方格数！填错 100% 检不出 |
| **4. 电控 `0x72` 协议** | 电控按 `0x72` 协议以 **$\ge 10\text{ Hz}$（推荐 `20~50 Hz`）** 持续上报云台实时三轴欧拉角（弧度制 `float32`，little-endian），且正常时 `flags bit0 = 1`；链路为 SHARK USART2 RAW（`115200 8N1`）或普通串口直连 | 低于 10 Hz 会导致静止窗口（默认 300 ms 至少 3 帧）不通过；`flags=0` 会被当成无效姿态拒收 |
| **5. 电控 IMU 质量** | BMI088/ICM42688 等陀螺仪**必须开启温控并完成静止零偏校准**，采图 2 分钟内 Yaw 漂移应 `< 0.3°/min`，且陀螺仪标度因数正常 | 我们 12-03 实车未开温控时 Yaw 漂移达 `-1.03°/min` 且存在 `3.3%` 旋转比例偏差，导致手眼残差高达 `25~51 px` 无法通过；电控开启温控和零偏校准后漂移降至 `+0.138°/min`、比例 `1.0041`，残差立刻收敛到 `0.245° / 3.84 mm` |

### 2.3 明确不适用的场景
- **不能标出枪管相对云台/IMU 的物理偏角**：本工具标的是“相机 → IMU/云台转轴”，枪管装配歪斜或重力下垂产生的固定偏差（`yaw_offset / pitch_offset`）必须靠实弹打靶微调。
- **不适用于单轴云台或运动底盘**：底盘移动会破坏 $t_{\text{gimbal}\to\text{world}} = \mathbf{0}$ 假设。
- **不适用于大畸变鱼眼镜头（畸变系数 > 5 个）**：LM 精修支持标准 5 参数 `[k1, k2, p1, p2, k3]`，超过 5 个会自动跳过 LM 精修。

---

## 三、 已跑通的编译与运行环境前提

以下为在**串腿步兵小电脑**上已完整实测跑通的软硬件基线，其他组员建议尽量保持一致：

### 3.1 已验证的软件与硬件基线

| 项目 | 已跑通配置 | 说明 |
|---|---|---|
| 主机与架构 | Intel NUC (`rm-NUC12WSKi7`)，`x86_64` | 本工具包同样兼容 `aarch64`（需确认对应架构的 MVS 库） |
| 操作系统 | **Ubuntu 22.04 LTS** | 桌面图形环境（需能弹出 OpenCV `imshow` 窗口，SSH 远程需 `ssh -X` 或本地接屏幕/NoMachine/向日葵） |
| 编译器与标准 | `g++ 11.4`（C++17）、`/usr/bin/cmake`（3.22+） | **不需要 OpenVINO、不需要 ROS2、不需要 Ceres** |
| OpenCV | 系统 **OpenCV 4.5.4**（`libopencv-dev`） | 最低要求 OpenCV **4.1+**（依赖 `findChessboardCornersSB` 与 `calibrateHandEye`） |
| 相机 SDK | **海康 MVS 4.4.1.3**（装在 `/opt/MVS`） | 仅用海康相机时需要；用迈德威视时工具包已内置 `libMVSDK.so` |
| 其他库 | `Eigen 3.4`、`yaml-cpp`、`fmt`、`spdlog`、`nlohmann-json3`、`libusb-1.0` | 全部通过 Ubuntu 官方 `apt` 一键安装 |

### 3.2 新小电脑环境一键安装

#### 1. 安装基础编译与视觉依赖
```bash
sudo apt update
sudo apt install -y \
  build-essential cmake pkg-config \
  libopencv-dev libeigen3-dev libyaml-cpp-dev \
  libfmt-dev libspdlog-dev nlohmann-json3-dev \
  libusb-1.0-0-dev
```

#### 2. 海康 MVS SDK 环境配置（使用海康相机时必做）
从海康机器人官网下载与架构匹配的 Linux MVS（如 `MVS_STD_GML_V4.4.1_..._x86_64.deb`）安装到 `/opt/MVS` 后，执行一次系统动态库注册，**之后永久免敲 `LD_LIBRARY_PATH` 和 `MVCAM_COMMON_RUNENV`**：
```bash
echo -e "/opt/MVS/lib/64\n/opt/MVS/lib/32" | sudo tee /etc/ld.so.conf.d/mvs.conf
sudo ldconfig
```
> 若是 `aarch64`（如 Jetson / 香橙派），上面改为 `/opt/MVS/lib/aarch64`，并同步检查 `io/CMakeLists.txt`（见第四节）。

#### 3. 串口权限与系统冲突服务排查（必做！）
```bash
# 把当前用户加入 dialout 组（加入后重新登录生效）
sudo usermod -aG dialout "$USER"

# 停用会抢占 /dev/ttyACM0 的后台服务（极常见坑！）
sudo systemctl stop ModemManager 2>/dev/null || true
sudo systemctl stop serial-balance.service 2>/dev/null || true

# 确认当前没有任何进程占用串口（无输出才正常）
sudo fuser -v /dev/ttyACM0
```

#### 4. 编译本工具包
- **方式 A：独立编译本工具包（最简单，推荐）**
  ```bash
  cd SHARK_handeye_calib_0x72
  /usr/bin/cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
  /usr/bin/cmake --build build -j"$(nproc)"
  ```
  > 为什么显式写 `/usr/bin/cmake`？部分战队小电脑在 `~/.local/bin/cmake` 残留损坏的 pip 版 cmake 会报 `ModuleNotFoundError: No module named 'cmake'`，直接指定 `/usr/bin/cmake` 最稳。

- **方式 B：合并进你们已有的 `sp_vision_25` 整仓编译**
  1. 将本包 `calibration/` 下 6 个 `.cpp/.hpp` 源码与 `configs/calibration*.yaml` 拷入你们仓库对应目录；
  2. 在你们仓库根 `CMakeLists.txt` 中确保以下两处一致：
     ```cmake
     add_executable(calibrate_handeye_robust
       calibration/calibrate_handeye_robust.cpp
       calibration/attitude_convention.cpp)
     target_link_libraries(calibrate_handeye_robust ${OpenCV_LIBS} yaml-cpp)

     add_executable(capture_handeye_0x72
       calibration/capture_handeye_0x72.cpp
       calibration/imu_pose_protocol.cpp
       calibration/attitude_convention.cpp)
     target_include_directories(capture_handeye_0x72 PRIVATE io/serial/include)
     target_link_libraries(capture_handeye_0x72 ${OpenCV_LIBS} fmt::fmt yaml-cpp tools io Threads::Threads)
     ```
  3. 只编标定目标即可：
     ```bash
     /usr/bin/cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
     /usr/bin/cmake --build build --target capture_handeye_0x72 calibrate_handeye_robust handeye_protocol_self_test -j"$(nproc)"
     ```

---

## 四、 源码中所有“写死”的地方及换车必改清单

**强烈建议其他组员在编译前先逐条过完下表！** 尤其是前两条在 `io/hikrobot/hikrobot.cpp` 里，是针对串腿步兵硬件特意写死的，**换车不改必踩坑**。

| 优先级 | 文件与行号 | 写死了什么 | 当时为什么写死 | 其他组员换车怎么处理 |
|---|---|---|---|---|
| **必改!!** | `io/hikrobot/hikrobot.cpp` **L90–L95** | 硬件 ROI 写死为：<br>`Width=1624, Height=1240`<br>`OffsetX=724, OffsetY=104` | 串腿车是 600 万像素 `MV-CS060-10UC-PRO`（原生 3072×2048），USB2.0 全画幅太卡，MATLAB 内参标在 `1624×1240`；12-09 为扩展近距下方视野把 `OffsetY` 从 `404` 下移到 `104` | **如果你的海康相机不是这个型号/分辨率（例如 MV-CA016-10UC 原生 `1440×1080`），必须把这 6 行改成你做内参标定时的 ROI，或直接注释掉用全画幅！** |
| **必改!!** | `io/hikrobot/hikrobot.cpp` **L195** | `cv::rotate(img, img, cv::ROTATE_180);` | 串腿步兵的相机物理上**倒装 180°**，不转正 YOLOv5 装甲板检测会歪斜错乱，故在驱动层全局转正 | **如果你的相机是正装的，必须注释掉这一行！** 且无论是否旋转，标定程序与自瞄程序必须保持一致，内参光心 $(c_x, c_y)$ 也要与旋转后的图像一致 |
| **必改!!** | `configs/calibration.yaml` & `configs/calibration_session.yaml` | 当前填的是串腿车内参、11×8 棋盘格、`/dev/ttyACM0`、`yaw=left / pitch=up / roll=left_tilt` 及 `verified: true` | 方便串腿车直接跑通 | **必须改成你自己的内参、标定板尺寸、串口路径**；首次核对新车轴向时**务必先把 `verified` 改回 `false`**，实测确认完再改 `true` |
| **按需改** | `io/hikrobot/hikrobot.cpp` **L15** | `setenv("MVCAM_COMMON_RUNENV", "/opt/MVS/lib", 0);` | 解决每次启动要手敲环境变量的问题（第 3 参数为 `0`，不覆盖外部已有值） | 只要 MVS 装在默认 `/opt/MVS` 就不用动；装在别处请改路径 |
| **按需改** | `io/CMakeLists.txt` **L20–L26** | `x86_64` 下优先链接 `/opt/MVS/lib/64` 并注入 RPATH `/opt/MVS/lib/64:/opt/MVS/lib/32`；`aarch64` 仍用仓库内 `io/hikrobot/lib/arm64` | 仓库旧 `.so` 与 NUC 系统 MVS 4.4.1.3 冲突会报 `0x8000000c` | `x86_64` 推荐保留；如在 `aarch64` 板子上装了新版系统 MVS 报 `0x8000000c`，仿照 `x86_64` 分支改优先链接 `/opt/MVS/lib/aarch64` |
| **了解即可** | `io/hikrobot/hikrobot.cpp` **L105, L113, L139** | 显式设 `BayerRG8`（失败回退 `RGB8`）、关闭 `TriggerMode=0`、取图超时 `nMsec=1000 ms` | 原代码未关触发模式且 100 ms 超时导致首帧疯狂报 `0x80000007` 死循环重启 | 通用加固，所有海康相机建议保留 |
| **了解即可** | `calibration/capture_handeye_0x72.cpp` **L489–L490** | 打开串口后写死 `setDTR(true); setRTS(true);` | STM32/SHARK 原生 USB CDC 在 Linux 下不拉高 DTR/RTS 不会发数（表现为 `bytes=0`） | 对普通 USB-TTL（CH340/CP2102）无害，建议保留 |
| **了解即可** | `calibration/capture_handeye_0x72.cpp` **L233, L672, L675** | 预览检测缩放到宽 `640px`；预览窗口显示缩放 `kDisplayScale = 0.5F`；静止窗口要求至少 `3` 帧（`motion_samples >= 3`） | 保证高分辨率相机流畅预览，防止偶发漏帧误判静止 | 若使用 640×480 小分辨率相机可以把 `kDisplayScale` 改为 `1.0F`；若电控 `0x72` 低于 10 Hz，运行时传 `--still-ms=500` |
| **协议写死** | `calibration/imu_pose_protocol.cpp` **L10–L15, L134** | 帧头 `0xFF`、长度 `0x14 (20 B)`、总长 `26 B`、little-endian、`flags` 保留位 `0xFC` 必须为 0、`SUM/ADD` 双校验 | 与电控固化的 `0x72` 协议规范一致 | 仅 `D_ADDR / ID / version` 可在 YAML 中改；若电控改了字节布局或单位（比如发毫度/角度制），必须同步修改此文件 |
| **算法写死** | `calibration/calibrate_handeye_robust.cpp` **L441, L451, L929, L965** | ① 假设 `t_g2w = 0` 并移出 `ANDREFF`；② 最少 `8` 帧有效样本；③ 双轴激励要求最大转角 $\ge 8^\circ$ 且 `min_singular(I-R) >= 1e-3`；④ 离群点截断 `max(board_limit, 2.5*median)` 最多 4 轮；⑤ LM 仅支持 $\le 5$ 个畸变系数 | 保证数学可观性与鲁棒性，防止单轴退化或畸变模型不匹配 | 正常 RM 云台无需改动 |

---

## 五、 配置文件逐字段详解（必读）

程序运行依赖 `configs/` 下两个 YAML 文件，职责严格分离：
- **`configs/calibration.yaml`**：管**相机与标定板**（内参、尺寸、曝光增益帧率）
- **`configs/calibration_session.yaml`**：管**串口、`0x72` 协议、三轴姿态数学约定与防呆门控**

### 5.1 `configs/calibration.yaml` 逐字段说明

```yaml
# 1. 标定板参数（棋盘格注意：填内角点数 = 方格数 - 1！）
pattern_cols: 11          # 棋盘格横向内角点数（例：12x9 格 -> 填 11）
pattern_rows: 8           # 棋盘格纵向内角点数（例：12x9 格 -> 填 8）
center_distance_mm: 30    # 单格边长（或圆心距），单位：毫米 mm，必须用游标卡尺/直尺实测打印实物！
board_type: checkerboard  # 可选值：checkerboard（强烈推荐）或 symmetric_circles

# 2. IMU 本体到云台坐标系的固定换基矩阵（3x3 行优先，满足正交且 det=+1）
# 如果电控直接输出已经对齐到云台转轴的姿态（最常见），填单位阵即可
R_gimbal2imubody: [1, 0, 0,
                   0, 1, 0,
                   0, 0, 1]

# 3. 相机内参（必须与当前相机实际输出分辨率、ROI、是否旋转 180° 严格匹配！）
# 行优先 [fx, 0, cx, 0, fy, cy, 0, 0, 1]
camera_matrix: [2622.4397350114, 0, 800.739097839621,
                0, 2619.84949742008, 313.939096422327,
                0, 0, 1]
# OpenCV 5 参数畸变 [k1, k2, p1, p2, k3]（MATLAB 的 RadialDistortion=[k1,k2] 对应 [k1, k2, 0, 0, 0]）
distort_coeffs: [-0.0811288430917834, 0.301840304722375, 0, 0, 0]

# 4. 相机驱动参数
camera_name: hikrobot     # 支持 "hikrobot" 或 "mindvision"（mindvision 需配 gamma 而非 gain/frame_rate）
exposure_ms: 5            # 曝光时间（ms），标定室内若太暗可适当调大到 8~15 ms，同时尽量压低 gain 减少噪点
gain: 22.0                # 增益（dB），室内打光好时建议 0~12 dB，画面更干净
frame_rate: 30            # 目标帧率
vid_pid: "2bdf:0001"      # 海康相机 USB VID:PID（通过 lsusb 查询，用于断线自动 USB 复位）
```

> **附：相机倒装 180° 或平移硬件 ROI 时的免重标解析换算公式**（不用重新标内参/外参！）  
> 1. 若对宽 $W$、高 $H$ 的图像启用 `cv::ROTATE_180`：
>    - 新光心：$c_x' = (W - 1) - c_x$，$c_y' = (H - 1) - c_y$（$f_x, f_y$ 与畸变系数不变）；
>    - 新旋转外参：$R'_{\text{camera2gimbal}} = R_{\text{camera2gimbal}} \cdot \operatorname{diag}(-1, -1, +1)$（前两列取反，第 3 列与 $t_{\text{camera2gimbal}}$ 不变）。
> 2. 若硬件 ROI 偏移改变 $(\Delta\text{OffsetX}, \Delta\text{OffsetY})$（注意须为偶数以免破坏 Bayer 排列）：
>    - 未旋转时：$c_x' = c_x - \Delta\text{OffsetX}$，$c_y' = c_y - \Delta\text{OffsetY}$；
>    - 已启用 `ROTATE_180` 时：方向反向，$c_x' = c_x + \Delta\text{OffsetX}$，$c_y' = c_y + \Delta\text{OffsetY}$（例如 `OffsetY` 从 `404 → 104` 即 $\Delta = -300$，转正后 $c_y$ 恰好减 `300`）。

---

### 5.2 `configs/calibration_session.yaml` 逐字段说明

```yaml
transport:
  port: /dev/ttyACM0            # 实际串口设备（也可用 /dev/serial/by-id/... 固定路径）
  baud_rate: 115200             # 必须与电控/SHARK 一致

imu_protocol:
  address: 0x02                 # 帧字节 1：D_ADDR
  business_id: 0x72             # 帧字节 2：业务 ID
  version: 1                    # DATA[0]：协议版本号
  require_valid_flag: true      # true 时要求 flags bit0 == 1 才允许采图
  reject_reference_reset: true  # true 时收到 flags bit1 == 1 自动清空当前缓冲暂停采图

attitude:
  euler_order: ZYX                   # 欧拉角顺序，常见 ZYX
  rotation_sequence_type: intrinsic  # intrinsic（内禀 Z-Y'-X''，即 Rz*Ry*Rx）或 extrinsic（外禀 Rx*Ry*Rz）
  reference_direction: body_to_reference # body_to_reference（IMU系->世界系）或 reference_to_body（取共轭）
  yaw_positive: left                 # left（左转增大，+Z）或 right（右转增大，-Z）
  pitch_positive: up                 # up（抬头增大，-Y）或 down（低头增大，+Y）
  roll_positive: left_tilt           # left_tilt（左倾增大，-X）或 right_tilt（右倾增大，+X）
  verified: false                    # 新车首次务必先设 false！手掰核对后再改为 true

frames:
  R_gimbal2imubody: [1, 0, 0, 0, 1, 0, 0, 0, 1] # 若填写，求解器会优先用这里的矩阵覆盖 calibration.yaml
  R_gimbal2imubody_verified: false   # 新车核对完 IMU 轴向与云台轴一致后再改 true

intrinsics:
  verified_for_active_camera: false  # 核对完当前相机内参/ROI/旋转一致后再改 true

capture:
  maximum_pose_age_ms: 150           # 图像与最近 0x72 姿态时间差超过此值则拒收

solver:
  reject_unverified_attitude: true      # 门控：attitude.verified=false 时拒绝输出正式外参
  reject_unverified_intrinsics: true    # 门控：intrinsics.verified_for_active_camera=false 时拒绝
  reject_unverified_imu_alignment: true # 门控：frames.R_gimbal2imubody_verified=false 时拒绝
```

### 5.3 电控 `0x72` 协议完整规范（发给本车电控核对用）

- **总长固定 26 字节**，原始二进制字节流，所有多字节整数与 `float32` 均为 **little-endian**：

| 字节偏移 | DATA 偏移 | 长度 | 类型 | 字段 | 说明 |
|---:|---:|---:|---|---|---|
| 0 | — | 1 | `uint8` | `HEAD` | 固定 `0xFF` |
| 1 | — | 1 | `uint8` | `D_ADDR` | 默认 `0x02` |
| 2 | — | 1 | `uint8` | `ID` | 默认 `0x72` |
| 3 | — | 1 | `uint8` | `LEN` | 固定 `0x14`（20） |
| 4 | 0 | 1 | `uint8` | `version` | 固定 `1` |
| 5 | 1 | 1 | `uint8` | `flags` | `bit0`: `1`=姿态有效；`bit1`: `1`=参考系重置；`bit2..7` 必须全 `0` |
| 6～7 | 2～3 | 2 | `uint16` | `sequence` | 递增序号（回绕） |
| 8～11 | 4～7 | 4 | `uint32` | `sample_time_ms` | MCU 采样时间戳（ms） |
| 12～15 | 8～11 | 4 | `float32` | `yaw_rad` | 单位：**弧度 rad**（不是角度/毫度！） |
| 16～19 | 12～15 | 4 | `float32` | `pitch_rad` | 单位：**弧度 rad** |
| 20～23 | 16～19 | 4 | `float32` | `roll_rad` | 单位：**弧度 rad** |
| 24 | — | 1 | `uint8` | `SUM_CHECK` | 覆盖 `byte[0..23]`：`sum += byte[i]`（uint8 截断） |
| 25 | — | 1 | `uint8` | `ADD_CHECK` | 覆盖 `byte[0..23]`：每步累加完 `sum` 后再 `add += sum`（uint8 截断） |

- **固定校验测试向量**：`version=1, flags=0x01, seq=0x1234, sample_time_ms=123456, yaw=0.5, pitch=0.25, roll=-0.125` 时，末尾校验字节必为 **`AD FE`**。

---

## 六、 端到端标准使用流程（手把手 SOP）

### Step 0：上机前 30 秒核对
1. 检查 `io/hikrobot/hikrobot.cpp` 的 **硬件 ROI（L90–L95）** 与 **180° 旋转（L195）** 是否匹配你的相机和安装方向；
2. 核对 `configs/calibration.yaml` 的内参、畸变和标定板尺寸；
3. 核对 `configs/calibration_session.yaml` 的 `port` 与 `baud_rate`；
4. 确认电控已经给 IMU 开温控并完成上电静止零偏校准，且正在以 20~50 Hz 发送 `0x72` 帧；
5. 停掉占串口的服务：`sudo systemctl stop serial-balance.service ModemManager 2>/dev/null || true`。

### Step 1：编译并跑协议自测
```bash
cd SHARK_handeye_calib_0x72
/usr/bin/cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
/usr/bin/cmake --build build -j"$(nproc)"
./build/handeye_protocol_self_test
```
看到 `[PASS]` 说明 `0x72` 拆包、校验和欧拉角换算逻辑正常。

### Step 2：手掰云台核对三轴正方向（新车必做一次！）
先启动采图程序（不按 `s`）：
```bash
./build/capture_handeye_0x72
```
盯着窗口左上角第 3 行 **`YPR(deg): Y=... P=... R=...`**，**站在车后朝枪口方向看**：
- 把云台**向左转**：若 `Y` 增大 → `yaw_positive: left`；减小 → `right`；
- 把云台**抬头**：若 `P` 增大 → `pitch_positive: up`；减小 → `down`；
- 把云台**向左侧倾**：若 `R` 增大 → `roll_positive: left_tilt`；减小 → `right_tilt`；
- 顺便确认窗口第 1 行能正常识别标定板（绿色 `BOARD FOUND`、PnP RMS 一般 `< 0.5 px`）、第 2 行显示绿色 `0x72 POSE OK`、静止 1 秒后第 4 行变绿 `STILL`。

按 `q` 退出，将核对好的符号填入 `configs/calibration_session.yaml`，并把三个验证开关改为 `true`：
- `attitude.verified: true`
- `frames.R_gimbal2imubody_verified: true`
- `intrinsics.verified_for_active_camera: true`

### Step 3：正式采集标定数据（`capture_handeye_0x72`）
1. **摆放标定板**：将棋盘格牢固架在相机正前方 **1.0 ~ 2.0 m** 处（标定板在画面中占约 1/3 ~ 1/2 宽度最佳），**采图全过程标定板与底盘绝对不能动**。
2. **启动清空旧数据并开始采集**：
   ```bash
   ./build/capture_handeye_0x72 --clear
   ```
   常用可选参数（OpenCV `CommandLineParser` **必须用等号 `=`**，不能用空格！）：
   - `--still-deg=0.15` / `--still-ms=300`：静止判定门控（默认 300 ms 内最大转角 $\le 0.15^\circ$）
   - `--min-angle=3.0`：相邻两张保存样本最小云台转角（度）
   - `--pnp-limit=1.5`：单帧 PnP 重投影误差上限（像素）
   - `--output-folder=assets/handeye_0x72`：输出目录
3. **采集手法（出好结果的秘诀）**：
   - 手动转动云台（若电控使能了电机请切到可手动掰动或遥控微调模式），使标定板依次落在画面的**左上、中上、右上、左中、正中、右中、左下、中下、右下**等不同位置，同时**尽量拉大 Yaw（左右）和 Pitch（仰俯）的转角范围**；
   - 每个角度**彻底停稳 0.5 秒以上**，看到 HUD 同时满足三个绿色指标：
     - `BOARD FOUND (RMS=0.xx px)`
     - `0x72 POSE OK`
     - `STILL`
   - 按一下 **`s`** 保存（窗口闪出绿色 `SAVED #N`）；**不要急着猛按，采 18 ~ 25 张高质量图远胜 50 张带抖动的图**；
   - 按 **`q`** 或 **`ESC`** 退出，退出时终端会打印串口统计（确认 `checksum_errors=0`、`sequence_gaps` 极小）。

### Step 4：离线求解（`calibrate_handeye_robust`）
直接无参数运行（全部自动走默认路径：`configs/calibration.yaml` + `configs/calibration_session.yaml` + `assets/handeye_0x72`，输出自动带时间戳不覆盖旧文件）：
```bash
./build/calibrate_handeye_robust
```
常用可选参数（同样用 `=` 传参）：
- `--input=assets/handeye_0x72`：指定样本目录
- `--output=calibration/my_car.yaml`：指定输出路径（若文件已存在会自动追加时间戳，加 `--allow-overwrite` 才覆盖）
- `--pose-source=auto`：`auto`（优先用 `N.pose.json` 按当前 YAML 约定重算，改了符号约定无需重采图！）/ `json` / `txt`
- `--allow-unverified`：仅用于离线诊断未确认轴向的数据
- `--no-refine`：关闭 12 自由度 Huber-LM 重投影精修
- `--bootstrap=40`：Bootstrap 重采样次数（`0` 关闭，用于估计平移与旋转不确定度）
- `--board-limit=2.0`：固定板 p95 重投影误差验收上限（像素）

### Step 5：结果验收与导入自瞄（千万别跳过人工核对！）

求解通过后终端会打印 `[PASS]`，**上线到自瞄配置文件前必须过完以下 4 条验收标准**：

1. **数值精度达标**：
   - 单帧 PnP RMS 一般 `< 0.5 px`；
   - 固定板重投影中位误差 `median < 1.0 px`、`p95 <= 2.0 px`（我们的实车参考水平：中位 `~0.25°` 级，p95 `< 1.5 px`）；
   - Bootstrap 不确定度：`bootstrap_t_std_mm` 3 轴建议 `< 3~5 mm`，`bootstrap_rotation_rms_deg < 0.2°`。
2. **平移向量 `t_camera2gimbal` 物理核对（米）**：
   - 在右手云台 FLU 系下（`X` 前、`Y` 左、`Z` 上）：用卷尺/游标卡尺量一下相机镜头光心到云台 Pitch/Yaw 转轴交点的大致位置，检查求解出的 `[tx, ty, tz]` **正负号与量级（误差 ±1~2 cm 内）是否符合机械实际**！
   - 例如串腿步兵相机在转轴前方约 6 cm、略偏左 1.4 cm、上方约 9.9 cm → 标定结果 `[0.0598, 0.0139, 0.0989]`，完全吻合。
3. **旋转矩阵 `R_camera2gimbal` 坐标轴物理核对**：
   - 记住矩阵的 3 列分别代表相机系的 `+X_cam（图像右）`、`+Y_cam（图像下）`、`+Z_cam（光轴前）` 在云台 FLU 系（前、左、上）中的指向！
   - 对于**正立图像**（正装相机，或倒装相机已启用 `ROTATE_180`），理想正前方安装时：
     - 第 1 列 `+X_cam`（图像右）≈ `[0, -1, 0]`（云台右 `-Y`）
     - 第 2 列 `+Y_cam`（图像下）≈ `[0, 0, -1]`（云台下 `-Z`）
     - 第 3 列 `+Z_cam`（光轴前）≈ `[1, 0, 0]`（云台前 `+X`）
   - 如果某两列符号完全反了，说明相机装反或姿态约定符号配反，严禁直接上车！
4. **写入自瞄配置**：将输出 YAML 中的 `R_camera2gimbal`、`t_camera2gimbal`（以及与标定完全一致的 `camera_matrix`、`distort_coeffs`、`R_gimbal2imubody`）复制到自瞄配置（如 `configs/standard91_mpc_v2.yaml`）中。

---

## 七、 历次核心改动与原因全记录

本工具包不是一次写成的，每一处改动背后都是我们在串腿步兵上踩过的真实实车坑。记录如下，方便组员维护与二次开发：

### 7.1 原始静态审计修复的 5 个 Bug（2026-12-03）
1. **`interval_ok` 时间戳写错**：原 `capture_handeye_0x72.cpp` 写成 `now - frame_timestamp >= min_interval`（比较单帧处理耗时而非距上次保存时间），导致存完第 1 张后第 2 张起必被永久拒绝 → 改为记录 `last_saved_at`，比较 `now - last_saved_at >= min_interval`。
2. **`attitude_convention` 未读三轴正方向**：原代码读了 YAML 却根本没解析 `yaw_positive / pitch_positive / roll_positive` → 新增 `yaw_sign / pitch_sign / roll_sign` 并完整解析。
3. **`intrinsic / extrinsic` 乘法顺序写反**：原代码把内禀和外禀旋转矩阵乘法顺序写颠倒 → 修正为 `intrinsic` 按 `euler_order` 右乘（$R_z R_y R_x$），`extrinsic` 反向乘。
4. **单元测试硬编码断言**：原 `handeye_protocol_self_test.cpp` 在通用 `make_frame()` 里写死了 `assert(frame[24]==0xAD && frame[25]==0xFE)`，不同参数用例直接崩溃 → 仅对首条基准向量断言。
5. **OpenCV `ANDREFF` 异常崩溃**：纯旋转云台 $t_{\text{g2w}} = \mathbf{0}$，`ANDREFF` 线性方程右端项全零导致解出 $\det(R)=0$ 抛出 `cv::Exception` 直接打断整个求解 → 初版加了 `try-catch`，后续二次审计彻底将其移出候选列表。

### 7.2 硬件驱动与部署排障改动（2026-12-03 ～ 12-04）
6. **海康 MVS 库冲突根治（`0x8000000c` / `0x80000000`）**：仓库自带旧 `libMvCameraControl.so` 与 NUC 系统 MVS 4.4.1.3 不兼容 → `io/CMakeLists.txt` 优先链接 `/opt/MVS/lib/64` 并注入 RPATH，`hikrobot.cpp` 构造调用 `setenv("MVCAM_COMMON_RUNENV", "/opt/MVS/lib", 0)`，实现免环境变量前缀直接运行。
7. **取图超时死循环（`0x80000007`）**：原驱动未显式关闭触发且超时仅 100 ms → 补 `TriggerMode=0`、超时提至 `1000 ms`。
8. **SHARK USB CDC 串口 0 字节**：Linux 下 STM32 原生 USB CDC 需拉高 `DTR/RTS` 才发数 → `capture_handeye_0x72.cpp` 与 `gimbal.cpp` 均补 `setDTR(true); setRTS(true);`。
9. **倒装 180° 与硬件 ROI 固定（12-04 & 12-09）**：串腿车相机倒装 + 需扩展下方近距视野 → `hikrobot.cpp` 固定 `1624×1240 (OffsetX=724, OffsetY=104)` 并加 `ROTATE_180`，同步解析更新内参光心至 `(800.7391, 313.9391)`。

### 7.3 架构重构解决严重卡顿（2026-12-07）
10. **三线程解耦**：原采集程序把串口读、棋盘格检测、`imshow` 塞在一条主线程，检测一慢就会“画面冻死 + 丢按键 + 串口断读报 stale”。重构为：**独立相机线程 + 独立 `0x72` 串口阻塞线程 + 单槽最新帧零拷贝异步检测线程**，主线程直接 `resize(0.5)` 后绘制，预览跑满硬件 30 FPS。
11. **弃用卡死轮廓法，改用 `findChessboardCornersSB`**：原经典 `findChessboardCorners` 在 22 dB 高增益噪点下会在 `cvFindNextContour` 卡死 0.5~2.5 秒 → 预览换用 `640px` `findChessboardCornersSB`（稳定 15~35 ms）；按 `s` 保存和离线求解用 `640 SB → 960 SB(ACCURACY) → 960 FAST_CHECK` 三级兜底 + 原图亚像素精修。

### 7.4 二次深度审计后的精度与工程全面升级（2026-12-13）
12. **新增真实静止检测门控（取代不切实际的 SLERP）**：原采集删掉旧 `motion_seen` 后缺少静止判断，且相机 `GetImageBuffer` 与串口接收各有未知传输延迟，运动中做 SLERP 无法消除固定延迟；改为在停稳（默认 300 ms 内最大转角 $\le 0.15^\circ$）前提下取最近原始 `0x72` 报文，保证 `N.txt` 与 `N.pose.json` 严格同源。
13. **角点顺序归一化 + 自适应 `cornerSubPix` 窗口**：不同检测器可能输出互差 180° 的棋盘格顺序导致单帧跳变，新增 `canonicalize_grid_order` 强制首角点在左上方；远距标定板单格很小时固定 11×11 窗口会跨到邻角点，改为按相邻角点中位间距的 `0.35×` 自适应（限幅 `3~11`）。
14. **求解器新增 12 自由度 Huber-LM 重投影精修与 Bootstrap 不确定度**：手眼代数解只优化矩阵误差，新增零外部依赖（纯 Eigen）的 12-DOF Huber 鲁棒 Levenberg-Marquardt 直接最小化所有角点像素重投影误差；另加 40 次 Bootstrap 重采样直接报告平移标准差（mm）与旋转 RMS（deg）。
15. **支持 `N.pose.json` 离线重算 + 修复离群点循环 + 默认时间戳防覆盖**：以前改错了姿态符号必须重新采图，现在求解器直接从 `N.pose.json` 按最新 YAML 重算四元数；修复原第 3 轮只剔除不重算的逻辑漏洞；默认输出自动带时间戳不再因旧文件存在而报错退出。

---

## 八、 常见报错与现场排障速查表

| 现象 / 报错信息 | 根因 | 1 分钟解决方法 |
|---|---|---|
| `MV_CC_EnumDevices failed: 0x8000000c` / `0x80000000` | MVS 动态库版本冲突或未配置 `/opt/MVS/lib` | 执行第三节 3.2.2 的 `/etc/ld.so.conf.d/mvs.conf` + `sudo ldconfig`，并确认已重新编译 |
| `MV_CC_GetImageBuffer failed: 0x80000007` | 相机触发模式未关、USB 供电/带宽不稳或超时太短 | 检查是否用了本包 `hikrobot.cpp`（已含 `TriggerMode=0` 与 `nMsec=1000`），插紧 USB3.0 口，必要时拔插相机 |
| `IO Exception (2): No such file or directory` | `/dev/ttyACM0` 不存在（下位机没通电/没插稳/编号变了） | `ls -l /dev/ttyACM* /dev/ttyUSB*` 查实际设备名并更新 `calibration_session.yaml` 的 `port` |
| `0x72 POSE MISSING` 且退出时 `bytes=0` | 未拉高 DTR/RTS、SHARK 处于 `wire ascii` 模式或电控未发 `0x72` | 确认 SHARK 已切到 `wire raw`；用 `timeout 2 cat /dev/ttyACM0 \| xxd \| head` 验证串口是否有 `ff 02 72 14` |
| 跑 2 秒后串口断流 / `multiple access on port` | 后台服务（`serial-balance.service` / `ModemManager`）抢占串口 | `sudo systemctl stop serial-balance.service ModemManager` 并用 `sudo fuser -v /dev/ttyACM0` 确认无占用 |
| `0x72 POSE STALE` 或按 `s` 报 `pose=0` | 电控发送了 `flags=0x00`（未就绪/失能）或发包间隔 > 150 ms | 让云台进入正常工作态（`flags=0x01`），确认发送频率 $\ge 20\text{ Hz}$ |
| 按 `s` 提示 `REJECT: NOT STILL` | 云台还在晃动或手没放稳 | 停稳 0.5 秒等 HUD 变绿 `STILL` 再按；如机身微振较大可适当放宽 `--still-deg=0.25` |
| 画面倒着 / 标定板全裁掉一半 | 未按本车硬件修改 `io/hikrobot/hikrobot.cpp` 的写死 ROI 或 `ROTATE_180` | 对照第四节表前两行修改 `hikrobot.cpp` 并重新编译 |
| 命令行传参报 `[FAIL] bad file: true` | OpenCV `CommandLineParser` 要求选项用 `=` 连接 | 改为 `--option=value`（如 `--input=assets/handeye_0x72`），不要用空格 |
| `pose excitation is insufficient or single-axis degenerate` | 只转了单轴（如只转 Yaw 没动 Pitch）或转角小于 8° | 重新采图，确保同时包含充分的 Yaw 左右和 Pitch 上下角度变化 |
| `fixed-board residual is too high`（残差十几到几十 px） | ① 姿态正方向符号或内禀/外禀配反；② 内参/ROI/旋转不匹配；③ 采图时标定板或底盘动了；④ 电控 IMU 温漂大或陀螺仪标度系数偏 | 按序排查：先核对 `YPR` 符号与 `calibration_session.yaml`（改完可直接 `--pose-source=json` 离线重算验证）；再检查内参光心是否对应当前画面；最后让电控查 IMU 零偏漂移 |
