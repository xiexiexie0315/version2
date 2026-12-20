# 数据与协议说明

## 1. 数据来源与用途

协议依据：电控User/modules/communication/vision_protocol和
User/task/transmission/transmission_task.c，以及其communication_protocol.md。
本工具直接接收USB CDC字节，不依赖ROS，也不发送导航、自瞄或姿态请求。

电控0x02上报来自INS和云台反馈：
- q由云台对地yaw/pitch与INS roll按ZYX公式重建，顺序w,x,y,z。
- yaw是对地连续角，pitch为对地角，角度单位rad。
- yaw_vel/pitch_vel来自相应陀螺仪角速度，单位rad/s。
- bullet_speed来自裁判最近一次射击反馈，首发前为0。
- 时间戳为云台反馈快照的MCU毫秒计数。
- 上报还受INS在线、云台/INS快照时效等电控条件控制。

这不是BMI088的原始加速度/三轴陀螺仪数据包，也没有温度或完整三轴角速度。
显示“IMU姿态”是为了便于理解；实际来源如上。
无法通过此包单独检查加速度计原始值、温度或全部IMU内部状态。

外参核心使用照片和q；yaw/pitch用于观察，角速度和弹速作诊断记录。
弹速0不构成姿态无效，也不要求开火后才能标定。

## 2. 线路帧格式

多字节使用小端；浮点为IEEE754 float32；没有0x5A/0x5B转义。
一轮USB读取不等于一帧，必须缓存拆包和粘包。

通用帧：SOF、LEN、ID、CRC8、timestamp、业务数据、CRC16。
总长=LEN+6，LEN包含4字节时间戳。仅对0x02且LEN=40的46字节上报输出姿态。

| 偏移（从0开始） | 字节数 | 字段 | 类型/单位 |
|---|---:|---|---|
| 0 | 1 | SOF | 固定0x5A |
| 1 | 1 | LEN | 40，即0x28 |
| 2 | 1 | ID | 0x02，自瞄姿态上报 |
| 3 | 1 | CRC8 | 覆盖偏移0～2 |
| 4 | 4 | sample_time_ms | uint32，MCU毫秒 |
| 8 | 4 | q.w | float32，无量纲 |
| 12 | 4 | q.x | float32，无量纲 |
| 16 | 4 | q.y | float32，无量纲 |
| 20 | 4 | q.z | float32，无量纲 |
| 24 | 4 | yaw | float32，rad |
| 28 | 4 | yaw_vel | float32，rad/s |
| 32 | 4 | pitch | float32，rad |
| 36 | 4 | pitch_vel | float32，rad/s |
| 40 | 4 | bullet_speed | float32，m/s |
| 44 | 2 | CRC16 | 小端，覆盖偏移0～43 |

CRC8初值0xFF，反射多项式0x8C；CRC16初值0xFFFF，反射多项式0x8408。
合法帧头开头为5A 28 02，第四字节按CRC8计算，不能填0占位。

注意：同一个ID=0x02在下发方向是35字节自瞄命令，布局不同。
本工具仅接收46字节上报，不会把35字节下发帧当姿态。

其他合法ID如0x04/06/07/08/0A/0E/0F按自身长度和CRC跳过。
坏CRC从下一字节重同步；当前电控最大帧缓存128字节，本解析器也限制到128。
payload内出现5A/5B保持原值，不再找新帧头。

## 3. 有效性与异常处理

有效姿态须通过长度、CRC8、CRC16检查。
所有9个float须有限，四元数模长须在0.9～1.1，进入计算前归一化。
不按弹速阈值判断标定有效性，0弹速合法。

当前包没有版本号、flags、序号、参考重置位：
- 本工具不会生成假MCU序号或假flags。
- received_index是本进程的接收计数，不是电控序号，不能据此精确计算线路丢包。
- 相同MCU时间戳视为重复，不刷新姿态新鲜度。
- MCU时间明显回退、主机断流或MCU步进超过maximum_stream_gap_ms后锁定会话。
- uint32毫秒自然回绕（约49.7天）用模减法处理，不误判为普通重启。
- 有些参考重置不改变MCU时间，协议无法可靠识别；操作上必须在重置后重采。
- 长断流后恢复不会无提示继续同一批次。

## 4. 四元数、坐标及图像

直接接收的q是姿态依据。不会先把q转欧拉角，再套旧车符号重建。
四元数q和-q代表同一旋转，稳定性和一致性比较使用旋转距离而不是直接比较符号。
接收边界会做一次固定的FRD→FLU换基（与SP的`RosGimbal::mcu_feedback_to_sp`
相同）：四元数的w、x不变，y、z取反；yaw、pitch及其角速度取反；弹速不变。
之后求解和显示都按SP的FLU口径处理，`R_gimbal2imubody`保持单位阵，不能再叠加一次S。
新采样记录的`q_wxyz`、`N.txt`、manifest和yaw/pitch字段都是换基后的SP值；
`raw_q_wxyz`保留线路原始值。旧版本已经保存的数据没有这个转换，不能直接混用。

按现有sp_vision数学定义：

    R_imu = normalized(q).toRotationMatrix()
    R_gimbal2world = R_gimbal2imubody.transpose() * R_imu * R_gimbal2imubody
    p_gimbal = R_camera2gimbal * p_camera + t_camera2gimbal

R_gimbal2imubody和R_camera2gimbal在YAML中均按行展开9项。
t_camera2gimbal为3项，单位米；算法内部棋盘格点和优化平移使用毫米，输出时除1000。
R_camera2gimbal是相机到云台，不要取反使用；逆变换需同时转换平移，不能只转置旋转。

R_gimbal2imubody默认单位阵，与所选运行配置一致；实际安装轴仍需核对。
ZYX_from_q_deg是观察用欧拉角，在接近Pitch±90°时欧拉角存在奇异性，
四元数本身不因此失效。

相机输出是BGR图像。默认不做180°旋转，不强制设置旧车ROI。
image_width/height、实际硬件Offset、image_rotation_deg必须与内参、自瞄成像一致。
裁剪偏移或图像方向不一致时，即使同样1624×1240也不能直接复用同一内参。

## 5. 时间与静止采集

| 时间字段 | 时钟来源 | 含义 |
|---|---|---|
| sample_time_ms | MCU uint32毫秒 | 云台反馈快照时间，用于连续性检查 |
| received_steady_timestamp_ns | PC steady_clock | 包解码前这轮串口读取完成时刻 |
| image_steady_timestamp_ns | PC steady_clock | 相机SDK缓冲取到图像时刻 |
| image_minus_pose_ms | 同一个PC时钟差 | 图像接收减去所匹配姿态接收时刻 |

这些不是同一个绝对时钟。禁止直接用MCU毫秒与PC纳秒相减。
steady_clock不是Unix时间；跨进程/重启不能当日期比较。
同轮串口读取中的多个包可能具有相同主机接收时间，MCU时间仍各自保留。
相机时刻不是精确曝光时刻；程序不宣称硬件同步。

采用静止窗口+最近接收姿态：默认图像匹配差≤100ms、窗口300ms、
窗口内旋转变化≤0.15°、至少3个样本且时间跨度覆盖完整窗口、
相邻有效样本间隔不超过100ms。
图像时刻之后的样本不会用来证明“图像之前已经静止”。

## 6. 每个采集文件

一个新目录内：

    camera_config.yaml       相机、内参、棋盘格配置副本
    session_config.yaml      协议、姿态、验证状态和会话配置副本
    dataset.json             schema/protocol及实际采集阈值
    actual_image.yaml        实测Width/Height/OffsetX/OffsetY/rotation
    manifest.csv             每张照片的索引和质量汇总
    capture_summary.json     正常退出时写出的总统计和reference_lost
    1.jpg                    原始尺寸照片
    1.txt                    接收时转换到SP FLU的归一化四元数w x y z
    1.pose.json              原始包字段、归一化q、时间及质量
    2.jpg / 2.txt / 2.pose.json ...

程序不向非空目录追加，也不使用--clear删除旧目录。
未正常退出时，capture_summary.json可能不存在；检查已有样本是否齐全。

### N.txt

一行4个十进制数，w x y z，无标题、无逗号。
供现有SP数据格式兼容；包含接收边界FRD→FLU转换后的值，与同名JSON的q_wxyz表示同一个旋转。

### N.pose.json

| 字段 | 来源/说明 |
|---|---|
| schema_version | 固定2，区分历史欧拉角JSON |
| protocol | sentry_5a02 |
| attitude_source | quaternion_wxyz |
| attitude_frame | 固定为sp_flu，表示接收边界已完成FRD→FLU转换 |
| raw_q_wxyz | 线路收到的4个float，未归一化（FRD原始值） |
| q_wxyz | 接收时转换为SP FLU并归一化后的四元数，计算和TXT使用 |
| sample_time_ms | MCU快照毫秒时间 |
| received_index | 本进程非重复合法姿态计数 |
| received_steady_timestamp_ns | 主机收包时刻 |
| image_steady_timestamp_ns | 照片缓冲接收时刻 |
| image_minus_pose_ms | 图像与姿态接收时刻差，可正可负 |
| yaw_rad / pitch_rad | 线路角度取反后的SP FLU角度，不用于重建q |
| yaw_velocity_rad_s / pitch_velocity_rad_s | 线路角速度取反后的SP FLU角速度 |
| bullet_speed_m_s | 裁判最近实测弹速，0合法 |
| pnp_rms_px | 保存时单张照片PnP重投影RMS |
| stationary_motion_deg | 该稳定窗口内最大旋转差 |
| attitude_convention_verified | 采集配置中的人工核对状态 |

JSON中没有伪造的version、flags、sequence和reference_reset。
新版读取明确的schema/source，不会看到yaw/pitch就按旧符号重建q。
JSON与TXT同时存在而姿态不一致时拒绝求解。

### manifest.csv

列顺序：
id、received_steady_timestamp_ns、sample_time_ms、received_index、
yaw_rad、pitch_rad、q_w、q_x、q_y、q_z、pnp_rms_px。
id对应文件名，不是电控序号。详细时间差和稳定质量保存在同名JSON中。

### capture_summary.json

saved_samples、frames_ok、bytes_seen、other_frames、bad_crc8、
bad_crc16、invalid_length、invalid_payload、reference_lost。
CRC错误计数用于定位接收问题；frames_ok包含合法但重复时间戳的帧，
因此它和去重后的received_index不一定相等。

## 7. 求解输出与验证状态

主要字段：
- R_gimbal2imubody：本次采用的固定换基。
- R_camera2gimbal：相机到云台的旋转，9项行优先。
- t_camera2gimbal：相机原点在云台坐标中的位移，3项，米。
- board_inner_corners、board_spacing_mm：标定板参数。
- camera_config_source、session_config_source：求解所用配置路径。
- samples_used：实际保留样本数。
- pose_source：从JSON/TXT读取的姿态数量。
- method、lm_refined、lm_iterations：算法和优化情况。
- fixed_board_reprojection_*_px：固定棋盘格重投影统计。
- bootstrap_t_std_mm、bootstrap_rotation_rms_deg：重采样不确定性估计，不等于实车误差上界。
- diagnostic_only、attitude_convention_verified、validation：报告用途与核对状态。

默认至少20组有效样本，固定棋盘格重投影p95≤2px。
validation=passed表示当前数学/质量/配置核对门槛通过，不代表实车命中验证。
diagnostic_only_unverified表示诊断结果，即使残差小也不可标作正式上车结果。

配置快照优先于项目当前配置；显式覆盖配置不能改变已采数据的成像参数、
协议源和换基矩阵。不会自动写入任何自瞄配置。
