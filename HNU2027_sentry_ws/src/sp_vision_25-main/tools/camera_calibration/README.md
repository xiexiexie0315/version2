# 独立内参标定工具：小电脑操作说明

适用目录：`/home/robomaster/version2/HNU2027_sentry_ws/src/sp_vision_25-main/tools/camera_calibration`。

两个程序各做一件事：`capture.py` 负责采图，`calibrate.py` 负责用照片解算内参。
本工具使用 Python（编程语言名称，不是缩写），调用 OpenCV（Open Source Computer Vision
Library，开源计算机视觉库）的标定函数；不需要编译原项目，也不需要先启动其他项目程序。

## 1. 这台小电脑还要安装什么？

**目前不用额外安装，直接使用现有环境。** 2026-12-14 已在小电脑上核对：

| 项目 | 已有环境 | 用途 |
|---|---|---|
| Ubuntu（乌班图操作系统，名称不是缩写） | 22.04.5 | 小电脑操作系统 |
| Python | 3.10.12，启动命令为 `python3` | 执行两个程序 |
| OpenCV | 4.5.4，导入名为 `cv2` | 读写图片、检测角点、解算和预览 |
| NumPy（Numerical Python，数值计算库） | 1.21.5 | 数组及矩阵计算 |
| PyYAML（Python 的 YAML 解析库） | 5.4.1，导入名为 `yaml` | 读写配置 |
| Matplotlib（绘图库名称，不是缩写） | 3.5.1 | 保存误差柱状图 |
| 海康相机开发包 | 已安装，官方接口位于 `/opt/MVS/Samples/64/Python/MvImport` | 连接海康相机 |

已有验证：56 张照片全部参与解算，平均重投影误差约 0.1313 像素；相机接口能枚举到
序列号 `DA3860587`。已在这台机器修正窗口状态判断，并实测打开相机、保持预览、定时
保存两张 1624×1240 照片及自动结束；窗口关闭事件和交互查看保持显示、退出也已检查。
两张实拍验证不代表完整 40 张会话或人工按 `s` 保存已经实测，正式采集仍应先检查预览。

`requirements.txt` 是另建环境时的安装清单，部分版本要求高于这台机器已经实测可用的
版本。它不是启动程序时的版本检查；目前不用为了满足清单而升级现有环境。
也不用加载原项目环境、启动通信程序或重新编译。

## 2. 在哪里输入命令？先进入工具目录

在小电脑的图形桌面中打开终端，可以按 `Ctrl+Alt+T`。逐条输入命令，每条按回车执行。
采图和交互查看会打开图片窗口，需要图形桌面；只用没有图形显示的远程终端可做离线解算。

```bash
cd /home/robomaster/version2/HNU2027_sentry_ws/src/sp_vision_25-main/tools/camera_calibration
pwd
```

`cd` 是 Change Directory（切换目录）；第一条命令让终端进入本工具目录。
`pwd` 是 Print Working Directory（打印当前工作目录）；第二条应显示上面的完整路径。
后续命令都在这个目录执行，使用 `python3`，不要把小电脑命令中的它改成 `python`。

可以先显示帮助，它不会打开相机：

```bash
python3 capture.py --help
python3 calibrate.py --help
```

`--help` 表示显示参数说明。不要直接复制终端前面的提示符，也不要复制代码块边框。

## 3. 拍照前确认相机与配置

先退出其他正在采集这台相机的程序，确保相机连接或转发到小电脑。不要让本机的采集软件
和小电脑程序同时占用相机。让相机固定，先确定镜头对焦、光圈并锁紧，再拍整套标定照片。

### 3.1 只检查能否识别相机

```bash
python3 capture.py --list
```

`--list` 只枚举设备，不打开相机、不取图。应看到序列号 `DA3860587`，并显示找到一台相机。
找到设备不等于已经能成功采图；下一步启动预览才会打开相机。

### 3.2 需要调整时，只编辑本工具的 settings.yaml

用文本编辑器打开当前目录的 `settings.yaml`。若使用终端编辑器，可运行：

```bash
nano settings.yaml
```

nano 是终端文本编辑器名称。编辑后按 `Ctrl+O`，按回车确认保存，再按 `Ctrl+X` 退出。
配置缩进使用空格。当前默认值如下：

```yaml
board:
  squares_cols: 12
  squares_rows: 9
  square_size_mm: 30.0

camera:
  serial: ""
  exposure_ms: 20.807
  gain: 16.9089
  expected_width: 1624
  expected_height: 1240
  sdk_python_path: ""

calibration:
  estimate_tangential: false
```

| 配置项 | 含义与操作 |
|---|---|
| `squares_cols`、`squares_rows` | 横纵方格数。你们填 12、9，程序自动得到 11×8 个内部角点，不能再减一填写 |
| `square_size_mm` | 单格实际边长，单位毫米；你们是 30 |
| `serial` | 相机序列号。留空时只在发现唯一相机时自动选择，也可填写 `DA3860587` |
| `exposure_ms` | Exposure Time in Milliseconds，毫秒曝光时间。20.807 毫秒等于 20807 微秒 |
| `gain` | Gain，增益，单位分贝。增大通常更亮，也会放大噪声 |
| `expected_width`、`expected_height` | 期望收到的宽、高；这里只核验，不会把图缩放到这个尺寸 |
| `sdk_python_path` | 海康官方接口目录；这台机器可自动找到，通常留空 |
| `estimate_tangential` | 是否估计切向畸变。默认 `false` 为不估计，与之前保存的标定模型一致 |

20.807 毫秒和 16.9089 分贝来自之前的采图记录，不保证现在的光线、光圈下仍合适。
先看预览，调整到棋盘格清晰、白格不过曝、黑白边界分明再正式拍。需要改设置时，
先退出采图，修改并保存配置，再重新启动；运行中修改文件不会即时生效。

启动采图会把这份配置的曝光、增益写入相机，并关闭自动曝光、自动增益及外部触发。
退出时不自动恢复相机此前的参数；其他采集程序启动后也可能覆盖这些数值。
本工具默认不读取原项目的 `configs/calibration.yaml` 或其他手眼标定目录的配置。

画幅不一致会停止，不会强行缩放。不要只为消除报错就修改期望尺寸；先确认实际传感器
裁剪、采样方式及后续使用方式一致。相同宽高也不一定意味着相同裁剪区域。

## 4. 开始采图：自动和手动选一种

### 4.1 一个人操作：自动拍 40 张

第一次可直接执行：

```bash
python3 capture.py --serial DA3860587 --interval 5 --delay 10 --count 40 --output output/photos_01
```

命令含义：

- `--serial DA3860587`：选择这台相机。
- `--delay 10`：取得首帧、准备预览后，等待约 10 秒再保存第一张，给你时间拿好棋盘格。
- `--interval 5`：每次保存后，至少再等约 5 秒保存下一张；实际还受采集及处理耗时影响。
- `--count 40`：保存 40 张后结束。手动按键保存的张数也计入总数。
- `--output output/photos_01`：照片放入本工具目录下的 `output/photos_01`。

观察预览中的倒计时。拍摄前停稳，拍完一张后再改变板的位置和倾角，避免保存移动模糊的照片。
让棋盘格覆盖中心、四周和边缘，兼顾不同距离及左右、上下倾斜；不要只在原地平面内旋转。
保持镜头对焦、光圈和相机成像几何模式不变，尽量让完整棋盘格留在画面内。

预览窗口中的字义：Original 为原图尺寸，Saved 为已保存张数，Next 为距下次保存的秒数。
采集中单击预览窗口使它获得键盘焦点；按 `q` 或 `Esc` 退出，也可关闭窗口。
Esc 是 Escape（退出键）。已保存的照片保留。最后一张保存后程序自动关闭窗口。

**重复拍另一批时，把输出目录改成 `output/photos_02` 等新名字。非空目录会拒绝写入。**
若省略 `--output`，程序会在本目录的 `output` 下自动创建带时间的新文件夹。

### 4.2 手动拍：按一次 s 保存一张

```bash
python3 capture.py --serial DA3860587 --count 0 --output output/photos_manual_01
```

这里没有 `--interval`，因此不会自动拍。`--count 0` 表示不限保存张数。
单击预览窗口，按 `s` 保存当前帧；终端应显示已保存文件名。按 `q` 或 `Esc` 退出。
保存后不要去原照片上加字、缩放或再次压缩，再直接用这批照片解算。

### 4.3 可选：预览棋盘格检测点

在采图命令末尾增加 `--check-board` 即可，例如：

```bash
python3 capture.py --serial DA3860587 --count 0 --output output/photos_check_01 --check-board
```

检测标记只叠加在预览副本上，保存照片不带标记。此选项可能降低预览速度。
**它只辅助观察，不会自动筛选照片；没有检测到棋盘格时也仍然可以保存。**

## 5. 照片保存在哪？怎样确认原尺寸？

按自动采图示例，原照片在：

```text
/home/robomaster/version2/HNU2027_sentry_ws/src/sp_vision_25-main/tools/camera_calibration/output/photos_01
```

可以用文件管理器进入，也可在图形桌面的终端执行：

```bash
xdg-open output/photos_01
```

`xdg-open` 是用桌面默认应用打开文件或文件夹的命令。
照片从 `0001.png` 起连续编号。查看图片属性，应是 1624×1240；终端也会打印实际画幅。
PNG（Portable Network Graphics，便携式网络图形）是无损编码，原尺寸图像不会因预览缩小而缩小。
保存的是经海康官方接口转换后的 8 位三通道彩色图，不是未经转换的传感器字节流。
保存前不叠字、不绘制检测点、不做几何缩放；显示窗口大小不影响保存分辨率。

`capture_manifest.json` 保存相机、几何节点、设置值和逐张图片清单，不是照片。
JSON 的全称为 JavaScript Object Notation，中文为 JavaScript 对象表示法；
JavaScript 是编程语言名称，不是缩写。清单中的设置值不等于每个相机节点的完整实时读回。

## 6. 解算刚才的照片

采图结束后，仍在同一个工具目录的终端中执行：

```bash
python3 calibrate.py --input output/photos_01 --output output/result_01
```

`--input` 是输入照片目录，`--output` 是结果的新目录。不要把结果目录和照片目录设成同一个。
程序逐张检测，终端会显示接受或未检测到完整棋盘格。当前要求每张完整识别 88 个内部角点；
未识别完整的照片不参与计算，但不会删除。至少需要 3 张有效照片，实用时应增加充分变化的姿态。

最后终端会显示参与张数、平均重投影误差、均方根误差、内参和结果目录。
默认只写文件，不自动弹出误差图；下一节说明怎样打开。
重复计算时换一个新结果目录，例如 `output/result_02`，原结果会保留。

### 6.1 已有照片也能直接算

把同一批已有照片放到小电脑可访问的某个文件夹，再将 `--input` 换成那个文件夹的路径即可。
路径带空格或中文时用英文双引号包住。输入目录可含照片以外的文件，程序会忽略它们。
不会递归查找子文件夹；照片直接放在输入目录内即可，文件名不必连续编号。
同一批图片宽高必须一致，也应来自相同成像几何模式和固定的镜头设置。

**电脑上的 `F:/sentry/内参标定` 是本机盘符路径，小电脑不能直接访问这个路径。**
需要先复制照片到小电脑，或者使用已经挂载且可访问的共享目录。

## 7. 看误差图、角点图和最终内参

按上述结果目录示例：

```bash
xdg-open output/result_01/reprojection_errors.png
xdg-open output/result_01/overlays
cat output/result_01/intrinsics.yaml
```

前两条分别打开误差柱状图和角点图文件夹；第三条把最终内参内容显示在终端。

| 文件 | 内容及怎么看 |
|---|---|
| `reprojection_errors.png` | 每张图片的平均重投影误差。虚线是总体平均值，不是合格阈值 |
| `per_image_errors.csv` | 图片编号、原文件名、是否参与计算，以及平均、均方根、最大角点误差 |
| `overlays/` | 原尺寸叠加图。绿色圆圈是检测点，红色十字是重投影点 |
| `intrinsics.yaml` | `camera_matrix` 相机内参矩阵和 `distort_coeffs` 畸变系数 |
| `calibration_details.yaml` | 图像尺寸、模型、参数估计标准误差，以及各张标定板相对相机的位姿 |

内参矩阵的九个数按行排列，畸变系数顺序为 `[k1,k2,p1,p2,k3]`。
`camera_matrix` 的含义是 Camera Intrinsic Matrix（相机内参矩阵）；
`distort_coeffs` 的含义是 Distortion Coefficients（畸变系数）。
输出已经是开源视觉库左上像素中心为 `(0,0)` 的坐标约定，**不需要再把主点减一**。
输出不会自动写入原项目配置。

### 7.1 想用程序逐张翻看角点图

解算命令增加 `--review`，使用一个新的结果目录：

```bash
python3 calibrate.py --input output/photos_01 --output output/result_review_01 --review
```

这会重新计算、保存结果，然后打开交互窗口。窗口获得焦点后，按 `n` 或空格下一张，
`p` 上一张，`q` 或 `Esc` 退出。若只是查看已经生成的旧结果，直接打开图片，不必重新计算。

### 7.2 确认某张有问题，怎样排除后重算？

先在误差表中找到编号和原文件名，再用 `--exclude`，例如：

```bash
python3 calibrate.py --input output/photos_01 --output output/result_02 --exclude 12,27
```

表示本次计算排除编号 12 和 27。照片不会被删除。编号来自当前输入文件列表的自然排序，
不要直接照搬其他软件的图片编号。若增删了输入文件，应重新核对编号。
不要只为了降低总体误差而连续删除边缘、大倾角照片，要检查模糊、反光、板弯曲或检测错误。

## 8. 常见问题

| 情况 | 处理方法 |
|---|---|
| 找不到脚本文件 | 先执行第 2 节的完整 `cd` 命令，再用 `pwd` 确认目录 |
| 找到 0 台相机，或打不开相机 | 检查连接/转发给了哪台电脑，并退出其他占用相机的程序；先执行 `--list` |
| 曝光太亮或太暗 | 退出采图，只调整本工具 `settings.yaml` 的曝光、增益后重启，先不要为亮度问题改对焦 |
| 实际画幅与期望不一致 | 核对相机采集几何设置；不能通过缩放照片或随意改期望尺寸来混用标定 |
| 按 s、q 没反应 | 单击预览窗口，切换为英文输入法，再按键；不要把按键输入到了终端 |
| 打印原图尺寸后立即退出且没保存照片 | 旧版窗口判断在这台机器的图形后端上会误判关闭；请确认 `common.py`、`capture.py`、`calibrate.py` 已同步修正版。这不是需要升级依赖的提示 |
| 输出目录非空 | 换新目录名；程序不会覆盖原照片或已有结果 |
| 未检测到完整棋盘格 | 确认是 12×9 个方格、完整出现在画面中，且不模糊、不过曝；检查 30 毫米单格配置 |
| 没有预览窗口或图形显示报错 | 在小电脑图形桌面的终端运行采图和 `--review`；无图形显示时仅做默认离线解算 |

### 8.1 提示缺少依赖

这台机器已安装依赖，先检查是否用了其他解释器或虚拟环境。可运行：

```bash
python3 -c "import cv2, numpy, yaml, matplotlib; print('OK')"
```

正常会显示 OK（成功）。若在另一台同版本系统中确实缺库，可通过系统软件包安装：

```bash
sudo apt update
sudo apt install python3-opencv python3-numpy python3-yaml python3-matplotlib
```

以上是供缺库机器使用的安装步骤，当前小电脑不用重复执行。`sudo` 表示以管理权限执行，
`apt` 是 Advanced Package Tool（高级软件包工具）。
只做照片解算不需要海康开发包；实际采图还需要海康 MVS（Machine Vision Software，
机器视觉软件）提供的 SDK（Software Development Kit，软件开发工具包）。

### 8.2 找不到海康官方接口

这台机器已发现接口目录。若自动查找失败，可以显式指定，先只枚举验证：

```bash
python3 capture.py --list --sdk-python-path /opt/MVS/Samples/64/Python/MvImport
```

这只指定官方 Python 接口位置，不是安装运行库。仍加载失败时，应核对海康安装包的
运行库环境，不要用额外安装一个同名 Python 包来替代官方驱动。

### 8.3 出现此前测试遇到的加速缓存错误

默认路径已能解算完成；若看到 `CL_INVALID_BINARY` 加速缓存错误，可只对当前命令关闭
OpenCL（Open Computing Language，开放计算语言）这一可选加速，再运行：

```bash
OPENCV_OPENCL_RUNTIME=disabled python3 calibrate.py --input output/photos_01 --output output/result_cpu_01
```

这仅改变当前进程的环境，不改系统设置。CPU 是 Central Processing Unit（中央处理器）。
这种模式已在这台小电脑完成过 56 张照片的解算，没有该错误。

## 9. 求解方法与误差含义

程序在原尺寸图像上检测角点，优先使用基于扇区的检测器；不成功时回退为普通检测与
亚像素细化。保存和求解都不用预览缩小后的图像。旧版本视觉库没有前一种检测器时也会回退。

默认估计两个径向畸变系数，固定第三个径向系数和切向系数为零，与此前
MATLAB（MATrix LABoratory，矩阵实验室）的模型设置一致。若增加
`--estimate-tangential`，会额外估计切向系数；这属于改变模型，不能只用训练照片误差判断更准确。
优化采用非线性最小二乘，最多迭代 100 次，停止精度为 `1e-9`。

平均重投影误差是有效角点检测位置与计算投影位置距离的算术平均；
RMS（Root Mean Square，均方根）误差先对距离平方平均，再开方，因此不要混着比较。
参数 Standard Error（标准误差）反映模型假设下的估计不确定性；固定参数的零值不代表
镜头真实参数已经被验证无误差。较低重投影误差不等于已知真实空间误差是多少毫米。

各张照片的位姿是标定板相对相机的位姿，不是相机到云台的手眼标定结果。
本工具只做相机内参，不采集姿态通信，不计算手眼变换，也不自动写回项目配置。

补充文件格式名称：YAML 是 YAML Ain't Markup Language（YAML 不是标记语言）；
CSV 是 Comma-Separated Values（逗号分隔值）。颜色转换输出的 BGR 是 Blue Green Red
（蓝、绿、红通道顺序）。除用户用 `--output` 指定其他新目录外，输出均保存在本工具的目录内。
