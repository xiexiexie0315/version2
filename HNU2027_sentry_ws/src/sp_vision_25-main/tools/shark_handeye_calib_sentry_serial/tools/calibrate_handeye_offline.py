#!/usr/bin/env python3
"""
历史圆点板离线脚本；当前棋盘格/5A02流程请用build/calibrate_handeye_robust。
离线手眼外参标定脚本
用法:
    python3 tools/calibrate_handeye_offline.py -c configs/calibration.yaml -i assets/img_with_q

依赖:
    pip install numpy opencv-python pyyaml scipy
"""

import argparse
import os
import sys

import cv2
import numpy as np
import yaml

try:
    from scipy.optimize import least_squares
    from scipy.spatial.transform import Rotation
except ImportError:
    print("缺少依赖，请运行: pip install numpy opencv-python pyyaml scipy")
    sys.exit(1)


# ─────────────────────────────────────────────────────────────────────────────
# 配置读取
# ─────────────────────────────────────────────────────────────────────────────

def load_config(config_path: str) -> dict:
    """从 calibration.yaml 读取标定所需参数。"""
    with open(config_path, "r") as f:
        cfg = yaml.safe_load(f)

    required = ["pattern_cols", "pattern_rows", "center_distance_mm",
                "R_gimbal2imubody", "camera_matrix", "distort_coeffs"]
    for key in required:
        if key not in cfg:
            print(f"[ERROR] calibration.yaml 缺少字段: {key}")
            print("        请将 camera_matrix 和 distort_coeffs 添加到 calibration.yaml 后重试。")
            sys.exit(1)

    return {
        "pattern_cols":        int(cfg["pattern_cols"]),
        "pattern_rows":        int(cfg["pattern_rows"]),
        "center_distance_mm":  float(cfg["center_distance_mm"]),
        # R_gimbal2imubody: 行优先 3x3
        "R_gimbal2imubody":    np.array(cfg["R_gimbal2imubody"],
                                        dtype=np.float64).reshape(3, 3),
        "camera_matrix":       np.array(cfg["camera_matrix"],
                                        dtype=np.float64).reshape(3, 3),
        "distort_coeffs":      np.array(cfg["distort_coeffs"], dtype=np.float64),
    }


# ─────────────────────────────────────────────────────────────────────────────
# 工具函数
# ─────────────────────────────────────────────────────────────────────────────

def make_board_points(cols: int, rows: int, dist_mm: float) -> np.ndarray:
    """生成标定板圆点的 3-D 坐标（板坐标系，单位 mm）。
    顺序与 cv2.findCirclesGrid 返回的 2-D 点一一对应：行优先，左上角为原点。
    """
    pts = [[c * dist_mm, r * dist_mm, 0.0]
           for r in range(rows) for c in range(cols)]
    return np.array(pts, dtype=np.float64)  # (N, 3)


def read_quaternion(txt_path: str):
    """
    读取四元数文件，格式: w x y z（与原 C++ 一致）。
    返回 (w, x, y, z) 或 None（任何异常时）。
    """
    if not os.path.exists(txt_path):
        return None
    try:
        with open(txt_path, "r") as f:
            vals = [float(v) for v in f.read().split()]
    except Exception:
        return None

    if len(vals) != 4:
        return None

    w, x, y, z = vals
    if any(np.isnan(v) or np.isinf(v) for v in vals):
        return None

    norm = np.sqrt(w*w + x*x + y*y + z*z)
    if abs(norm - 1.0) > 0.05:   # 模长偏差 > 5% 视为异常
        return None

    return (w, x, y, z)


def quat_to_R_gimbal2world(q_wxyz, R_gimbal2imubody: np.ndarray) -> np.ndarray:
    """
    四元数 → R_gimbal2world，与原 C++ 逻辑完全一致：

        R_imubody2imuabs  = q.toRotationMatrix()
        R_gimbal2world    = R_gimbal2imubody.T @ R_imubody2imuabs @ R_gimbal2imubody

    这是一个相似变换：把 IMU body 坐标系下的绝对旋转，
    转换成以 gimbal 坐标系为基准的世界旋转矩阵。
    """
    w, x, y, z = q_wxyz
    # scipy Rotation 使用 [x, y, z, w] 顺序
    R_imubody2imuabs = Rotation.from_quat([x, y, z, w]).as_matrix()
    return R_gimbal2imubody.T @ R_imubody2imuabs @ R_gimbal2imubody


def pnp_reproj_error(rvec, tvec, board_pts, img_pts,
                     camera_matrix, distort_coeffs) -> float:
    """计算单张图的 PnP 重投影 RMS 误差（单位 px）。"""
    proj, _ = cv2.projectPoints(board_pts, rvec, tvec,
                                camera_matrix, distort_coeffs)
    diff = proj.reshape(-1, 2) - img_pts
    return float(np.sqrt(np.mean(np.sum(diff**2, axis=1))))


# ─────────────────────────────────────────────────────────────────────────────
# 数据加载
# ─────────────────────────────────────────────────────────────────────────────

def load_data(input_folder: str, cfg: dict, reproj_thresh: float):
    """
    遍历 input_folder 中的 i.jpg / i.txt，返回有效样本列表。

    每个样本字典包含:
        idx            : 文件编号
        R_gimbal2world : (3,3) ndarray，云台到世界的旋转
        rvec           : (3,)  ndarray，标定板到相机的 Rodrigues 旋转（mm 尺度）
        tvec           : (3,)  ndarray，标定板到相机的平移（mm）
        img_pts        : (N,2) ndarray，识别到的圆点像素坐标
    """
    board_pts    = make_board_points(cfg["pattern_cols"], cfg["pattern_rows"],
                                     cfg["center_distance_mm"])
    pattern_size = (cfg["pattern_cols"], cfg["pattern_rows"])
    K            = cfg["camera_matrix"]
    D            = cfg["distort_coeffs"]
    R_g2b        = cfg["R_gimbal2imubody"]

    samples  = []
    n_skip   = 0

    for i in range(1, 100000):
        img_path = os.path.join(input_folder, f"{i}.jpg")
        txt_path = os.path.join(input_folder, f"{i}.txt")

        if not os.path.exists(img_path):
            break   # 连续编号，第一个缺失即停止

        # ── 四元数 ──────────────────────────────────────────────────────────
        q = read_quaternion(txt_path)
        if q is None:
            print(f"[WARN ] [{i:3d}] 四元数读取失败或异常，跳过")
            n_skip += 1
            continue

        w, x, y, z = q
        norm = np.sqrt(w*w + x*x + y*y + z*z)
        R_g2w = quat_to_R_gimbal2world(q, R_g2b)
        ypr   = Rotation.from_matrix(R_g2w).as_euler("ZYX", degrees=True)

        # ── 图片 ────────────────────────────────────────────────────────────
        img = cv2.imread(img_path)
        if img is None:
            print(f"[WARN ] [{i:3d}] 图片读取失败，跳过")
            n_skip += 1
            continue

        # ── 标定板识别 ───────────────────────────────────────────────────────
        ok, centers_2d = cv2.findCirclesGrid(
            img, pattern_size, flags=cv2.CALIB_CB_SYMMETRIC_GRID)

        if not ok:
            print(f"[SKIP ] [{i:3d}] 标定板识别失败 | "
                  f"q_norm={norm:.4f} | "
                  f"yaw={ypr[0]:6.1f} pitch={ypr[1]:6.1f} roll={ypr[2]:6.1f}")
            n_skip += 1
            continue

        centers_2d = centers_2d.reshape(-1, 2)

        # ── PnP ─────────────────────────────────────────────────────────────
        pnp_ok, rvec, tvec = cv2.solvePnP(
            board_pts, centers_2d, K, D, flags=cv2.SOLVEPNP_IPPE)

        if not pnp_ok:
            print(f"[SKIP ] [{i:3d}] solvePnP 失败，跳过")
            n_skip += 1
            continue

        rvec = rvec.flatten()
        tvec = tvec.flatten()

        # ── 重投影误差过滤 ───────────────────────────────────────────────────
        err = pnp_reproj_error(rvec, tvec, board_pts, centers_2d, K, D)
        tag = "OK    " if err <= reproj_thresh else "OUTLIER"

        print(f"[{tag}] [{i:3d}] q_norm={norm:.4f} | "
              f"yaw={ypr[0]:6.1f} pitch={ypr[1]:6.1f} roll={ypr[2]:6.1f} | "
              f"reproj={err:.3f} px")

        if err > reproj_thresh:
            n_skip += 1
            continue

        samples.append({
            "idx":            i,
            "R_gimbal2world": R_g2w,
            "rvec":           rvec,
            "tvec":           tvec,
            "img_pts":        centers_2d,
        })

    return samples, n_skip, board_pts


# ─────────────────────────────────────────────────────────────────────────────
# 优化：参数打包 / 解包
# ─────────────────────────────────────────────────────────────────────────────

def pack(r_c2g, t_c2g_mm, board_poses) -> np.ndarray:
    """
    将所有优化变量打包成一维向量。

    布局（每段 3 个元素）:
        [r_c2g | t_c2g_mm | r_b2w_0 | t_b2w_0 | r_b2w_1 | t_b2w_1 | ...]
    """
    x = list(r_c2g) + list(t_c2g_mm)
    for r, t in board_poses:
        x += list(r) + list(t)
    return np.array(x, dtype=np.float64)


def unpack(x: np.ndarray, n: int):
    """从一维向量解包优化变量，返回 (r_c2g, t_c2g_mm, board_poses)。"""
    r_c2g    = x[0:3]
    t_c2g_mm = x[3:6]
    poses    = [(x[6 + i*6 : 6 + i*6 + 3],
                 x[6 + i*6 + 3 : 6 + i*6 + 6]) for i in range(n)]
    return r_c2g, t_c2g_mm, poses


# ─────────────────────────────────────────────────────────────────────────────
# 优化：残差函数
# ─────────────────────────────────────────────────────────────────────────────

def residuals_fn(x: np.ndarray, samples, board_pts: np.ndarray,
                 K: np.ndarray, D: np.ndarray) -> np.ndarray:
    """
    计算所有样本的重投影残差，供 scipy.optimize.least_squares 使用。

    坐标变换链（平移单位均为 mm）:

        p_board
          ↓  [R_board2world, t_board2world]   （每张图独立，待优化）
        p_world
          ↓  R_gimbal2world.T                 （t_gimbal2world = 0，云台在世界原点）
        p_gimbal
          ↓  R_camera2gimbal.T @ (· - t_camera2gimbal)   （待优化外参）
        p_camera
          ↓  camera_matrix + distort_coeffs
        pixel

    残差 = 投影像素 - 观测像素，每个圆点贡献 (dx, dy) 两个标量。
    """
    n = len(samples)
    r_c2g, t_c2g_mm, board_poses = unpack(x, n)

    R_c2g = cv2.Rodrigues(r_c2g)[0]   # camera → gimbal 的旋转矩阵

    all_res = []

    for i, sample in enumerate(samples):
        R_g2w  = sample["R_gimbal2world"]   # gimbal → world
        img_pts = sample["img_pts"]          # 观测像素坐标 (N, 2)

        r_b2w, t_b2w_mm = board_poses[i]
        R_b2w = cv2.Rodrigues(r_b2w)[0]     # board → world

        # 1. 标定板坐标系 → 世界坐标系
        #    p_world = R_b2w @ p_board + t_b2w   (N×3)
        p_world = (R_b2w @ board_pts.T).T + t_b2w_mm   # (N, 3)

        # 2. 世界坐标系 → 云台坐标系
        #    t_gimbal2world = 0，故 p_gimbal = R_gimbal2world.T @ p_world
        p_gimbal = (R_g2w.T @ p_world.T).T             # (N, 3)

        # 3. 云台坐标系 → 相机坐标系
        #    p_gimbal = R_c2g @ p_camera + t_c2g
        #    → p_camera = R_c2g.T @ (p_gimbal - t_c2g)
        p_camera = (R_c2g.T @ (p_gimbal - t_c2g_mm).T).T   # (N, 3)

        # 4. 相机坐标系 → 像素（含畸变）
        #    用 rvec=0, tvec=0 表示点已在相机坐标系下，直接投影
        proj, _ = cv2.projectPoints(
            p_camera.reshape(-1, 1, 3),
            np.zeros(3), np.zeros(3), K, D)
        proj = proj.reshape(-1, 2)   # (N, 2)

        # 5. 残差 = 投影 - 观测，展平为一维
        res = (proj - img_pts).flatten()   # (2N,)
        all_res.append(res)

    return np.concatenate(all_res)


# ─────────────────────────────────────────────────────────────────────────────
# 初始化
# ─────────────────────────────────────────────────────────────────────────────

def initialize(samples, board_pts: np.ndarray):
    """
    初始化优化变量。

    假设初始外参为 R_camera2gimbal = I，t_camera2gimbal = 0，
    则 p_camera = R_gimbal2world.T @ p_world，
    与 PnP 结果联立得每张图的 R_board2world 和 t_board2world：

        R_board2world = R_gimbal2world @ R_board2camera
        t_board2world = R_gimbal2world @ t_board2camera
    """
    r_c2g_init = np.zeros(3)
    t_c2g_init = np.zeros(3)

    board_poses_init = []
    for s in samples:
        R_g2w = s["R_gimbal2world"]
        R_b2c = cv2.Rodrigues(s["rvec"])[0]   # board → camera
        t_b2c = s["tvec"]                       # mm

        R_b2w = R_g2w @ R_b2c
        t_b2w = R_g2w @ t_b2c

        r_b2w = cv2.Rodrigues(R_b2w)[0].flatten()
        board_poses_init.append((r_b2w, t_b2w))

    return r_c2g_init, t_c2g_init, board_poses_init


# ─────────────────────────────────────────────────────────────────────────────
# 主流程
# ─────────────────────────────────────────────────────────────────────────────

def main():
    parser = argparse.ArgumentParser(
        description="离线手眼外参标定（整体重投影优化，Huber 鲁棒核）")
    parser.add_argument("-c", "--config", default="configs/calibration.yaml",
                        help="calibration.yaml 路径")
    parser.add_argument("-i", "--input",  default="assets/img_with_q",
                        help="图片和四元数文件夹路径")
    parser.add_argument("--reproj-thresh", type=float, default=1.0,
                        help="单张图 PnP 重投影误差阈值（px），超过则剔除，默认 1.0")
    args = parser.parse_args()

    # ── 读取配置 ─────────────────────────────────────────────────────────────
    print(f"[INFO] 读取配置: {args.config}")
    cfg = load_config(args.config)
    if cfg.get("board_type", "symmetric_circles") != "symmetric_circles":
        raise SystemExit("历史脚本仅支持圆点板；当前棋盘格请使用build/calibrate_handeye_robust")

    print(f"[INFO] 标定板: {cfg['pattern_cols']} × {cfg['pattern_rows']}，"
          f"间距 {cfg['center_distance_mm']} mm")

    # ── 读取数据 ─────────────────────────────────────────────────────────────
    print(f"\n[INFO] 读取数据: {args.input}")
    samples, n_skip, board_pts = load_data(
        args.input, cfg, reproj_thresh=args.reproj_thresh)

    n_valid = len(samples)
    print(f"\n[INFO] 有效样本: {n_valid}，跳过/剔除: {n_skip}")

    if n_valid < 3:
        print("[ERROR] 有效样本不足 3 张，无法标定，请检查数据或放宽 --reproj-thresh")
        sys.exit(1)

    # ── 初始化 ───────────────────────────────────────────────────────────────
    r_c2g_init, t_c2g_init, board_poses_init = initialize(samples, board_pts)
    x0 = pack(r_c2g_init, t_c2g_init, board_poses_init)

    # 打印初始残差供参考
    res0 = residuals_fn(x0, samples, board_pts, cfg["camera_matrix"], cfg["distort_coeffs"])
    rms0 = float(np.sqrt(np.mean(res0[0::2]**2 + res0[1::2]**2)))
    print(f"[OPT ] 初始 RMS 重投影误差: {rms0:.4f} px")
    print(f"[OPT ] 优化变量维度: {len(x0)}（外参 6 + 每张图 6×{n_valid}）")

    # ── 优化 ─────────────────────────────────────────────────────────────────
    print("[OPT ] 开始 least_squares 优化（loss=huber）...")
    result = least_squares(
        residuals_fn,
        x0,
        args=(samples, board_pts, cfg["camera_matrix"], cfg["distort_coeffs"]),
        loss="huber",
        f_scale=1.0,       # Huber 阈值：1 px 以内按 L2，以外按 L1
        method="trf",
        max_nfev=10000,
        verbose=1,
    )

    # ── 解包结果 ─────────────────────────────────────────────────────────────
    r_c2g_opt, t_c2g_mm_opt, _ = unpack(result.x, n_valid)
    R_c2g = cv2.Rodrigues(r_c2g_opt)[0]
    t_c2g_m = t_c2g_mm_opt / 1000.0   # mm → m

    # ── 最终 RMS ─────────────────────────────────────────────────────────────
    res_final = result.fun
    rms_final = float(np.sqrt(np.mean(res_final[0::2]**2 + res_final[1::2]**2)))

    # ── 输出 ─────────────────────────────────────────────────────────────────
    sep = "=" * 62
    print(f"\n{sep}")
    print(f"  有效图片: {n_valid}    跳过/剔除: {n_skip}")
    print(f"  最终 RMS 重投影误差: {rms_final:.4f} px")

    t_norm = float(np.linalg.norm(t_c2g_m))
    if t_norm > 0.3:
        print(f"\n  !! WARNING: t_camera2gimbal 模长 = {t_norm:.4f} m，"
              f"超过 0.3 m，外参平移量疑似不合理！")
        print(f"  !! 请检查：四元数坐标系约定、R_gimbal2imubody 是否正确、"
              f"标定板尺寸单位是否为 mm。")
    else:
        print(f"  t_camera2gimbal 模长: {t_norm:.4f} m  (正常)")

    # 计算相机相对于理想安装方向的偏角（与原 C++ 一致）
    R_gimbal2ideal = np.array([[0, -1, 0],
                                [0,  0, -1],
                                [1,  0,  0]], dtype=np.float64)
    R_c2ideal = R_gimbal2ideal @ R_c2g
    ypr = Rotation.from_matrix(R_c2ideal).as_euler("ZYX", degrees=True)
    print(f"  相机安装偏角: yaw={ypr[0]:.2f}° pitch={ypr[1]:.2f}° roll={ypr[2]:.2f}°")

    R_flat = R_c2g.flatten().tolist()
    t_flat = t_c2g_m.flatten().tolist()

    print(f"\n  # 可直接复制到 yaml 的结果:")
    print(f"  R_camera2gimbal: {R_flat}")
    print(f"  t_camera2gimbal: {t_flat}")
    print(sep)


if __name__ == "__main__":
    main()
