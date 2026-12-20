"""离线棋盘格内参解算。只写新输出目录，不修改项目配置或输入照片。"""
from __future__ import annotations

import argparse
import csv
from pathlib import Path
import sys

import cv2
import numpy as np
import yaml

from common import DEFAULT_CONFIG, find_corners, image_paths, load_settings, output_directory, preview_size, read_image, window_is_open, write_png


def error_plot(records, mean_error, destination):
    import matplotlib
    matplotlib.use("Agg")
    from matplotlib import pyplot as plt
    from matplotlib import font_manager
    available = {f.name for f in font_manager.fontManager.ttflist}
    font = next((n for n in ("Microsoft YaHei", "SimHei", "Noto Sans CJK SC") if n in available), None)
    if font:
        plt.rcParams["font.sans-serif"] = [font]
        plt.rcParams["axes.unicode_minus"] = False
    figure, axis = plt.subplots(figsize=(max(10, len(records) * 0.22), 5))
    accepted = [r for r in records if r["status"] == "accepted"]
    axis.bar([r["image_id"] for r in accepted], [r["mean_error_px"] for r in accepted], color="#2386c8")
    axis.axhline(mean_error, color="#dd7d00", linestyle="--",
                 label=(f"总体平均 {mean_error:.4f} 像素" if font else f"Overall mean {mean_error:.4f} pixels"))
    axis.set(xlabel="图片编号，见误差表" if font else "Image ID (see CSV)",
             ylabel="平均重投影误差 / 像素" if font else "Mean reprojection error / pixels",
             title="逐张平均重投影误差" if font else "Mean reprojection error per image")
    axis.set_ylim(bottom=0)
    axis.legend()
    figure.tight_layout()
    figure.savefig(destination, dpi=160)
    plt.close(figure)


def overlay(path, measured, projected):
    image = read_image(path)
    if image is None:
        raise RuntimeError(f"绘制叠加图时无法读取 {path}")
    for p, q in zip(measured.reshape(-1, 2), projected.reshape(-1, 2)):
        cv2.circle(image, tuple(np.rint(p).astype(int)), 4, (0, 255, 0), 1, cv2.LINE_AA)
        cv2.drawMarker(image, tuple(np.rint(q).astype(int)), (0, 0, 255), cv2.MARKER_CROSS, 7, 1, cv2.LINE_AA)
    cv2.putText(image, "Green: detected | Red: reprojected", (15, 28),
                cv2.FONT_HERSHEY_SIMPLEX, 0.65, (255, 255, 255), 2)
    return image


def review(paths):
    index = 0
    window = "Reprojection review - n/p: next/previous, q: quit"
    try:
        while paths:
            image = read_image(paths[index])
            cv2.imshow(window, preview_size(image))
            key = cv2.waitKey(100) & 0xFF
            if key in (ord("q"), 27) or not window_is_open(window):
                break
            if key in (ord("n"), ord(" ")):
                index = (index + 1) % len(paths)
            elif key == ord("p"):
                index = (index - 1) % len(paths)
    finally:
        cv2.destroyAllWindows()


def main():
    parser = argparse.ArgumentParser(description="12×9 方格、30 毫米棋盘格内参解算，保留原始图片")
    parser.add_argument("--input", required=True, help="原始照片所在目录，支持中文路径和原文件名")
    parser.add_argument("--config", default=str(DEFAULT_CONFIG), help="本工具配置文件")
    parser.add_argument("--output", help="解算结果的新目录，省略时自动创建")
    parser.add_argument("--exclude", default="", help="按自然文件名排序后的图片编号，例如 44,54。只排除，不删除")
    parser.add_argument("--estimate-tangential", action="store_true", help="额外估计切向畸变 p1、p2")
    parser.add_argument("--no-overlays", action="store_true", help="不保存逐张角点叠加图")
    parser.add_argument("--review", action="store_true", help="计算后逐张查看叠加图，n/p 切换，q 退出")
    args = parser.parse_args()
    if args.review and args.no_overlays:
        parser.error("--review 需要保存叠加图，请移除 --no-overlays")
    settings, board = load_settings(args.config)
    paths = image_paths(args.input)
    if not paths:
        raise ValueError("输入目录没有支持的图像文件")
    excluded = {int(n.strip()) for n in args.exclude.split(",") if n.strip()}
    if any(i < 1 or i > len(paths) for i in excluded):
        raise ValueError(f"排除编号应在 1 至 {len(paths)} 之间")
    records, accepted, points = [], [], []
    image_size = None
    print(f"方格 {board.squares_cols}×{board.squares_rows}，内部角点 {board.pattern}，间距 {board.square_size_mm} 毫米", flush=True)
    for image_id, path in enumerate(paths, 1):
        record = {"image_id": image_id, "filename": path.name, "status": "excluded"}
        records.append(record)
        if image_id in excluded:
            print(f"[{image_id}/{len(paths)}] 排除 {path.name}", flush=True)
            continue
        gray = read_image(path, cv2.IMREAD_GRAYSCALE)
        if gray is None:
            record["status"] = "unreadable"
            print(f"[{image_id}/{len(paths)}] 无法读取 {path.name}", flush=True)
            continue
        size = (gray.shape[1], gray.shape[0])
        if image_size is None:
            image_size = size
        if size != image_size:
            raise ValueError(f"图片尺寸不一致 {path.name} 为 {size}，其他图片为 {image_size}。请分开标定，不会缩放混用")
        ok, corners = find_corners(gray, board)
        if not ok or corners is None or len(corners) != np.prod(board.pattern):
            record["status"] = "incomplete_board"
            print(f"[{image_id}/{len(paths)}] 未检测到完整棋盘格 {path.name}", flush=True)
            continue
        record["status"] = "accepted"
        accepted.append((path, record))
        points.append(corners.astype(np.float32))
        print(f"[{image_id}/{len(paths)}] 接受 {path.name}", flush=True)
    if len(points) < 3:
        raise ValueError(f"只有 {len(points)} 张完整识别的照片，至少需要 3 张不同姿态照片")
    if len(points) < 10:
        print("提示：有效照片较少，建议增加不同倾角和不同画面位置的照片", flush=True)
    tangential = args.estimate_tangential or bool(settings.get("calibration", {}).get("estimate_tangential", False))
    flags = cv2.CALIB_FIX_K3
    if not tangential:
        flags |= cv2.CALIB_ZERO_TANGENT_DIST
    objects = [board.object_points() for _ in points]
    rms, matrix, distortion, rotations, translations, intrinsic_std, _, _ = cv2.calibrateCameraExtended(
        objects, points, image_size, None, None, flags=flags,
        criteria=(cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 100, 1e-9),
    )
    distortion = distortion.reshape(-1)
    if distortion.size != 5 or not np.isfinite(matrix).all() or not np.isfinite(distortion).all() or not np.isfinite(rms):
        raise RuntimeError("标定结果非有限值或畸变模型不匹配，请检查照片姿态和检测点")
    if matrix[0, 0] <= 0 or matrix[1, 1] <= 0:
        raise RuntimeError("标定得到非正焦距，请检查照片和棋盘格配置")
    if not (0 <= matrix[0, 2] < image_size[0] and 0 <= matrix[1, 2] < image_size[1]):
        print("提示：主点超出图像范围，请检查姿态覆盖和标定模型，暂不要采用这组参数", flush=True)
    projected, all_errors = [], []
    for j, (_, record) in enumerate(accepted):
        reprojected, _ = cv2.projectPoints(objects[j], rotations[j], translations[j], matrix, distortion)
        distances = np.linalg.norm(points[j].reshape(-1, 2) - reprojected.reshape(-1, 2), axis=1)
        projected.append(reprojected)
        all_errors.append(distances)
        record.update(mean_error_px=float(np.mean(distances)),
                      rms_error_px=float(np.sqrt(np.mean(distances ** 2))),
                      max_error_px=float(np.max(distances)), corners=len(distances))
    mean_error = float(np.mean(np.concatenate(all_errors)))
    output = output_directory(args.output, "calibration")
    config_result = {"camera_matrix": matrix.reshape(-1).tolist(), "distort_coeffs": distortion.tolist()}
    snippet = f"# 图像宽 {image_size[0]}，高 {image_size[1]}；平均重投影误差 {mean_error:.9f} 像素\n"
    for key, values in config_result.items():
        snippet += key + ": [" + ", ".join(format(x, ".17g") for x in values) + "]\n"
    (output / "intrinsics.yaml").write_text(snippet, encoding="utf-8")
    std_names = ["fx", "fy", "cx", "cy", "k1", "k2", "p1", "p2", "k3"]
    std_values = {name: float(value) if np.isfinite(value) else None
                  for name, value in zip(std_names, intrinsic_std.reshape(-1))}
    details = {"opencv_version": cv2.__version__, "input_directory": str(Path(args.input).resolve()),
               "image_width": image_size[0], "image_height": image_size[1],
               "board": settings["board"], "input_images": len(paths), "accepted_images": len(points),
               "mean_error_px": mean_error, "rms_error_px": float(rms),
               "estimated_tangential": tangential, "estimated_k3": False, "estimated_skew": False,
               "intrinsic_standard_errors": std_values,
               "standard_error_note": "标准误差依赖模型假设；固定参数的零值不代表已知真实值无误差。",
               **config_result,
               "poses": [{"image_id": rec["image_id"], "filename": path.name,
                          "rotation_vector": rotations[j].reshape(-1).tolist(),
                          "translation_mm": translations[j].reshape(-1).tolist()}
                         for j, (path, rec) in enumerate(accepted)]}
    (output / "calibration_details.yaml").write_text(yaml.safe_dump(details, allow_unicode=True, sort_keys=False), encoding="utf-8")
    with (output / "per_image_errors.csv").open("w", newline="", encoding="utf-8-sig") as stream:
        writer = csv.DictWriter(stream, fieldnames=["image_id", "filename", "status", "corners", "mean_error_px", "rms_error_px", "max_error_px"])
        writer.writeheader()
        writer.writerows(records)
    error_plot(records, mean_error, output / "reprojection_errors.png")
    overlays = []
    if not args.no_overlays:
        directory = output / "overlays"
        directory.mkdir()
        for j, (path, record) in enumerate(accepted):
            target = directory / f"{record['image_id']:04d}_{path.stem}.png"
            write_png(target, overlay(path, points[j], projected[j]))
            overlays.append(target)
    print(f"完成：{len(paths)} 张输入，{len(points)} 张参与计算", flush=True)
    print(f"平均误差 {mean_error:.6f} 像素，均方根误差 {rms:.6f} 像素", flush=True)
    print(snippet, flush=True)
    print(f"结果目录 {output}\n未自动改写任何项目配置或删除照片。", flush=True)
    if args.review:
        review(overlays)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("已中止", file=sys.stderr)
        sys.exit(130)
    except Exception as exc:
        print(f"解算失败：{exc}", file=sys.stderr)
        sys.exit(1)
