"""两个独立内参工具共用的配置、棋盘格和无损图片读写。"""
from __future__ import annotations

from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
import re

import cv2
import numpy as np
import yaml

TOOL_DIR = Path(__file__).resolve().parent
DEFAULT_CONFIG = TOOL_DIR / "settings.yaml"


@dataclass(frozen=True)
class Board:
    squares_cols: int
    squares_rows: int
    square_size_mm: float

    @property
    def pattern(self):
        return self.squares_cols - 1, self.squares_rows - 1

    def object_points(self):
        cols, rows = self.pattern
        points = np.zeros((cols * rows, 3), np.float32)
        points[:, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2)
        points *= self.square_size_mm
        return points


def load_settings(path):
    with Path(path).open(encoding="utf-8-sig") as stream:
        settings = yaml.safe_load(stream)
    if not isinstance(settings, dict):
        raise ValueError("配置必须是映射格式")
    raw = settings["board"]
    board = Board(int(raw["squares_cols"]), int(raw["squares_rows"]), float(raw["square_size_mm"]))
    if min(board.pattern) < 2 or not np.isfinite(board.square_size_mm) or board.square_size_mm <= 0:
        raise ValueError("棋盘格至少应有 3×3 个方格，边长必须为正数")
    return settings, board


def read_image(path, flags=cv2.IMREAD_COLOR):
    # imdecode 配合 fromfile 支持 Windows 中文路径。
    raw = np.fromfile(Path(path), dtype=np.uint8)
    return cv2.imdecode(raw, flags) if raw.size else None


def write_png(path, image):
    path = Path(path)
    success, encoded = cv2.imencode(".png", image, [cv2.IMWRITE_PNG_COMPRESSION, 3])
    if not success:
        raise RuntimeError(f"无法编码图片 {path}")
    # 禁止覆盖已有照片。调用者应使用本次采集的新目录。
    with path.open("xb") as stream:
        stream.write(encoded.tobytes())


def find_corners(image, board):
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY) if image.ndim == 3 else image
    if hasattr(cv2, "findChessboardCornersSB"):
        ok, points = cv2.findChessboardCornersSB(gray, board.pattern, flags=cv2.CALIB_CB_NORMALIZE_IMAGE)
        if ok:
            return ok, points
    ok, points = cv2.findChessboardCorners(
        gray, board.pattern, cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE
    )
    if ok:
        points = cv2.cornerSubPix(
            gray, points, (5, 5), (-1, -1),
            (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 50, 1e-4),
        )
    return ok, points


def image_paths(folder):
    folder = Path(folder)
    if not folder.is_dir():
        raise ValueError(f"图片目录不存在 {folder}")
    def natural_key(path):
        return [int(part) if part.isdigit() else part.casefold()
                for part in re.split(r"(\d+)", path.name)]
    return sorted((p for p in folder.iterdir() if p.is_file()
                   and p.suffix.lower() in {".png", ".jpg", ".jpeg", ".bmp", ".tif", ".tiff"}),
                  key=natural_key)


def output_directory(requested, kind):
    path = Path(requested).resolve() if requested else (
        TOOL_DIR / "output" / f"{kind}_{datetime.now():%Y%m%d_%H%M%S_%f}"
    )
    if path.exists() and any(path.iterdir()):
        raise ValueError(f"输出目录非空，请选择一个新目录，避免覆盖 {path}")
    path.mkdir(parents=True, exist_ok=True)
    return path


def window_is_open(name):
    # GTK3 的部分版本不支持 WND_PROP_VISIBLE，会始终返回 -1。
    # AUTOSIZE 对存活窗口返回 0 或 1；关闭后返回负值或抛出异常。
    try:
        return cv2.getWindowProperty(name, cv2.WND_PROP_AUTOSIZE) >= 0
    except cv2.error:
        return False


def preview_size(image, width=1280, height=800):
    scale = min(1.0, width / image.shape[1], height / image.shape[0])
    return cv2.resize(image, None, fx=scale, fy=scale) if scale < 1 else image.copy()
