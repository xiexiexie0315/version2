"""海康相机独立采图，不连接电控，不导入项目控制代码。"""
from __future__ import annotations

import argparse
import ctypes as ct
import importlib
import json
import os
from pathlib import Path
import platform
import sys
import time

import cv2
import numpy as np

from common import DEFAULT_CONFIG, find_corners, load_settings, output_directory, preview_size, window_is_open, write_png

_DLL_HANDLES = []


def load_sdk(explicit=""):
    candidates = [Path(explicit)] if explicit else []
    env = os.environ.get("MVCAM_COMMON_RUNENV")
    if env:
        base = Path(env)
        candidates += [base / "Samples/Python/MvImport", base / "../Samples/64/Python/MvImport",
                       base / "../Samples/aarch64/Python/MvImport"]
    if platform.system() == "Windows":
        for key in ("ProgramFiles(x86)", "ProgramFiles"):
            base = Path(os.environ.get(key, "C:/Program Files (x86)"))
            candidates.append(base / "MVS/Development/Samples/Python/MvImport")
            dll = base / "Common Files/MVS/Runtime/Win64_x64"
            if dll.is_dir():
                os.environ["PATH"] = str(dll) + os.pathsep + os.environ.get("PATH", "")
                if hasattr(os, "add_dll_directory"):
                    _DLL_HANDLES.append(os.add_dll_directory(str(dll)))
    else:
        candidates += [Path("/opt/MVS/Samples/64/Python/MvImport"),
                       Path("/opt/MVS/Samples/aarch64/Python/MvImport")]
        if not env and Path("/opt/MVS/lib").is_dir():
            os.environ["MVCAM_COMMON_RUNENV"] = "/opt/MVS/lib"
    sdk = next((p.resolve() for p in candidates if (p / "MvCameraControl_class.py").is_file()), None)
    if sdk is None:
        raise RuntimeError("未找到海康官方 Python 接口，请安装海康软件开发包，或用 --sdk-python-path 指定 MvImport 目录")
    sys.path.insert(0, str(sdk))
    try:
        return importlib.import_module("MvCameraControl_class")
    except (ImportError, OSError, TypeError) as exc:
        raise RuntimeError(f"海康接口加载失败，请检查官方运行库及环境变量。接口目录 {sdk}。原因 {exc}") from exc


def check(code, operation):
    if code != 0:
        raise RuntimeError(f"{operation}失败，海康错误码 0x{code:08x}")


def enumerate_devices(sdk):
    devices = sdk.MV_CC_DEVICE_INFO_LIST()
    check(sdk.MvCamera.MV_CC_EnumDevices(sdk.MV_USB_DEVICE | sdk.MV_GIGE_DEVICE, devices), "枚举相机")
    found = []
    for index in range(devices.nDeviceNum):
        info = ct.cast(devices.pDeviceInfo[index], ct.POINTER(sdk.MV_CC_DEVICE_INFO)).contents
        details = info.SpecialInfo.stUsb3VInfo if info.nTLayerType == sdk.MV_USB_DEVICE else info.SpecialInfo.stGigEInfo
        def decode(value):
            return bytes(value).split(b"\0", 1)[0].decode("utf-8", errors="replace")
        found.append((info, {"index": index, "serial": decode(details.chSerialNumber),
                             "model": decode(details.chModelName)}))
    return devices, found


class Camera:
    def __init__(self, sdk, info, settings):
        self.sdk, self.cam = sdk, sdk.MvCamera()
        self.created = self.opened = self.grabbing = False
        try:
            check(self.cam.MV_CC_CreateHandle(info), "创建相机句柄")
            self.created = True
            check(self.cam.MV_CC_OpenDevice(), "打开相机")
            self.opened = True
            check(self.cam.MV_CC_SetEnumValueByString("AcquisitionMode", "Continuous"), "设置连续采集")
            check(self.cam.MV_CC_SetEnumValueByString("TriggerMode", "Off"), "关闭外部触发")
            check(self.cam.MV_CC_SetEnumValueByString("ExposureAuto", "Off"), "关闭自动曝光")
            check(self.cam.MV_CC_SetEnumValueByString("GainAuto", "Off"), "关闭自动增益")
            check(self.cam.MV_CC_SetFloatValue("ExposureTime", float(settings["exposure_ms"]) * 1000), "设置曝光")
            check(self.cam.MV_CC_SetFloatValue("Gain", float(settings["gain"])), "设置增益")
            self.geometry = {}
            for node in ("Width", "Height", "OffsetX", "OffsetY", "BinningHorizontal", "BinningVertical",
                         "DecimationHorizontal", "DecimationVertical"):
                value = sdk.MVCC_INTVALUE()
                if self.cam.MV_CC_GetIntValue(node, value) == 0:
                    self.geometry[node] = int(value.nCurValue)
            for node in ("ReverseX", "ReverseY"):
                value = ct.c_bool()
                if self.cam.MV_CC_GetBoolValue(node, value) == 0:
                    self.geometry[node] = bool(value.value)
            check(self.cam.MV_CC_StartGrabbing(), "开始采集")
            self.grabbing = True
        except BaseException:
            self.close()
            raise

    def read(self):
        frame = self.sdk.MV_FRAME_OUT()
        check(self.cam.MV_CC_GetImageBuffer(frame, 1000), "读取图像")
        try:
            info = frame.stFrameInfo
            image = np.empty((int(info.nHeight), int(info.nWidth), 3), np.uint8)
            convert = self.sdk.MV_CC_PIXEL_CONVERT_PARAM()
            convert.nWidth, convert.nHeight = info.nWidth, info.nHeight
            convert.pSrcData = frame.pBufAddr
            convert.nSrcDataLen = info.nFrameLen
            convert.enSrcPixelType = info.enPixelType
            convert.enDstPixelType = self.sdk.PixelType_Gvsp_BGR8_Packed
            convert.pDstBuffer = image.ctypes.data_as(ct.POINTER(ct.c_ubyte))
            convert.nDstBufferSize = image.nbytes
            check(self.cam.MV_CC_ConvertPixelType(convert), "转换彩色图像")
            return image, int(info.nFrameNum)
        finally:
            self.cam.MV_CC_FreeImageBuffer(frame)

    def close(self):
        if self.grabbing:
            self.cam.MV_CC_StopGrabbing()
            self.grabbing = False
        if self.opened:
            self.cam.MV_CC_CloseDevice()
            self.opened = False
        if self.created:
            self.cam.MV_CC_DestroyHandle()
            self.created = False


def main():
    parser = argparse.ArgumentParser(description="海康独立内参采图。s 保存原图，q 退出。")
    parser.add_argument("--config", default=str(DEFAULT_CONFIG), help="本工具配置文件")
    parser.add_argument("--output", help="本次照片的新目录")
    parser.add_argument("--list", action="store_true", help="仅枚举相机，不打开相机")
    parser.add_argument("--serial", help="相机序列号")
    parser.add_argument("--sdk-python-path", default="", help="官方 MvImport 目录")
    parser.add_argument("--interval", type=float, default=0, help="自动拍照间隔秒数，0 为手动")
    parser.add_argument("--delay", type=float, default=5, help="第一次自动拍照前等待秒数")
    parser.add_argument("--count", type=int, default=30, help="保存多少张后退出，0 表示不限")
    parser.add_argument("--check-board", action="store_true", help="预览叠加棋盘格检测，保存图不带标记")
    args = parser.parse_args()
    if args.interval < 0 or args.delay < 0 or args.count < 0 or not np.isfinite([args.interval, args.delay]).all():
        parser.error("时间和张数必须是非负数")
    settings, board = load_settings(args.config)
    camera_settings = settings["camera"]
    if not np.isfinite([camera_settings["exposure_ms"], camera_settings["gain"]]).all() or camera_settings["exposure_ms"] <= 0:
        raise ValueError("曝光必须为正数，曝光和增益必须是有限值")
    sdk = load_sdk(args.sdk_python_path or camera_settings.get("sdk_python_path", ""))
    initialized = False
    camera = None
    try:
        if hasattr(sdk.MvCamera, "MV_CC_Initialize"):
            check(sdk.MvCamera.MV_CC_Initialize(), "初始化相机运行库")
            initialized = True
        device_list, devices = enumerate_devices(sdk)
        for _, description in devices:
            print(description, flush=True)
        if args.list:
            print(f"找到 {len(devices)} 台相机")
            return
        serial = args.serial if args.serial is not None else camera_settings.get("serial", "")
        selected = [d for d in devices if not serial or d[1]["serial"] == serial]
        if len(selected) != 1:
            raise RuntimeError("请选择唯一相机。先运行 --list，再用 --serial 指定；检查相机是否已被客户端占用")
        camera = Camera(sdk, selected[0][0], camera_settings)
        image, number = camera.read()
        height, width = image.shape[:2]
        expected = (int(camera_settings.get("expected_width", 0)), int(camera_settings.get("expected_height", 0)))
        if (expected[0] and width != expected[0]) or (expected[1] and height != expected[1]):
            raise RuntimeError(f"实际画幅 {width}×{height}，配置期望 {expected}。请核实相机设置，不会自动缩放")
        output = output_directory(args.output, "capture")
        manifest = {"camera": selected[0][1], "camera_settings": camera_settings,
                    "sensor_geometry": camera.geometry, "image_width": width, "image_height": height,
                    "board": settings["board"], "images": []}
        print(f"实际原图 {width}×{height}，保存目录 {output}。s 保存，q 退出。", flush=True)
        count = 0
        next_save = time.monotonic() + args.delay
        window = "Camera calibration capture - s: save, q: quit"
        while True:
            if image.shape[:2] != (height, width):
                raise RuntimeError("采集中图像尺寸发生变化，停止保存，避免混合不同画幅")
            display = image.copy()
            if args.check_board:
                ok, corners = find_corners(image, board)
                if ok:
                    cv2.drawChessboardCorners(display, board.pattern, corners, ok)
            display = preview_size(display)
            label = f"ORIGINAL {width}x{height} | SAVED {count}"
            if args.interval:
                label += f" | NEXT {max(0, next_save-time.monotonic()):.1f}s"
            cv2.putText(display, label, (15, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 255, 0), 2)
            cv2.imshow(window, display)
            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), 27) or not window_is_open(window):
                break
            if key == ord("s") or (args.interval and time.monotonic() >= next_save):
                filename = f"{count+1:04d}.png"
                write_png(output / filename, image)
                count += 1
                manifest["images"].append({"file": filename, "frame_number": number, "host_unix_time": time.time()})
                (output / "capture_manifest.json").write_text(json.dumps(manifest, ensure_ascii=False, indent=2), encoding="utf-8")
                print(f"已保存 {filename}，原尺寸 {width}×{height}", flush=True)
                next_save = time.monotonic() + args.interval
                if args.count and count >= args.count:
                    break
            image, number = camera.read()
    finally:
        if camera:
            camera.close()
        if initialized:
            sdk.MvCamera.MV_CC_Finalize()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
    except Exception as exc:
        print(f"采图失败：{exc}", file=sys.stderr)
        sys.exit(1)
