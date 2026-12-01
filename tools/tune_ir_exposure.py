#!/usr/bin/env python3
"""Standalone RealSense D455 IR exposure/gain tuning utility (Host & Target).

Purpose:
  Run this utility manually BEFORE recording a ros2 bag (`tools/record_bag.sh`)
  or launching the live demo (`ros2 launch teleop_bringup teleop_live.launch.py`)
  to find the optimal manual IR exposure (`ir_exposure`, us) and gain (`ir_gain`)
  for the current lighting environment.

Supported environments (single script, zero third-party Python deps required):
  - Target board (Arduino VENTUNO Q, aarch64):
      Uses system `python3` + `ctypes` against installed `librealsense2.so`
      (no `.venv`, no ROS 2, no OpenCV, no numpy required).
      Example:
        python3 tools/tune_ir_exposure.py --profile 848x480@60
  - Host PC (x86_64):
      Uses `pyrealsense2` if available (via `uv run --with pyrealsense2`) or
      falls back to `librealsense2.so` via `ctypes`.
      Example:
        uv run --with pyrealsense2 tools/tune_ir_exposure.py --profile 848x480@30
"""

from __future__ import annotations

import argparse
import ctypes
import ctypes.util
import math
import os
import sys
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Optional, Tuple

# RealSense C ABI constants verified against sdk/librealsense v2.59.1 headers
RS2_STREAM_INFRARED = 3
RS2_FORMAT_Y8 = 9
RS2_OPTION_EXPOSURE = 3
RS2_OPTION_GAIN = 4
RS2_OPTION_ENABLE_AUTO_EXPOSURE = 10
RS2_OPTION_EMITTER_ENABLED = 18
RS2_EXTENSION_ROI = 6


@dataclass
class OptionRange:
    min_val: float
    max_val: float
    step: float
    default: float


@dataclass
class RoiStats:
    width: int
    height: int
    roi: Tuple[int, int, int, int]
    mean: float
    median: float
    p95: float
    std: float
    sat_ratio: float


def parse_profile(profile: str) -> Tuple[int, int, int]:
    norm = profile.strip().lower().replace("@", "x")
    parts = norm.split("x")
    if len(parts) != 3:
        raise ValueError(f"Invalid profile '{profile}' (expected WxH@FPS, e.g. 848x480@60)")
    w, h, fps = (int(p) for p in parts)
    if w <= 0 or h <= 0 or fps <= 0:
        raise ValueError(f"Invalid non-positive profile values in '{profile}'")
    return w, h, fps


def compute_roi_box(width: int, height: int, ratio: float) -> Tuple[int, int, int, int]:
    ratio = max(0.1, min(1.0, ratio))
    rw = max(16, int(round(width * ratio)))
    rh = max(16, int(round(height * ratio)))
    x0 = max(0, (width - rw) // 2)
    y0 = max(0, (height - rh) // 2)
    x1 = min(width - 1, x0 + rw - 1)
    y1 = min(height - 1, y0 + rh - 1)
    return x0, y0, x1, y1


def compute_roi_stats(
    frame_bytes: bytes, width: int, height: int, roi: Tuple[int, int, int, int]
) -> RoiStats:
    x0, y0, x1, y1 = roi
    hist = [0] * 256
    mv = memoryview(frame_bytes)
    for y in range(y0, y1 + 1):
        row = mv[y * width + x0 : y * width + x1 + 1]
        for px in row:
            hist[px] += 1

    total = (x1 - x0 + 1) * (y1 - y0 + 1)
    if total <= 0:
        return RoiStats(width, height, roi, 0.0, 0.0, 0.0, 0.0, 0.0)

    s1 = 0.0
    s2 = 0.0
    sat = 0
    for val, cnt in enumerate(hist):
        if cnt:
            s1 += val * cnt
            s2 += (val * val) * cnt
            if val >= 250:
                sat += cnt

    mean = s1 / total
    var = max(0.0, (s2 / total) - (mean * mean))
    std = math.sqrt(var)

    def percentile(q: float) -> float:
        target = total * q
        acc = 0
        for val, cnt in enumerate(hist):
            acc += cnt
            if acc >= target:
                return float(val)
        return 255.0

    return RoiStats(
        width=width,
        height=height,
        roi=roi,
        mean=mean,
        median=percentile(0.50),
        p95=percentile(0.95),
        std=std,
        sat_ratio=sat / total,
    )


def snap_to_range(value: float, r: OptionRange) -> float:
    clamped = max(r.min_val, min(r.max_val, value))
    if r.step > 0.0:
        steps = round((clamped - r.min_val) / r.step)
        clamped = r.min_val + steps * r.step
        clamped = max(r.min_val, min(r.max_val, clamped))
    return clamped


class PyRealSenseBackend:
    """Backend using the `pyrealsense2` Python package (typical on x86_64 host)."""

    def __init__(self, width: int, height: int, fps: int):
        import pyrealsense2 as rs  # type: ignore

        self._rs = rs
        self._pipe = rs.pipeline()
        cfg = rs.config()
        cfg.enable_stream(rs.stream.infrared, 1, width, height, rs.format.y8, fps)
        self._profile = self._pipe.start(cfg)
        dev = self._profile.get_device()
        self._sensor = None
        for s in dev.query_sensors():
            if s.supports(rs.option.emitter_enabled) and s.supports(rs.option.exposure):
                self._sensor = s
                break
        if self._sensor is None:
            self._pipe.stop()
            raise RuntimeError("RealSense Stereo/IR sensor with exposure control not found.")
        self._opt_map = {
            RS2_OPTION_EXPOSURE: rs.option.exposure,
            RS2_OPTION_GAIN: rs.option.gain,
            RS2_OPTION_ENABLE_AUTO_EXPOSURE: rs.option.enable_auto_exposure,
            RS2_OPTION_EMITTER_ENABLED: rs.option.emitter_enabled,
        }

    @property
    def backend_name(self) -> str:
        return "pyrealsense2"

    def set_option(self, opt_id: int, value: float) -> None:
        self._sensor.set_option(self._opt_map[opt_id], float(value))

    def get_option(self, opt_id: int) -> float:
        return float(self._sensor.get_option(self._opt_map[opt_id]))

    def get_option_range(self, opt_id: int) -> OptionRange:
        r = self._sensor.get_option_range(self._opt_map[opt_id])
        return OptionRange(float(r.min), float(r.max), float(r.step), float(r.default))

    def set_roi(self, x0: int, y0: int, x1: int, y1: int) -> bool:
        try:
            roi_sensor = self._sensor.as_roi_sensor()
            roi = self._rs.region_of_interest()
            roi.min_x = int(x0)
            roi.min_y = int(y0)
            roi.max_x = int(x1)
            roi.max_y = int(y1)
            roi_sensor.set_region_of_interest(roi)
            return True
        except Exception:
            return False

    def read_ir_frame(self, timeout_ms: int = 3000) -> Tuple[bytes, int, int]:
        frames = self._pipe.wait_for_frames(timeout_ms)
        ir = frames.get_infrared_frame(1)
        if not ir:
            raise RuntimeError("Failed to get IR1 frame from RealSense pipeline.")
        w = ir.get_width()
        h = ir.get_height()
        raw = bytes(memoryview(ir.get_data()))
        return raw, w, h

    def close(self) -> None:
        try:
            self._pipe.stop()
        except Exception:
            pass


class CtypesRealSenseBackend:
    """Zero-dependency backend calling `librealsense2.so` C ABI directly via `ctypes`."""

    def __init__(self, width: int, height: int, fps: int, lib_path: Optional[str] = None):
        resolved = self._find_library(lib_path)
        self._lib_path = resolved
        lib = ctypes.CDLL(resolved)
        self._lib = lib
        self._bind_signatures(lib)

        self._ctx = None
        self._pipe = None
        self._cfg = None
        self._profile = None
        self._dev = None
        self._sensor_list = None
        self._sensor = None

        try:
            api_ver = self._call(lib.rs2_get_api_version)
            self._ctx = self._call(lib.rs2_create_context, api_ver)
            self._pipe = self._call(lib.rs2_create_pipeline, self._ctx)
            self._cfg = self._call(lib.rs2_create_config)
            self._call(
                lib.rs2_config_enable_stream,
                self._cfg,
                RS2_STREAM_INFRARED,
                1,
                width,
                height,
                RS2_FORMAT_Y8,
                fps,
            )
            self._profile = self._call(lib.rs2_pipeline_start_with_config, self._pipe, self._cfg)
            self._dev = self._call(lib.rs2_pipeline_profile_get_device, self._profile)
            self._sensor_list = self._call(lib.rs2_query_sensors, self._dev)
            count = self._call(lib.rs2_get_sensors_count, self._sensor_list)
            for i in range(count):
                s = self._call(lib.rs2_create_sensor, self._sensor_list, i)
                has_emit = self._call(lib.rs2_supports_option, s, RS2_OPTION_EMITTER_ENABLED)
                has_exp = self._call(lib.rs2_supports_option, s, RS2_OPTION_EXPOSURE)
                if has_emit and has_exp:
                    self._sensor = s
                    break
                lib.rs2_delete_sensor(s)
            if not self._sensor:
                raise RuntimeError("RealSense Stereo/IR sensor with exposure control not found.")
        except Exception:
            self.close()
            raise

    @staticmethod
    def _find_library(explicit_path: Optional[str]) -> str:
        if explicit_path:
            if not os.path.exists(explicit_path):
                raise FileNotFoundError(f"Specified librealsense2 library not found: {explicit_path}")
            return explicit_path

        ws_root = Path(__file__).resolve().parent.parent
        candidates = [
            "/opt/ros/jazzy/lib/aarch64-linux-gnu/librealsense2.so",
            "/opt/ros/jazzy/lib/x86_64-linux-gnu/librealsense2.so",
            str(ws_root / "colcon_ws" / "install" / "librealsense2" / "lib" / "librealsense2.so"),
        ]
        for c in candidates:
            if os.path.exists(c):
                return c

        found = ctypes.util.find_library("realsense2")
        if found:
            return found

        raise RuntimeError(
            "Neither `pyrealsense2` nor `librealsense2.so` was found. "
            "On host PC run: `uv run --with pyrealsense2 tools/tune_ir_exposure.py` "
            "or pass `--lib /path/to/librealsense2.so`."
        )

    @staticmethod
    def _bind_signatures(lib: ctypes.CDLL) -> None:
        c_vp = ctypes.c_void_p
        c_err_p = ctypes.POINTER(c_vp)
        c_flt_p = ctypes.POINTER(ctypes.c_float)

        lib.rs2_get_error_message.argtypes = [c_vp]
        lib.rs2_get_error_message.restype = ctypes.c_char_p
        lib.rs2_free_error.argtypes = [c_vp]
        lib.rs2_free_error.restype = None

        lib.rs2_get_api_version.argtypes = [c_err_p]
        lib.rs2_get_api_version.restype = ctypes.c_int

        lib.rs2_create_context.argtypes = [ctypes.c_int, c_err_p]
        lib.rs2_create_context.restype = c_vp
        lib.rs2_delete_context.argtypes = [c_vp]

        lib.rs2_create_pipeline.argtypes = [c_vp, c_err_p]
        lib.rs2_create_pipeline.restype = c_vp
        lib.rs2_pipeline_stop.argtypes = [c_vp, c_err_p]
        lib.rs2_delete_pipeline.argtypes = [c_vp]

        lib.rs2_create_config.argtypes = [c_err_p]
        lib.rs2_create_config.restype = c_vp
        lib.rs2_config_enable_stream.argtypes = [
            c_vp,
            ctypes.c_int,
            ctypes.c_int,
            ctypes.c_int,
            ctypes.c_int,
            ctypes.c_int,
            ctypes.c_int,
            c_err_p,
        ]
        lib.rs2_delete_config.argtypes = [c_vp]

        lib.rs2_pipeline_start_with_config.argtypes = [c_vp, c_vp, c_err_p]
        lib.rs2_pipeline_start_with_config.restype = c_vp
        lib.rs2_delete_pipeline_profile.argtypes = [c_vp]

        lib.rs2_pipeline_profile_get_device.argtypes = [c_vp, c_err_p]
        lib.rs2_pipeline_profile_get_device.restype = c_vp
        lib.rs2_delete_device.argtypes = [c_vp]

        lib.rs2_query_sensors.argtypes = [c_vp, c_err_p]
        lib.rs2_query_sensors.restype = c_vp
        lib.rs2_get_sensors_count.argtypes = [c_vp, c_err_p]
        lib.rs2_get_sensors_count.restype = ctypes.c_int
        lib.rs2_create_sensor.argtypes = [c_vp, ctypes.c_int, c_err_p]
        lib.rs2_create_sensor.restype = c_vp
        lib.rs2_delete_sensor.argtypes = [c_vp]
        lib.rs2_delete_sensor_list.argtypes = [c_vp]

        lib.rs2_supports_option.argtypes = [c_vp, ctypes.c_int, c_err_p]
        lib.rs2_supports_option.restype = ctypes.c_int
        lib.rs2_get_option.argtypes = [c_vp, ctypes.c_int, c_err_p]
        lib.rs2_get_option.restype = ctypes.c_float
        lib.rs2_set_option.argtypes = [c_vp, ctypes.c_int, ctypes.c_float, c_err_p]
        lib.rs2_get_option_range.argtypes = [
            c_vp,
            ctypes.c_int,
            c_flt_p,
            c_flt_p,
            c_flt_p,
            c_flt_p,
            c_err_p,
        ]

        lib.rs2_is_sensor_extendable_to.argtypes = [c_vp, ctypes.c_int, c_err_p]
        lib.rs2_is_sensor_extendable_to.restype = ctypes.c_int
        lib.rs2_set_region_of_interest.argtypes = [
            c_vp,
            ctypes.c_int,
            ctypes.c_int,
            ctypes.c_int,
            ctypes.c_int,
            c_err_p,
        ]

        lib.rs2_pipeline_wait_for_frames.argtypes = [c_vp, ctypes.c_uint, c_err_p]
        lib.rs2_pipeline_wait_for_frames.restype = c_vp
        lib.rs2_embedded_frames_count.argtypes = [c_vp, c_err_p]
        lib.rs2_embedded_frames_count.restype = ctypes.c_int
        lib.rs2_extract_frame.argtypes = [c_vp, ctypes.c_int, c_err_p]
        lib.rs2_extract_frame.restype = c_vp
        lib.rs2_get_frame_width.argtypes = [c_vp, c_err_p]
        lib.rs2_get_frame_width.restype = ctypes.c_int
        lib.rs2_get_frame_height.argtypes = [c_vp, c_err_p]
        lib.rs2_get_frame_height.restype = ctypes.c_int
        lib.rs2_get_frame_data.argtypes = [c_vp, c_err_p]
        lib.rs2_get_frame_data.restype = c_vp
        lib.rs2_release_frame.argtypes = [c_vp]

    def _call(self, fn, *args):
        err = ctypes.c_void_p()
        res = fn(*args, ctypes.byref(err))
        if err.value:
            msg = self._lib.rs2_get_error_message(err)
            text = msg.decode("utf-8", errors="replace") if msg else "unknown librealsense2 error"
            self._lib.rs2_free_error(err)
            raise RuntimeError(text)
        return res

    @property
    def backend_name(self) -> str:
        return f"ctypes({self._lib_path})"

    def set_option(self, opt_id: int, value: float) -> None:
        self._call(self._lib.rs2_set_option, self._sensor, opt_id, float(value))

    def get_option(self, opt_id: int) -> float:
        return float(self._call(self._lib.rs2_get_option, self._sensor, opt_id))

    def get_option_range(self, opt_id: int) -> OptionRange:
        mn = ctypes.c_float()
        mx = ctypes.c_float()
        st = ctypes.c_float()
        df = ctypes.c_float()
        self._call(
            self._lib.rs2_get_option_range,
            self._sensor,
            opt_id,
            ctypes.byref(mn),
            ctypes.byref(mx),
            ctypes.byref(st),
            ctypes.byref(df),
        )
        return OptionRange(mn.value, mx.value, st.value, df.value)

    def set_roi(self, x0: int, y0: int, x1: int, y1: int) -> bool:
        try:
            if not self._call(self._lib.rs2_is_sensor_extendable_to, self._sensor, RS2_EXTENSION_ROI):
                return False
            self._call(
                self._lib.rs2_set_region_of_interest,
                self._sensor,
                int(x0),
                int(y0),
                int(x1),
                int(y1),
            )
            return True
        except Exception:
            return False

    def read_ir_frame(self, timeout_ms: int = 3000) -> Tuple[bytes, int, int]:
        frameset = self._call(self._lib.rs2_pipeline_wait_for_frames, self._pipe, timeout_ms)
        frame = None
        try:
            cnt = self._call(self._lib.rs2_embedded_frames_count, frameset)
            if cnt < 1:
                raise RuntimeError("Empty frameset from RealSense pipeline.")
            frame = self._call(self._lib.rs2_extract_frame, frameset, 0)
            w = self._call(self._lib.rs2_get_frame_width, frame)
            h = self._call(self._lib.rs2_get_frame_height, frame)
            ptr = self._call(self._lib.rs2_get_frame_data, frame)
            raw = ctypes.string_at(ptr, w * h)
            return raw, w, h
        finally:
            if frame:
                self._lib.rs2_release_frame(frame)
            if frameset:
                self._lib.rs2_release_frame(frameset)

    def close(self) -> None:
        lib = self._lib
        if self._pipe and self._profile:
            try:
                self._call(lib.rs2_pipeline_stop, self._pipe)
            except Exception:
                pass
        if self._sensor:
            lib.rs2_delete_sensor(self._sensor)
            self._sensor = None
        if self._sensor_list:
            lib.rs2_delete_sensor_list(self._sensor_list)
            self._sensor_list = None
        if self._dev:
            lib.rs2_delete_device(self._dev)
            self._dev = None
        if self._profile:
            lib.rs2_delete_pipeline_profile(self._profile)
            self._profile = None
        if self._cfg:
            lib.rs2_delete_config(self._cfg)
            self._cfg = None
        if self._pipe:
            lib.rs2_delete_pipeline(self._pipe)
            self._pipe = None
        if self._ctx:
            lib.rs2_delete_context(self._ctx)
            self._ctx = None


def open_backend(width: int, height: int, fps: int, lib_path: Optional[str]):
    if not lib_path:
        try:
            import pyrealsense2  # noqa: F401

            return PyRealSenseBackend(width, height, fps)
        except ImportError:
            pass
    return CtypesRealSenseBackend(width, height, fps, lib_path=lib_path)


def main() -> int:
    parser = argparse.ArgumentParser(
        description=(
            "Find optimal manual RealSense D455 IR exposure (us) and gain before "
            "rosbag recording or live demo execution (works on both host PC and VENTUNO Q)."
        )
    )
    parser.add_argument(
        "--profile",
        default="848x480@60",
        help="IR1 stream profile WxH@FPS (default: 848x480@60; use 848x480@30 for bag recording).",
    )
    parser.add_argument(
        "--max-exposure",
        type=int,
        default=0,
        help="Upper bound for manual IR exposure in us (default: auto by FPS: 8000 for >=60Hz, 15000 for 30Hz).",
    )
    parser.add_argument(
        "--max-gain",
        type=int,
        default=128,
        help="Upper bound for manual IR gain to limit sensor noise (default: 128).",
    )
    parser.add_argument(
        "--roi-ratio",
        type=float,
        default=0.4,
        help="Central hand ROI ratio (0.1..1.0, default: 0.4 = center 40%% x 40%%).",
    )
    parser.add_argument(
        "--warmup",
        type=float,
        default=1.5,
        help="Hardware AE stabilization time in seconds (default: 1.5).",
    )
    parser.add_argument(
        "--verify-frames",
        type=int,
        default=10,
        help="Number of frames to average after locking manual exposure/gain (default: 10).",
    )
    parser.add_argument(
        "--lib",
        default="",
        help="Optional explicit path to librealsense2.so (forces ctypes backend).",
    )
    args = parser.parse_args()

    width, height, fps = parse_profile(args.profile)
    if args.max_exposure > 0:
        max_exp_us = args.max_exposure
    elif fps >= 60:
        max_exp_us = 8000
    elif fps >= 30:
        max_exp_us = 15000
    else:
        max_exp_us = int(0.5 * 1_000_000 / fps)

    roi = compute_roi_box(width, height, args.roi_ratio)
    print(f"[tune_ir] Opening D455 IR1 {width}x{height}@{fps} (ROI={roi}, max_exp={max_exp_us}us)...")
    print("[tune_ir] Hold your hand in the center of the camera view during measurement.")

    cam = open_backend(width, height, fps, args.lib.strip() or None)
    try:
        print(f"[tune_ir] Backend: {cam.backend_name}")
        exp_range = cam.get_option_range(RS2_OPTION_EXPOSURE)
        gain_range = cam.get_option_range(RS2_OPTION_GAIN)

        # 1. Disable IR projector emitter and enable hardware AE on the central hand ROI
        cam.set_option(RS2_OPTION_EMITTER_ENABLED, 0.0)
        cam.set_option(RS2_OPTION_ENABLE_AUTO_EXPOSURE, 1.0)
        # Drain a couple frames before applying ROI (some D455 firmwares require active streaming)
        for _ in range(3):
            cam.read_ir_frame()
        roi_ok = cam.set_roi(*roi)

        t_end = time.monotonic() + max(0.3, args.warmup)
        warmup_frames = 0
        while time.monotonic() < t_end:
            cam.read_ir_frame()
            warmup_frames += 1

        ae_exp = cam.get_option(RS2_OPTION_EXPOSURE)
        ae_gain = cam.get_option(RS2_OPTION_GAIN)
        print(
            f"[tune_ir] Hardware AE settled ({warmup_frames} frames, roi_hw={'on' if roi_ok else 'off'}): "
            f"exposure={ae_exp:.0f} us, gain={ae_gain:.0f}"
        )

        # 2. Cap exposure for motion-blur & frame-period safety; compensate brightness with gain
        if ae_exp > max_exp_us:
            rec_exp = snap_to_range(float(max_exp_us), exp_range)
            scale = ae_exp / max(1.0, rec_exp)
            rec_gain = snap_to_range(
                min(float(args.max_gain), ae_gain * scale),
                gain_range,
            )
            capped = True
        else:
            rec_exp = snap_to_range(ae_exp, exp_range)
            rec_gain = snap_to_range(min(float(args.max_gain), ae_gain), gain_range)
            capped = False

        # 3. Lock manual exposure/gain and verify ROI brightness statistics
        cam.set_option(RS2_OPTION_ENABLE_AUTO_EXPOSURE, 0.0)
        cam.set_option(RS2_OPTION_EXPOSURE, rec_exp)
        cam.set_option(RS2_OPTION_GAIN, rec_gain)

        # Discard transition frames so the locked exposure takes effect
        for _ in range(5):
            cam.read_ir_frame()

        applied_exp = int(round(cam.get_option(RS2_OPTION_EXPOSURE)))
        applied_gain = int(round(cam.get_option(RS2_OPTION_GAIN)))

        stats_list = []
        for _ in range(max(1, args.verify_frames)):
            raw, fw, fh = cam.read_ir_frame()
            stats_list.append(compute_roi_stats(raw, fw, fh, roi))

        mean_val = sum(s.mean for s in stats_list) / len(stats_list)
        med_val = sum(s.median for s in stats_list) / len(stats_list)
        p95_val = sum(s.p95 for s in stats_list) / len(stats_list)
        std_val = sum(s.std for s in stats_list) / len(stats_list)
        sat_pct = 100.0 * (sum(s.sat_ratio for s in stats_list) / len(stats_list))

        print("")
        print("=== Recommended Manual IR Parameters ===")
        print(f"  ir_auto_exposure : false")
        print(f"  ir_exposure      : {applied_exp} us" + (" (capped for FPS/blur)" if capped else ""))
        print(f"  ir_gain          : {applied_gain}")
        print("")
        print("=== Verified Central ROI Brightness (0..255) ===")
        print(f"  mean={mean_val:.1f}  median={med_val:.1f}  p95={p95_val:.1f}  std={std_val:.1f}  saturated(>=250)={sat_pct:.2f}%")

        if med_val < 45.0:
            print("  [WARN] ROI is dark (median < 45). Increase ambient lighting, --max-exposure, or --max-gain.")
        elif sat_pct > 5.0:
            print("  [WARN] ROI has noticeable highlight clipping (saturated > 5%). Reduce ambient light or exposure.")
        else:
            print("  [OK] Exposure and contrast are within a healthy range for RTMPose IR tracking.")

        print("")
        print("=== Copy-Paste Commands ===")
        print(
            f"  [Bag Record] tools/record_bag.sh --profile 848x480@30 "
            f"--ir-exposure {applied_exp} --ir-gain {applied_gain}"
        )
        print(
            f"  [Live Demo ] ros2 launch teleop_bringup teleop_live.launch.py enable_camera:=true "
            f"ir_auto_exposure:=false ir_exposure:={applied_exp} ir_gain:={applied_gain}"
        )
        return 0
    finally:
        cam.close()


if __name__ == "__main__":
    sys.exit(main())
