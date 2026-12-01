#!/usr/bin/env python3
"""Host-side static QDQ INT8 (W8A8 & W8A16) quantization for RTMDet-Nano Hand & RTMPose-m Hand5.

Run in isolated uv environment (does not pollute host .venv):
  uv run --with onnxruntime --with onnx --with numpy --with opencv-python-headless \
      python3 models/quantize_rtmpose_int8.py
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
from typing import Iterator, List

import cv2
import numpy as np
from onnxruntime.quantization import (
    CalibrationDataReader,
    CalibrationMethod,
    QuantFormat,
    QuantType,
    quantize_static,
)
from onnxruntime.quantization.preprocess import quant_pre_process


DET_MEAN_BGR = np.array([103.53, 116.28, 123.675], dtype=np.float32)
DET_STD_BGR = np.array([57.375, 57.12, 58.395], dtype=np.float32)
POSE_MEAN_RGB = np.array([123.675, 116.28, 103.53], dtype=np.float32)
POSE_STD_RGB = np.array([58.395, 57.12, 57.375], dtype=np.float32)


def sample_calibration_frames(dataset_dir: Path, max_frames: int = 120) -> List[np.ndarray]:
    manifest = json.loads((dataset_dir / "manifest.json").read_text(encoding="utf-8"))
    frames: List[np.ndarray] = []
    videos: List[Path] = []
    for sess, meta in manifest.get("sessions", {}).items():
        pair = meta.get("stereo_pair", [])
        if not pair:
            continue
        cam = pair[0]
        for seq in meta.get("sequences", []):
            if seq.get("seq_id") in ("000", "003"):
                rel = seq.get("videos", {}).get(cam)
                if rel:
                    v = dataset_dir / rel
                    if v.exists():
                        videos.append(v)

    per_vid = max(1, max_frames // max(1, len(videos)))
    for v in videos:
        cap = cv2.VideoCapture(str(v))
        total = int(cap.get(cv2.CAP_PROP_FRAME_COUNT)) or 100
        step = max(1, total // per_vid)
        idx = 0
        taken = 0
        while taken < per_vid:
            ok, bgr = cap.read()
            if not ok:
                break
            if idx % step == 0:
                frames.append(bgr)
                taken += 1
            idx += 1
        cap.release()
    return frames[:max_frames]


class RTMDetCalibReader(CalibrationDataReader):
    def __init__(self, frames_bgr: List[np.ndarray]) -> None:
        self._items = []
        for bgr in frames_bgr:
            h, w = bgr.shape[:2]
            scale = min(320.0 / h, 320.0 / w)
            nw, nh = int(w * scale), int(h * scale)
            canvas = np.full((320, 320, 3), 114, dtype=np.uint8)
            canvas[:nh, :nw] = cv2.resize(bgr, (nw, nh), interpolation=cv2.INTER_LINEAR)
            x = (canvas.astype(np.float32) - DET_MEAN_BGR) / DET_STD_BGR
            x = np.transpose(x, (2, 0, 1))[None, ...].astype(np.float32)
            self._items.append({"input": np.ascontiguousarray(x)})
        self._iter: Iterator = iter(self._items)

    def get_next(self):
        return next(self._iter, None)

    def rewind(self):
        self._iter = iter(self._items)


class RTMPoseBatch2CalibReader(CalibrationDataReader):
    def __init__(self, frames_bgr: List[np.ndarray]) -> None:
        self._items = []
        for i in range(0, len(frames_bgr) - 1, 2):
            batch = []
            for bgr in (frames_bgr[i], frames_bgr[i + 1]):
                rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
                h, w = rgb.shape[:2]
                # Center-biased hand region crop approximating 2nd-stage ROI scale
                side = int(min(h, w) * 0.55)
                y0 = (h - side) // 2
                x0 = (w - side) // 2
                crop = cv2.resize(rgb[y0 : y0 + side, x0 : x0 + side], (256, 256))
                x = (crop.astype(np.float32) - POSE_MEAN_RGB) / POSE_STD_RGB
                batch.append(np.transpose(x, (2, 0, 1)))
            arr = np.ascontiguousarray(np.stack(batch, axis=0), dtype=np.float32)
            self._items.append({"input": arr})
        self._iter: Iterator = iter(self._items)

    def get_next(self):
        return next(self._iter, None)

    def rewind(self):
        self._iter = iter(self._items)


def quantize_one(
    src_onnx: Path,
    dst_onnx: Path,
    reader: CalibrationDataReader,
    act_type: QuantType,
    wt_type: QuantType,
) -> None:
    prep_path = dst_onnx.with_suffix(".prep.onnx")
    quant_pre_process(str(src_onnx), str(prep_path), skip_symbolic_shape=True)
    reader.rewind()
    quantize_static(
        model_input=str(prep_path),
        model_output=str(dst_onnx),
        calibration_data_reader=reader,
        quant_format=QuantFormat.QDQ,
        activation_type=act_type,
        weight_type=wt_type,
        calibrate_method=CalibrationMethod.MinMax,
        per_channel=True,
        extra_options={"ActivationSymmetric": False, "WeightSymmetric": True},
    )
    prep_path.unlink(missing_ok=True)
    print(f"[OK] {dst_onnx} ({dst_onnx.stat().st_size / 1e6:.2f} MB)")


def main() -> None:
    parser = argparse.ArgumentParser(description="Quantize RTMPose to QDQ INT8 (W8A16 default, optional W8A8)")
    parser.add_argument("--workspace-root", type=Path, default=Path(__file__).resolve().parents[1])
    parser.add_argument(
        "--dataset-dir",
        type=Path,
        default=None,
        help="Calibration dataset directory containing manifest.json and videos/ (default: <workspace-root>/archive/gigahands)",
    )
    parser.add_argument("--max-frames", type=int, default=120)
    parser.add_argument(
        "--include-w8a8",
        action="store_true",
        help="Also generate legacy end2end_b2_w8a8.onnx (not used on Hexagon HTP)",
    )
    args = parser.parse_args()

    dataset_dir = args.dataset_dir or (args.workspace_root / "archive" / "gigahands")
    model_root = args.workspace_root / "models" / "rtmpose_hand"
    frames = sample_calibration_frames(dataset_dir, args.max_frames)
    if not frames:
        raise RuntimeError(
            f"No calibration video frames found under {dataset_dir}. "
            "Download GigaHands videos via archive/gigahands/download_gigahands.py or pass --dataset-dir."
        )
    print(f"Sampled {len(frames)} calibration frames from {dataset_dir}")

    pose_src = model_root / "rtmpose_m_hand5" / "end2end_b2.onnx"
    pose_reader = RTMPoseBatch2CalibReader(frames)
    if args.include_w8a8:
        quantize_one(
            pose_src,
            model_root / "rtmpose_m_hand5" / "end2end_b2_w8a8.onnx",
            pose_reader,
            QuantType.QUInt8,
            QuantType.QInt8,
        )
    quantize_one(
        pose_src,
        model_root / "rtmpose_m_hand5" / "end2end_b2_w8a16.onnx",
        pose_reader,
        QuantType.QUInt16,
        QuantType.QInt8,
    )


if __name__ == "__main__":
    main()
